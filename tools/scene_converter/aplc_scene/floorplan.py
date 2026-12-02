"""Build a layered 2D object map from a portable Quest scene."""

from dataclasses import asdict, dataclass
from itertools import combinations
import json
import math
from pathlib import Path
from statistics import median

from shapely import LineString, MultiPoint, Polygon, make_valid, union_all
from shapely.geometry import mapping
from shapely.geometry.base import BaseGeometry

from .gazebo import SOLID
from .map import identity, load_map


WALLS = {'WALL_FACE', 'INNER_WALL_FACE', 'OTHER_ROOM_FACE'}
OPENINGS = {'DOOR_FRAME', 'OPENING'}
EPSILON = 1e-7
WALL_HALF_WIDTH = 0.04
PASSAGE_HEADROOM = 1.80
OPENING_WALL_TOLERANCE = 0.12
FLOOR_CONTACT_TOLERANCE = 0.30


@dataclass(frozen=True)
class Settings:
    floor_tolerance_m: float = 0.30
    min_passage_width_m: float = 0.60
    max_gap_m: float = 0.30

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        if self.min_passage_width_m == 0:
            raise ValueError('min_passage_width_m must be positive')


@dataclass
class Room:
    uuid: str
    name: str | None
    floor_id: str | None
    elevation: float
    footprint: BaseGeometry
    anchor_uuids: list[str]


@dataclass
class Floor:
    id: str | None
    rooms: list[Room]

    @property
    def elevation(self):
        return median(room.elevation for room in self.rooms)


@dataclass
class SceneObject:
    uuid: str
    room_uuids: list[str]
    labels: list[str]
    role: str
    footprint: BaseGeometry
    z_min: float
    z_max: float


def polygon_parts(geometry):
    if geometry.geom_type == 'Polygon' and geometry.area > EPSILON:
        yield geometry
    elif hasattr(geometry, 'geoms'):
        for part in geometry.geoms:
            yield from polygon_parts(part)


def polygonal(geometry):
    return union_all(list(polygon_parts(geometry)))


def floor_rooms(scene, anchors, tolerance, warnings):
    for room in sorted(scene['rooms'], key=lambda r: r['uuid']):
        surfaces = []
        for uid in room['anchor_uuids']:
            anchor = anchors[uid]
            plane = anchor.get('plane') or anchor.get('geometry')
            if 'FLOOR' not in anchor['labels'] or not plane or plane['type'] != 'plane':
                continue
            if abs(plane['normal'][2]) < 0.9:
                continue
            points = plane['boundary_m']
            footprint = polygonal(make_valid(Polygon([p[:2] for p in points])))
            if not footprint.is_empty:
                surfaces.append((footprint, median(p[2] for p in points)))
        if not surfaces:
            warnings.append(f"Room {room['uuid']} has no usable floor boundary")
            continue
        _, elevation = max(surfaces, key=lambda surface: surface[0].area)
        footprints = [p for p, z in surfaces if abs(z - elevation) <= tolerance]
        if len(footprints) < len(surfaces):
            warnings.append(f"Room {room['uuid']} has multiple floor elevations; used its largest floor")
        floor_id = room.get('floor_id') or None
        if floor_id is not None:
            identity(floor_id, 'floor_id')
        yield Room(room['uuid'], room.get('name'), floor_id, elevation,
                   union_all(footprints), room['anchor_uuids'])


def group_floors(rooms, tolerance):
    declared = {}
    unassigned = []
    for room in rooms:
        if room.floor_id is None:
            unassigned.append(room)
        else:
            declared.setdefault(room.floor_id, Floor(room.floor_id, [])).rooms.append(room)

    named = list(declared.values())
    named_elevations = [(floor, floor.elevation) for floor in named]
    inferred = []
    for room in sorted(unassigned, key=lambda r: (r.elevation, r.uuid)):
        candidates = [f for f, z in named_elevations if abs(z - room.elevation) <= tolerance]
        if len(candidates) == 1:
            candidates[0].rooms.append(room)
        elif inferred and room.elevation - inferred[-1].rooms[0].elevation <= tolerance:
            inferred[-1].rooms.append(room)
        else:
            inferred.append(Floor(None, [room]))

    ordered = sorted(named + inferred, key=lambda f: (f.elevation, f.id is None, f.id or ''))
    used = set(declared)
    for index, floor in enumerate(ordered, start=1):
        if floor.id is None:
            floor.id = f'level-{index}'
            while floor.id in used:
                floor.id += '-inferred'
            used.add(floor.id)
    return ordered


def object_role(labels, geometry):
    if labels & OPENINGS:
        return 'opening'
    if 'INVISIBLE_WALL_FACE' in labels:
        return 'virtual_boundary'
    if labels & WALLS:
        return 'wall'
    if labels & {'WINDOW_FRAME', 'WALL_ART'}:
        return 'feature'
    if labels & SOLID or geometry['type'] == 'box':
        return 'obstacle'
    return 'feature'


def project_object(anchor, room_ids):
    geometry = anchor.get('geometry') or anchor.get('plane')
    labels = set(anchor['labels'])
    if geometry is None or labels & {'FLOOR', 'CEILING', 'GLOBAL_MESH'}:
        return None
    role = object_role(labels, geometry)
    if role in {'wall', 'opening', 'virtual_boundary'} and anchor.get('plane'):
        geometry = anchor['plane']
    points = geometry.get('boundary_m', geometry.get('corners_m'))
    if geometry['type'] == 'box':
        footprint = MultiPoint([p[:2] for p in points]).convex_hull
    elif abs(geometry['normal'][2]) < 0.2:
        # Use the wall tangent and the mean position across the plane's XY projection.
        nx, ny, _ = geometry['normal']
        length = math.hypot(nx, ny)
        nx, ny = nx / length, ny / length
        offset = sum(nx*x + ny*y for x, y, _ in points) / len(points)
        tangent = [-ny*x + nx*y for x, y, _ in points]
        footprint = LineString([(nx*offset - ny*t, ny*offset + nx*t)
                                for t in (min(tangent), max(tangent))])
    else:
        footprint = polygonal(make_valid(Polygon([p[:2] for p in points])))
    if footprint.is_empty or footprint.length <= EPSILON:
        return None
    heights = [p[2] for p in points]
    return SceneObject(anchor['uuid'], sorted(room_ids.intersection(anchor['room_uuids'])),
                       anchor['labels'], role, footprint, min(heights), max(heights))


def near_floor(obj, rooms):
    return any(obj.z_max >= rooms[uid].elevation - FLOOR_CONTACT_TOLERANCE
               and obj.z_min <= rooms[uid].elevation + PASSAGE_HEADROOM for uid in obj.room_uuids)


def parallel(first, second):
    a, b = first.coords
    c, d = second.coords
    cross = (b[0] - a[0])*(d[1] - c[1]) - (b[1] - a[1])*(d[0] - c[0])
    return abs(cross) <= 0.26 * first.length * second.length


def blockers(objects, openings, rooms):
    footprints = []
    for obj in objects:
        if obj.role not in {'wall', 'obstacle'} or not near_floor(obj, rooms):
            continue
        shape = obj.footprint
        if shape.geom_type == 'LineString':
            shape = shape.buffer(WALL_HALF_WIDTH, cap_style='flat')
        if obj.role == 'wall' and obj.footprint.geom_type == 'LineString':
            # Only a floor-level opening on the same captured wall can cut it.
            cuts = [p.footprint.buffer(OPENING_WALL_TOLERANCE + WALL_HALF_WIDTH + 0.02,
                                       cap_style='flat') for p in openings
                    if p.role == 'opening'
                    and set(p.room_uuids).intersection(obj.room_uuids)
                    and obj.footprint.distance(p.footprint) <= OPENING_WALL_TOLERANCE
                    and parallel(obj.footprint, p.footprint)]
            shape = shape.difference(union_all(cuts))
        footprints.append(shape)
    return union_all(footprints)


def openings_at_floor(objects, rooms):
    return [obj for obj in objects
            if obj.role in {'opening', 'virtual_boundary'}
            and obj.footprint.geom_type == 'LineString'
            and any(abs(obj.z_min - rooms[uid].elevation) <= FLOOR_CONTACT_TOLERANCE
                    and obj.z_max >= rooms[uid].elevation + PASSAGE_HEADROOM for uid in obj.room_uuids)]


def passage_point(free_space, left, right, radius, transition):
    # Prefer interiors exclusive to each room so scan overlap along a blocking
    # wall cannot place both room witnesses on the same side of that wall.
    cores = []
    for room, other in ((left, right), (right, left)):
        core = room.difference(other).buffer(-radius)
        if core.is_empty:
            core = room.buffer(-radius)
        cores.append(core)
    for component in polygon_parts(free_space.buffer(-radius)):
        if all(component.intersection(core).area > EPSILON for core in cores):
            witness = component.intersection(transition)
            if not witness.is_empty:
                return witness.representative_point()
    return None


def room_connection(left, right, occupied, openings, settings, passage=None):
    a, b = left.footprint, right.footprint
    gap, allowed = passage if passage is not None else (settings.max_gap_m, None)
    if abs(left.elevation - right.elevation) > settings.floor_tolerance_m or a.distance(b) > gap:
        return None, Polygon()
    coverage = a.union(b)
    radius = settings.min_passage_width_m / 2
    point = passage_point(coverage.difference(occupied), a, b, radius, a.intersection(b))
    edge = {'room_uuids': [left.uuid, right.uuid]}
    if point is not None:
        return {**edge, 'point_m': list(point.coords[0]), 'evidence': 'shared_free_space'}, Polygon()
    if gap == 0:
        return None, Polygon()

    portals = [obj for obj in openings if (allowed is None or obj.uuid in allowed) and any(
        own.uuid in obj.room_uuids
        and obj.footprint.distance(own.footprint.boundary) <= OPENING_WALL_TOLERANCE
        and obj.footprint.distance(other.footprint) <= gap
        for own, other in ((left, right), (right, left))
    )]
    if not portals:
        return None, Polygon()
    # Close only the narrow seam between observed room polygons, within a
    # measured opening or virtual boundary. The original blockers still apply.
    nearby = a.buffer(gap).intersection(b.buffer(gap))
    closed = coverage.buffer(gap / 2).buffer(-gap / 2)
    bridge = polygonal(closed.intersection(nearby).intersection(union_all([
        portal.footprint.buffer(gap + WALL_HALF_WIDTH, cap_style='flat') for portal in portals
    ])))
    added = bridge.difference(coverage)
    free = coverage.union(bridge).difference(occupied)
    point = passage_point(free, a, b, radius, added)
    if point is None:
        return None, Polygon()
    # Keep only the inferred seam that participates in this passage.
    crossing = next(part for part in polygon_parts(free) if part.covers(point))
    added = polygonal(added.intersection(crossing))
    anchors = [p.uuid for p in portals
               if p.footprint.distance(point) <= gap + WALL_HALF_WIDTH + EPSILON]
    return {**edge, 'point_m': list(point.coords[0]), 'evidence': 'captured_opening',
            'anchor_uuids': anchors}, added


def build_floor(floor, anchors, settings, passages, blocked_regions):
    rooms = {room.uuid: room for room in sorted(floor.rooms, key=lambda r: r.uuid)}
    ids = set(rooms)
    objects = []
    for uid in sorted({uid for room in rooms.values() for uid in room.anchor_uuids}):
        obj = project_object(anchors[uid], ids)
        if obj:
            objects.append(obj)
    openings = openings_at_floor(objects, rooms)
    occupied = blockers(objects, openings, rooms).union(blocked_regions)
    edges, bridges = [], []
    for left, right in combinations(rooms.values(), 2):
        passage = passages.get(frozenset((left.uuid, right.uuid)))
        edge, bridge = room_connection(left, right, occupied, openings, settings, passage)
        if edge:
            edges.append(edge)
            bridges.append(bridge)
    coverage = union_all([room.footprint for room in rooms.values()])
    inferred = polygonal(union_all(bridges).difference(coverage))
    free = polygonal(coverage.union(inferred).difference(occupied))
    return {
        'id': floor.id,
        'elevation_m': floor.elevation,
        'rooms': [{'uuid': r.uuid, 'name': r.name, 'elevation_m': r.elevation,
                   'geometry': mapping(r.footprint)} for r in rooms.values()],
        'objects': [{'anchor_uuid': obj.uuid, 'labels': obj.labels, 'role': obj.role,
                     'room_uuids': obj.room_uuids, 'geometry': mapping(obj.footprint),
                     'z_range_m': [obj.z_min, obj.z_max]} for obj in objects],
        'free_space': mapping(free) if not free.is_empty else None,
        'occupied_space': mapping(occupied) if not occupied.is_empty else None,
        'inferred_free_space': mapping(inferred) if not inferred.is_empty else None,
        'connections': edges,
    }


def build(scene, settings=Settings(), *, passages=None, blocked_regions=None):
    anchors = {anchor['uuid']: anchor for anchor in scene['anchors']}
    warnings = []
    rooms = list(floor_rooms(scene, anchors, settings.floor_tolerance_m, warnings))
    if not rooms:
        raise ValueError('No rooms have usable floor boundaries')
    passages = passages or {}
    blocked_regions = blocked_regions or {}
    floors = group_floors(rooms, settings.floor_tolerance_m)
    unknown_floors = blocked_regions.keys() - {floor.id for floor in floors}
    if unknown_floors:
        raise ValueError(f'Blocked regions refer to unknown floors: {sorted(unknown_floors)}')
    layers = [build_floor(floor, anchors, settings, passages,
                          blocked_regions.get(floor.id, Polygon())) for floor in floors]
    connected = {frozenset(edge['room_uuids']) for layer in layers for edge in layer['connections']}
    for pair in sorted(sorted(pair) for pair in passages.keys() - connected):
        warnings.append(f'Passage override did not produce a traversable connection: {pair}')
    return {
        'format': 'aplc.object_map',
        'schema_version': 1,
        'source_map_id': scene['map_id'],
        'frame_id': scene['frame_id'],
        'units': 'meters',
        'settings': asdict(settings),
        'floors': layers,
        'warnings': warnings,
    }


def export(map_path, output, settings):
    from .floorplan_preview import preview

    result = build(load_map(map_path), settings)
    document = json.dumps(result, indent=2, allow_nan=False) + '\n'
    drawing = preview(result)
    output = Path(output)
    output.mkdir(parents=True)
    created = []
    try:
        for name, content in [('object-map.json', document), ('floorplan.svg', drawing)]:
            path = output / name
            with path.open('x', encoding='utf-8') as handle:
                created.append(path)
                handle.write(content)
    except OSError:
        for path in created:
            path.unlink(missing_ok=True)
        if not any(output.iterdir()):
            output.rmdir()
        raise
    return result
