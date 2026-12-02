"""Export one Nav2 trinary occupancy map per floor of an APLC scene."""

from collections.abc import Iterator
from dataclasses import dataclass
import json
import math
from pathlib import Path
from shutil import rmtree

import numpy as np
from shapely import Polygon, box, covers, intersects, prepare, total_bounds, union_all
from shapely.errors import ShapelyError
from shapely.geometry import shape

from .floorplan import OPENINGS, Settings, build
from .map import identity, load_map, vector


OCCUPIED = 0
UNKNOWN = 127
FREE = 255


@dataclass(frozen=True)
class Grid:
    origin: list
    width: int
    height: int
    rows: Iterator[np.ndarray]


def load_overrides(path, scene):
    data = json.loads(Path(path).read_text())
    if not isinstance(data, dict) or data.get('source_map_id') != scene['map_id']:
        raise ValueError('Overrides must specify the input scene source_map_id')

    rooms = {room['uuid']: room.copy() for room in scene['rooms']}
    anchors = {anchor['uuid']: anchor for anchor in scene['anchors']}
    room_floors = data.get('room_floors', {})
    if not isinstance(room_floors, dict):
        raise ValueError('room_floors must map room UUIDs to floor IDs')
    for uid, floor_id in room_floors.items():
        if uid not in rooms:
            raise ValueError(f'Unknown room in floor override: {uid}')
        rooms[uid]['floor_id'] = identity(floor_id, 'floor ID')

    passages = {}
    for entry in data.get('passages', []):
        pair = frozenset(entry['room_uuids'])
        allowed = frozenset(entry['anchor_uuids'])
        gap = entry['max_gap_m']
        if len(pair) != 2 or not pair <= rooms.keys() or pair in passages:
            raise ValueError(f'Passage override must specify a unique pair of known rooms: {sorted(pair)}')
        if isinstance(gap, bool) or not isinstance(gap, (int, float)) or not math.isfinite(gap) or gap <= 0:
            raise ValueError('Passage max_gap_m must be finite and positive')
        if not allowed or not allowed <= anchors.keys() or any(
            not (OPENINGS | {'INVISIBLE_WALL_FACE'}).intersection(anchors[uid]['labels'])
            or pair.isdisjoint(anchors[uid]['room_uuids']) for uid in allowed
        ):
            raise ValueError('Passage anchors must be openings or virtual boundaries of the specified rooms')
        passages[pair] = (gap, allowed)

    regions = {}
    for entry in data.get('blocked_regions', []):
        floor_id = identity(entry['floor_id'], 'floor ID')
        polygon = Polygon([vector(point, 2) for point in entry['boundary_m']])
        if polygon.is_empty or not polygon.is_valid or polygon.area <= 0:
            raise ValueError(f'Invalid blocked region polygon on {floor_id}')
        regions.setdefault(floor_id, []).append(polygon)
    return {**scene, 'rooms': list(rooms.values())}, passages, {
        floor_id: union_all(polygons) for floor_id, polygons in regions.items()
    }


def rasterize(layer, resolution, *, top_down=False, max_cells=None):
    free = shape(layer['free_space']) if layer['free_space'] else Polygon()
    occupied = shape(layer['occupied_space']) if layer['occupied_space'] else Polygon()
    bounds = total_bounds([free, occupied, *(shape(room['geometry']) for room in layer['rooms'])])
    xmin, ymin = (math.floor(value / resolution) - 1 for value in bounds[:2])
    xmax, ymax = (math.ceil(value / resolution) + 1 for value in bounds[2:])
    width, height = xmax - xmin, ymax - ymin
    if max_cells is not None and width * height > max_cells:
        raise ValueError('Live occupancy scene exceeds the grid size limit; use a coarser resolution')
    origin = [xmin * resolution, ymin * resolution, 0.0]
    prepare(free)
    prepare(occupied)
    boundaries = np.arange(xmin, xmax + 1) * resolution
    row_indices = range(ymax - 1, ymin - 1, -1) if top_down else range(ymin, ymax)

    def rows():
        for row in row_indices:
            cells = box(boundaries[:-1], row * resolution, boundaries[1:], (row + 1) * resolution)
            pixels = np.full(width, UNKNOWN, dtype=np.uint8)
            pixels[covers(free, cells)] = FREE
            pixels[intersects(occupied, cells)] = OCCUPIED
            yield pixels

    return Grid(origin, width, height, rows())


def write_floor(layer, output, stem, resolution):
    # PGM rows start at the top. ROS occupancy starts at the lower-left origin.
    grid = rasterize(layer, resolution, top_down=True)
    width, height, origin = grid.width, grid.height, grid.origin
    image_name = f'{stem}.pgm'
    with (output / image_name).open('xb') as image:
        image.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        for row in grid.rows:
            image.write(row.tobytes())

    yaml_name = f'{stem}.yaml'
    (output / yaml_name).write_text(
        f'image: {image_name}\nmode: trinary\nresolution: {resolution}\norigin: {origin}\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='utf-8',
    )
    return {
        'id': layer['id'], 'elevation_m': layer['elevation_m'], 'yaml': yaml_name,
        'image': image_name, 'origin': origin, 'width': width, 'height': height,
        'room_uuids': [room['uuid'] for room in layer['rooms']],
        'connections': layer['connections'],
    }


def export(map_path, output, *, settings=Settings(), resolution=0.05, overrides=None):
    if isinstance(resolution, bool) or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Resolution must be finite and positive')
    scene = load_map(map_path)
    passages, blocked_regions = {}, {}
    if overrides is not None:
        scene, passages, blocked_regions = load_overrides(overrides, scene)
    result = build(scene, settings, passages=passages, blocked_regions=blocked_regions)

    output = Path(output)
    output.mkdir(parents=True)
    try:
        manifest = {
            'format': 'aplc.nav2_maps', 'schema_version': 1, 'source_map_id': scene['map_id'],
            'frame_id': scene['frame_id'], 'resolution_m': resolution, 'settings': result['settings'],
            'floors': [write_floor(layer, output, f'floor-{index:02d}', resolution)
                       for index, layer in enumerate(result['floors'], start=1)],
            'warnings': result['warnings'],
        }
        (output / 'manifest.json').write_text(json.dumps(manifest, indent=2, allow_nan=False) + '\n',
                                              encoding='utf-8')
    except (OSError, ValueError, OverflowError, ShapelyError):
        rmtree(output)
        raise
    return manifest
