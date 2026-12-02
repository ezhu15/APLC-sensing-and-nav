"""Navigation exports from a portable aplc.scene map.

* Floor levels: FLOOR anchors clustered by elevation. Each level is exported on
  its own because Nav2 maps and route graphs are two-dimensional.
* Occupancy grid: Nav2 map_server image + YAML (trinary). Floor polygons are
  free, obstacles crossing the height band above the level are occupied,
  everything else is unknown. DOOR_FRAME / OPENING anchors are carved free
  through the walls they sit in.
* Route graph: GeoJSON for nav2_route. One node per room (floor polygon
  centroid), two nodes per door (one on each side), directed edges both ways.
"""
import json
import math
from pathlib import Path

# Labels that never block the robot. Doors and openings are carved instead.
NOT_OBSTACLE = {'FLOOR', 'CEILING', 'WALL_ART', 'WINDOW_FRAME', 'DOOR_FRAME', 'OPENING'}
CARVE = {'DOOR_FRAME', 'OPENING'}
FREE, OCCUPIED, UNKNOWN = 254, 0, 205


def _labels(anchor):
    return set(anchor['labels'])


def _points(anchor):
    g = anchor.get('geometry')
    if g is None: return []
    return g['boundary_m'] if g['type'] == 'plane' else g['corners_m']


def _zrange(points):
    zs = [p[2] for p in points]
    return min(zs), max(zs)


def floor_levels(data, tolerance=0.3):
    """Cluster FLOOR anchors by mean elevation; levels sorted bottom to top."""
    rooms = {r['uuid']: r for r in data['rooms']}
    floors = []
    for a in data['anchors']:
        if 'FLOOR' in _labels(a) and a.get('geometry') and a['geometry']['type'] == 'plane':
            pts = a['geometry']['boundary_m']
            floors.append((sum(p[2] for p in pts)/len(pts), a))
    floors.sort(key=lambda f: f[0])
    levels = []
    for z, a in floors:
        if levels and z-levels[-1]['zs'][-1] <= tolerance:
            levels[-1]['zs'].append(z); levels[-1]['floors'].append(a)
        else:
            levels.append(dict(zs=[z], floors=[a]))
    result = []
    for i, lv in enumerate(levels):
        room_ids = sorted({r for a in lv['floors'] for r in a['room_uuids']})
        result.append(dict(index=i, z=sum(lv['zs'])/len(lv['zs']), floors=lv['floors'],
                           room_uuids=room_ids,
                           area=sum(abs(_area(_xy(a['geometry']['boundary_m']))) for a in lv['floors']),
                           room_names=[rooms[r]['name'] for r in room_ids]))
    return result


def select_level(levels, index=None):
    """Explicit index, else the level nearest z = 0 (the capture's floor origin)."""
    if not levels: raise ValueError('Map has no FLOOR anchors')
    if index is None: return min(levels, key=lambda lv: abs(lv['z']))
    if not 0 <= index < len(levels): raise ValueError(f'Level {index} out of range 0..{len(levels)-1}')
    return levels[index]


# ---------------------------------------------------------------- 2D geometry

def _xy(points):
    return [(p[0], p[1]) for p in points]


def _area(poly):
    return sum(poly[i][0]*poly[i-1][1]-poly[i-1][0]*poly[i][1] for i in range(len(poly)))/-2.0


def centroid(poly):
    a = _area(poly)
    if abs(a) < 1e-9:
        return sum(p[0] for p in poly)/len(poly), sum(p[1] for p in poly)/len(poly)
    cx = cy = 0.0
    for i in range(len(poly)):
        (x0, y0), (x1, y1) = poly[i-1], poly[i]
        c = x0*y1-x1*y0
        cx += (x0+x1)*c; cy += (y0+y1)*c
    return cx/(6*a), cy/(6*a)


def inside(point, poly):
    x, y = point; result = False
    for i in range(len(poly)):
        (x0, y0), (x1, y1) = poly[i-1], poly[i]
        if (y0 > y) != (y1 > y) and x < x0+(y-y0)*(x1-x0)/(y1-y0): result = not result
    return result


def _seg_dist(p, a, b):
    ax, ay = b[0]-a[0], b[1]-a[1]
    L = ax*ax+ay*ay
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0]-a[0])*ax+(p[1]-a[1])*ay)/L))
    return math.hypot(p[0]-a[0]-t*ax, p[1]-a[1]-t*ay)


def clearance(point, poly):
    return min(_seg_dist(point, poly[i-1], poly[i]) for i in range(len(poly)))


def interior_point(poly, step=0.05):
    """Room node position: the centroid, unless it is outside the room or hugs a wall
    (non-convex rooms); then the sampled point farthest from the edges."""
    c = centroid(poly)
    xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
    best, best_d = None, -1.0
    y = min(ys)+step/2
    while y < max(ys):
        x = min(xs)+step/2
        while x < max(xs):
            if inside((x, y), poly):
                d = clearance((x, y), poly)
                if d > best_d: best, best_d = (x, y), d
            x += step
        y += step
    if best is None or (inside(c, poly) and clearance(c, poly) >= 0.5*best_d): return c
    return best


def _segments_cross(p1, p2, q1, q2):
    def orient(a, b, c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return d1*d2 < 0 and d3*d4 < 0


def _footprint(points):
    """Vertical plane → its horizontal extent as a 2D segment (extreme points along it)."""
    xy = _xy(points)
    best = (xy[0], xy[0]); best_d = -1
    for i in range(len(xy)):
        for j in range(i+1, len(xy)):
            d = math.dist(xy[i], xy[j])
            if d > best_d: best, best_d = (xy[i], xy[j]), d
    return best


def _convex_hull(pts):
    pts = sorted(set(pts))
    if len(pts) < 3: return pts
    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0]-h[-2][0])*(p[1]-h[-2][1])-(h[-1][1]-h[-2][1])*(p[0]-h[-2][0]) <= 0: h.pop()
            h.append(p)
        return h
    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1]+upper[:-1]


def obstacles(data, level, min_height, max_height):
    """Obstacle shapes crossing the band [z+min_height, z+max_height] above the level.

    Returns (segments, polygons): vertical planes as 2D segments, horizontal
    planes and boxes as 2D polygons.
    """
    lo, hi = level['z']+min_height, level['z']+max_height
    segments, polygons = [], []
    for a in data['anchors']:
        if _labels(a) & NOT_OBSTACLE: continue
        pts = _points(a)
        if not pts: continue
        zmin, zmax = _zrange(pts)
        if zmax < lo or zmin > hi: continue
        g = a['geometry']
        if g['type'] == 'box':
            polygons.append(_convex_hull(_xy(pts)))
        elif abs(g['normal'][2]) < 0.5:
            segments.append(_footprint(pts))
        else:
            polygons.append(_xy(pts))
    return segments, polygons


def doors(data, level, merge_distance=0.5, max_step=0.5):
    """DOOR_FRAME/OPENING anchors whose bottom is near the level; duplicates merged.

    The same doorway is usually captured once from each room, on either face of
    the wall, so parallel frames whose centres are within merge_distance (more
    than a wall's thickness) are treated as one door.
    """
    found = []
    for a in data['anchors']:
        if not _labels(a) & CARVE or not a.get('geometry') or a['geometry']['type'] != 'plane': continue
        pts = a['geometry']['boundary_m']
        zmin, _ = _zrange(pts)
        if abs(zmin-level['z']) > max_step: continue
        a0, a1 = _footprint(pts)
        center = ((a0[0]+a1[0])/2, (a0[1]+a1[1])/2)
        n = a['geometry']['normal']; norm = math.hypot(n[0], n[1])
        if norm < 1e-6: continue
        normal = (n[0]/norm, n[1]/norm)
        door = dict(uuids=[a['uuid']], segment=(a0, a1), segments=[(a0, a1)], center=center,
                    normal=normal, width=math.dist(a0, a1), labels=sorted(_labels(a)))
        dup = next((d for d in found if math.dist(d['center'], center) <= merge_distance
                    and abs(d['normal'][0]*normal[0]+d['normal'][1]*normal[1]) > 0.9), None)
        if dup:
            dup['uuids'].append(a['uuid']); dup['segments'].append((a0, a1))
            k = len(dup['segments'])   # door node positions use the mean centre
            dup['center'] = ((dup['center'][0]*(k-1)+center[0])/k, (dup['center'][1]*(k-1)+center[1])/k)
        else: found.append(door)
    return found


# -------------------------------------------------------------- occupancy grid

class Grid:
    def __init__(self, xmin, ymin, xmax, ymax, resolution):
        self.res = resolution; self.x0 = xmin; self.y0 = ymin
        self.w = max(1, math.ceil((xmax-xmin)/resolution))
        self.h = max(1, math.ceil((ymax-ymin)/resolution))
        self.cells = [[UNKNOWN]*self.w for _ in range(self.h)]   # row 0 = lowest y

    def center(self, i, j):
        return self.x0+(i+0.5)*self.res, self.y0+(j+0.5)*self.res

    def index(self, x, y):
        return math.floor((x-self.x0)/self.res), math.floor((y-self.y0)/self.res)

    def set(self, i, j, value):
        if 0 <= i < self.w and 0 <= j < self.h: self.cells[j][i] = value

    def fill_polygon(self, poly, value):
        ys = [p[1] for p in poly]
        _, j0 = self.index(0, min(ys)); _, j1 = self.index(0, max(ys))
        for j in range(max(0, j0), min(self.h, j1+1)):
            y = self.y0+(j+0.5)*self.res
            xs = []
            for k in range(len(poly)):
                (xa, ya), (xb, yb) = poly[k-1], poly[k]
                if (ya > y) != (yb > y): xs.append(xa+(y-ya)*(xb-xa)/(yb-ya))
            xs.sort()
            for a, b in zip(xs[0::2], xs[1::2]):
                for i in range(max(0, math.ceil((a-self.x0)/self.res-0.5)), min(self.w, math.floor((b-self.x0)/self.res-0.5)+1)):
                    self.cells[j][i] = value

    def draw_segment(self, a, b, value):
        n = max(1, math.ceil(math.dist(a, b)/(self.res/4)))
        for k in range(n+1):
            t = k/n
            self.set(*self.index(a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])), value)

    def fill_band(self, a, b, half_depth, value):
        """Rectangle centred on segment a-b, extending half_depth to each side."""
        dx, dy = b[0]-a[0], b[1]-a[1]; L = math.hypot(dx, dy)
        if L == 0: return
        nx, ny = -dy/L*half_depth, dx/L*half_depth
        self.fill_polygon([(a[0]+nx, a[1]+ny), (b[0]+nx, b[1]+ny), (b[0]-nx, b[1]-ny), (a[0]-nx, a[1]-ny)], value)


def occupancy(data, level, resolution=0.05, min_height=0.05, max_height=1.0,
              margin=0.5, door_depth=0.3):
    floors = [_xy(a['geometry']['boundary_m']) for a in level['floors']]
    segments, polygons = obstacles(data, level, min_height, max_height)
    door_list = doors(data, level)
    pts = [p for f in floors for p in f]
    xmin = min(p[0] for p in pts)-margin; ymin = min(p[1] for p in pts)-margin
    xmax = max(p[0] for p in pts)+margin; ymax = max(p[1] for p in pts)+margin
    # Snap the origin to the resolution so repeated exports line up.
    xmin = math.floor(xmin/resolution)*resolution; ymin = math.floor(ymin/resolution)*resolution
    grid = Grid(xmin, ymin, xmax, ymax, resolution)
    for f in floors: grid.fill_polygon(f, FREE)
    for poly in polygons: grid.fill_polygon(poly, OCCUPIED)
    for a, b in segments: grid.draw_segment(a, b, OCCUPIED)
    for d in door_list:
        # Carve each frame, and the wall between frames captured on opposite faces.
        for seg in d['segments']: grid.fill_band(*seg, door_depth/2, FREE)
        if len(d['segments']) > 1:
            grid.fill_polygon(_convex_hull([p for seg in d['segments'] for p in seg]), FREE)
    return grid, dict(segments=len(segments), polygons=len(polygons), doors=len(door_list))


def write_occupancy(grid, output, level, name='map'):
    output = Path(output); output.mkdir(parents=True, exist_ok=False)
    image = output/f'{name}.pgm'
    header = f'P5\n# aplc.scene level {level["index"]} z={level["z"]:.3f}\n{grid.w} {grid.h}\n255\n'.encode()
    rows = bytes(v for row in reversed(grid.cells) for v in row)   # PGM row 0 is the top (max y)
    image.write_bytes(header+rows)
    yaml = (f'image: {name}.pgm\nmode: trinary\nresolution: {grid.res}\n'
            f'origin: [{grid.x0:.4f}, {grid.y0:.4f}, 0.0]\nnegate: 0\n'
            f'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    (output/f'{name}.yaml').write_text(yaml)
    return output/f'{name}.yaml'


# ----------------------------------------------------------------- route graph

def route_graph(data, level, door_offset=0.5):
    """Nodes and directed edges for nav2_route. Returns (geojson dict, warnings)."""
    rooms = {r['uuid']: r for r in data['rooms']}
    floor_polys = {}
    for a in level['floors']:
        for r in a['room_uuids']: floor_polys[r] = _xy(a['geometry']['boundary_m'])
    segments, _ = obstacles(data, level, 0.05, 1.0)
    warnings, nodes, edges = [], [], []

    def add_node(x, y, **meta):
        nodes.append(dict(id=len(nodes), x=x, y=y, meta=meta)); return nodes[-1]['id']

    room_node = {}
    for rid in level['room_uuids']:
        x, y = interior_point(floor_polys[rid])
        room_node[rid] = add_node(x, y, kind='room', room_uuid=rid, room_name=rooms[rid]['name'])
    pairs = []
    for d in doors(data, level):
        (cx, cy), (nx, ny) = d['center'], d['normal']
        sides = []
        for s in (1, -1):
            p = (cx+s*door_offset*nx, cy+s*door_offset*ny)
            owner = next((rid for rid, poly in floor_polys.items() if inside(p, poly)), None)
            sides.append(add_node(*p, kind='door_side', door_uuids=d['uuids'], room_uuid=owner))
            if owner is None:
                warnings.append(f'Door {d["uuids"][0][:8]}: side point ({p[0]:.2f}, {p[1]:.2f}) is in no room on this level')
            else:
                pairs.append((room_node[owner], sides[-1]))
        pairs.append(tuple(sides))
    if not pairs: warnings.append('No doors on this level: graph has room nodes but no edges')
    by_id = {n['id']: n for n in nodes}
    for a, b in pairs:
        pa, pb = (by_id[a]['x'], by_id[a]['y']), (by_id[b]['x'], by_id[b]['y'])
        if by_id[a]['meta']['kind'] == 'room' and any(_segments_cross(pa, pb, *s) for s in segments):
            warnings.append(f'Edge {a}->{b} crosses a wall; add a waypoint by hand')
        for s, e in ((a, b), (b, a)):
            edges.append(dict(start=s, end=e))
    features = []
    for n in nodes:
        meta = {k: v for k, v in n['meta'].items() if v is not None}
        features.append(dict(type='Feature', properties=dict(id=n['id'], frame=data['frame_id'], metadata=meta),
                             geometry=dict(type='Point', coordinates=[round(n['x'], 4), round(n['y'], 4)])))
    first_edge = len(nodes)   # edge ids must not collide with node ids
    for k, e in enumerate(edges):
        s, t = by_id[e['start']], by_id[e['end']]
        features.append(dict(type='Feature', properties=dict(id=first_edge+k, startid=s['id'], endid=t['id']),
                             geometry=dict(type='MultiLineString',
                                           coordinates=[[[round(s['x'], 4), round(s['y'], 4)],
                                                         [round(t['x'], 4), round(t['y'], 4)]]])))
    geojson = dict(type='FeatureCollection', name='graph',
                   crs=dict(type='name', properties=dict(name='urn:ogc:def:crs:EPSG::3857')),
                   aplc_scene=dict(map_id=data['map_id'], level=level['index'], level_z=round(level['z'], 4)),
                   features=features)
    return geojson, warnings


def write_route_graph(geojson, path):
    content = json.dumps(geojson, indent=1)+'\n'
    with Path(path).open('x') as f: f.write(content)   # never replace a hand-edited graph
