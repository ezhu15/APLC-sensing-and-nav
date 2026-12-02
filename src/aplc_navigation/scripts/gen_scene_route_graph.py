#!/usr/bin/env python3
"""Generate a Nav2 Route Server graph (GeoJSON) for one floor of a Quest scene.

Inputs are what `aplc-scene occupancy` writes (manifest.json + floor-NN.yaml/.pgm) and
the portable scene it was made from (for the room floor polygons). Coordinates are the
scene's map frame, which is also the Gazebo world frame of the world made with
`aplc-scene occupancy-world`, so the graph works in simulation as on the robot.

Graph:
* one node per room (`room_a`, `room_b`, ... largest room first), placed where the room
  is most open (the free cell inside the room's floor polygon farthest from any non-free
  cell);
* one node per doorway (`door_ab`: between room_a and room_b), at the passage point
  the floorplan step found (`connections[].point_m` in the manifest);
* edges room <-> doorway, both directions. Every edge is checked against the map: each
  cell it crosses must be free with at least --clearance meters to the nearest non-free
  cell (half the robot's width plus a margin). An edge that fails is replaced by the
  shortest clear grid path, simplified to straight legs; the corners become extra nodes
  (`room_a__door_ab_1`, ...).

A doorway whose passage point has less clearance than --clearance is reported and left
out (too narrow for the robot). Node ids 0..N-1, edge ids from 1000.

Usage (from the repository root; bare -o filename goes to ../graphs/):
  python3 src/aplc_navigation/scripts/gen_scene_route_graph.py \
      --maps build/nav2-maps/quest3s_20261201T005435 --floor floor-01.yaml \
      --scene maps/quest3s_20261201T005435.scene.json -o quest3s_floor1_route.geojson
"""
import argparse
import heapq
import json
import math
import os
import string
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, label

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'tools' / 'scene_converter'))
from aplc_scene.occupancy_world import classify, read_map_yaml, read_pgm  # noqa: E402

# Robot footprint 0.42 x 0.54 m (nav2_route_demo.yaml): half width 0.27 m.
DEFAULT_CLEARANCE = 0.30


class Grid:
    def __init__(self, yaml_path):
        meta = read_map_yaml(yaml_path)
        occupied, free = classify(read_pgm(meta['image']), meta)
        self.free = free & ~occupied                  # row 0 = lowest y
        self.res = meta['resolution']
        self.ox, self.oy = meta['origin'][:2]
        self.h, self.w = self.free.shape
        # Distance from each cell centre to the nearest non-free cell centre, minus half a
        # cell: the clear radius around that cell's centre (conservative).
        self.clear = distance_transform_edt(self.free) * self.res - self.res / 2

    def cell(self, x, y):
        return int((y - self.oy) // self.res), int((x - self.ox) // self.res)

    def xy(self, rc):
        r, c = rc
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def clearance_at(self, x, y):
        r, c = self.cell(x, y)
        if not (0 <= r < self.h and 0 <= c < self.w):
            return -1.0
        return float(self.clear[r, c])

    def segment_ok(self, a, b, need):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2)) + 1)
        return all(self.clearance_at(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) >= need
                   for t in np.linspace(0.0, 1.0, n))

    def grid_path(self, a, b, need):
        """A* over 8-connected cells with clearance >= need; list of cells or None."""
        ok = self.clear >= need
        s, g = self.cell(*a), self.cell(*b)
        for rc in (s, g):
            if not (0 <= rc[0] < self.h and 0 <= rc[1] < self.w and ok[rc]):
                return None
        steps = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        heur = lambda rc: math.hypot(rc[0] - g[0], rc[1] - g[1])
        best, came = {s: 0.0}, {}
        queue = [(heur(s), s)]
        while queue:
            _, cur = heapq.heappop(queue)
            if cur == g:
                path = [cur]
                while cur in came:
                    cur = came[cur]
                    path.append(cur)
                return path[::-1]
            for dr, dc, cost in steps:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not (0 <= nxt[0] < self.h and 0 <= nxt[1] < self.w) or not ok[nxt]:
                    continue
                d = best[cur] + cost
                if d < best.get(nxt, math.inf):
                    best[nxt], came[nxt] = d, cur
                    heapq.heappush(queue, (d + heur(nxt), nxt))
        return None

    def legs(self, a, b, need):
        """Straight legs from a to b that keep `need` clearance: [a, corner..., b] or None."""
        if self.segment_ok(a, b, need):
            return [a, b]
        cells = self.grid_path(a, b, need)
        if cells is None:
            return None
        pts = [a] + [self.xy(rc) for rc in cells[1:-1]] + [b]
        out, i = [a], 0
        while i < len(pts) - 1:      # greedy line-of-sight simplification
            j = len(pts) - 1
            while j > i + 1 and not self.segment_ok(pts[i], pts[j], need):
                j -= 1
            out.append(pts[j])
            i = j
        return out


def polygon_mask(grid, poly):
    """Cells whose centre is inside the polygon (even-odd rule)."""
    rows, cols = np.mgrid[0:grid.h, 0:grid.w]
    x = grid.ox + (cols + 0.5) * grid.res
    y = grid.oy + (rows + 0.5) * grid.res
    inside = np.zeros((grid.h, grid.w), bool)
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        crosses = (y0 > y) != (y1 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            xc = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
        inside ^= crosses & (x < xc)
    return inside


def room_polygons(scene, room_uuids):
    polys = {uid: [] for uid in room_uuids}
    for anchor in scene['anchors']:
        g = anchor.get('geometry')
        if 'FLOOR' in anchor['labels'] and g and g['type'] == 'plane':
            for uid in anchor['room_uuids']:
                if uid in polys:
                    polys[uid].append([(p[0], p[1]) for p in g['boundary_m']])
    return polys


def thin(mask):
    """Zhang-Suen thinning: one-cell-wide centre lines of a binary mask."""
    img = np.pad(mask.astype(np.uint8), 1)
    while True:
        changed = False
        for step in (0, 1):
            p2, p3, p4 = img[:-2, 1:-1], img[:-2, 2:], img[1:-1, 2:]
            p5, p6, p7 = img[2:, 2:], img[2:, 1:-1], img[2:, :-2]
            p8, p9 = img[1:-1, :-2], img[:-2, :-2]
            ring = [p2, p3, p4, p5, p6, p7, p8, p9, p2]
            b = sum(ring[:8])
            a = sum(((ring[i] == 0) & (ring[i + 1] == 1)).astype(np.uint8) for i in range(8))
            if step == 0:
                c1, c2 = p2 * p4 * p6, p4 * p6 * p8
            else:
                c1, c2 = p2 * p4 * p8, p2 * p6 * p8
            core = img[1:-1, 1:-1]
            kill = (core == 1) & (b >= 2) & (b <= 6) & (a == 1) & (c1 == 0) & (c2 == 0)
            if kill.any():
                core[kill] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1].astype(bool)


NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def skeleton_branches(skel):
    """Branches of a skeleton between its key cells (ends and junctions): [(key, key, [cells])]."""
    cells = set(zip(*np.nonzero(skel)))
    nb = lambda c: [(c[0] + dr, c[1] + dc) for dr, dc in NEIGHBOURS if (c[0] + dr, c[1] + dc) in cells]
    key = {c for c in cells if len(nb(c)) != 2}
    if not key and cells:
        key = {next(iter(cells))}              # a closed loop: start anywhere
    branches, seen = [], set()
    for k in key:
        for n in nb(k):
            if (k, n) in seen:
                continue
            path, prev, cur = [k, n], k, n
            while cur not in key:
                nxt = [c for c in nb(cur) if c != prev and c not in path[-3:]]
                if not nxt:
                    break
                prev, cur = cur, nxt[0]
                path.append(cur)
            seen.add((k, path[1]))
            seen.add((path[-1], path[-2]))
            branches.append((k, path[-1], path))
    return branches, key


def add_aisles(grid, room_mask, prefix, clearance, spacing, report):
    """Aisle nodes and edges along the centre lines of the room's free space that the robot
    fits through: (nodes {name: (x, y)}, edges [(a, b)])."""
    passable = room_mask & grid.free & (grid.clear >= clearance)
    skel = thin(passable)
    branches, _ = skeleton_branches(skel)
    length = lambda cells: sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(cells, cells[1:])) * grid.res
    degree = {}
    for a, b, _ in branches:
        degree[a] = degree.get(a, 0) + 1
        degree[b] = degree.get(b, 0) + 1
    # Drop short dead-end spurs (thinning noise at corners).
    branches = [br for br in branches if not ((degree[br[0]] == 1 or degree[br[1]] == 1) and length(br[2]) < 0.8)]
    nodes, edges, where = {}, [], {}

    def node_at(cell):
        xy = grid.xy(cell)
        for name, p in nodes.items():                # merge nodes closer than 0.5 m
            if math.dist(p, xy) < 0.5:
                return name
        name = f'{prefix}{len(nodes) + 1}'
        nodes[name] = xy
        return name

    narrowest = []
    for a, b, cells in branches:
        L = length(cells)
        pieces = max(1, round(L / spacing))
        idx = [round(i * (len(cells) - 1) / pieces) for i in range(pieces + 1)]
        chain = [node_at(cells[i]) for i in idx]
        chain = [n for i, n in enumerate(chain) if i == 0 or n != chain[i - 1]]
        edges += [(u, v) for u, v in zip(chain, chain[1:])]
        narrowest.append(min(grid.clear[c] for c in cells))
    if narrowest:
        report.append(f'{prefix}*: {len(nodes)} aisle nodes, {len(set(map(frozenset, edges)))} aisle edges; narrowest '
                      f'passable aisle {2 * min(narrowest):.2f} m wide (clearance {clearance} m: the robot needs '
                      f'{2 * clearance:.2f} m, its width plus a margin)')
    # Gaps the robot does not fit through but a person might (0.4 m wide or more), for the
    # report: centre-line segments of the room's free space that are too narrow throughout.
    # (The centre line of all the room's free space, where it is narrower than the robot.)
    centre = thin(room_mask & grid.free & (grid.clear >= 0.1))
    tight = centre & (grid.clear >= 0.2) & (grid.clear < clearance)
    lab, n = label(tight, structure=np.ones((3, 3)))
    gaps = []
    for k in range(1, n + 1):
        cells = list(zip(*np.nonzero(lab == k)))
        L = len(cells) * grid.res
        if L >= 0.3:
            width = 2 * min(grid.clear[c] for c in cells)
            x, y = grid.xy(cells[len(cells) // 2])
            gaps.append((width, x, y, L))
    for width, x, y, L in sorted(gaps, key=lambda g: -g[3])[:10]:
        report.append(f'{prefix}*: gap near ({x:.1f}, {y:.1f}), {width:.2f} m wide at its narrowest: '
                      f'TOO NARROW for the robot (needs {2 * clearance:.2f} m), not in the graph')
    return nodes, edges


def area(poly):
    return abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]))) / 2


def build(maps_dir, floor_yaml, scene_path, clearance, aisle_tables=3, aisle_spacing=1.5, extra=()):
    maps_dir = Path(maps_dir)
    manifest = json.loads((maps_dir / 'manifest.json').read_text())
    floor = next((f for f in manifest['floors'] if f['yaml'] == floor_yaml), None)
    if floor is None:
        sys.exit(f'{floor_yaml} not in manifest; floors: {[f["yaml"] for f in manifest["floors"]]}')
    grid = Grid(maps_dir / floor_yaml)
    scene = json.loads(Path(scene_path).read_text())
    if scene.get('map_id') != manifest['source_map_id']:
        sys.exit('scene map_id does not match manifest source_map_id')
    polys = room_polygons(scene, floor['room_uuids'])

    report = []
    rooms = []
    for uid in floor['room_uuids']:
        if not polys[uid]:
            report.append(f'room {uid[:8]}: no floor polygon, skipped')
            continue
        mask = np.zeros_like(grid.free)
        for poly in polys[uid]:
            mask |= polygon_mask(grid, poly)
        rooms.append(dict(uuid=uid, mask=mask, area=sum(area(p) for p in polys[uid])))
    rooms.sort(key=lambda r: -r['area'])
    others = lambda r: np.logical_or.reduce([o['mask'] for o in rooms if o is not r] or [np.zeros_like(r['mask'])])
    nodes, letter, room_uuid = {}, {}, {}
    for i, room in enumerate(rooms):
        letter[room['uuid']] = string.ascii_lowercase[i]
        own = room['mask'] & ~others(room)            # prefer cells no other room claims
        cand = own if (own & grid.free).any() else room['mask']
        score = np.where(cand & grid.free, grid.clear, -1.0)
        rc = np.unravel_index(np.argmax(score), score.shape)
        name = f'room_{letter[room["uuid"]]}'
        if score[rc] < clearance:
            report.append(f'{name}: widest point has {score[rc]:.2f} m clearance < {clearance} m, skipped')
            continue
        nodes[name] = grid.xy(rc)
        room_uuid[name] = room['uuid']
        report.append(f'{name}: room {room["uuid"][:8]}, {room["area"]:.1f} m^2, node at '
                      f'({nodes[name][0]:.2f}, {nodes[name][1]:.2f}), clearance {score[rc]:.2f} m')

    edges = []
    for conn in floor['connections']:
        a, b = sorted(conn['room_uuids'], key=lambda u: letter.get(u, '~'))
        if a not in letter or b not in letter:
            continue
        ra, rb = f'room_{letter[a]}', f'room_{letter[b]}'
        name = f'door_{letter[a]}{letter[b]}'
        k = 2
        while name in nodes:
            name = f'door_{letter[a]}{letter[b]}{k}'
            k += 1
        p = tuple(conn['point_m'][:2])
        c = grid.clearance_at(*p)
        if c < clearance:
            report.append(f'{name}: passage at ({p[0]:.2f}, {p[1]:.2f}) has {c:.2f} m clearance '
                          f'(< {clearance} m): TOO NARROW for the robot, left out')
            continue
        report.append(f'{name}: {conn.get("evidence", "?")} at ({p[0]:.2f}, {p[1]:.2f}), clearance {c:.2f} m')
        nodes[name] = p
        for room in (ra, rb):
            if room in nodes:
                edges.append((room, name))

    # Aisles: rooms with at least `aisle_tables` TABLE anchors get nodes along the centre
    # lines of their passable free space, joined to the room and doorway nodes.
    aisle_edges = []
    if aisle_tables:
        for room in rooms:
            tables = sum(1 for a in scene['anchors'] if 'TABLE' in a['labels'] and room['uuid'] in a['room_uuids'])
            if tables < aisle_tables:
                continue
            L = letter[room['uuid']]
            anodes, aedges = add_aisles(grid, room['mask'], f'aisle_{L}', clearance, aisle_spacing, report)
            nodes.update(anodes)
            aisle_edges += aedges
            # Join the room's node and its doorways to the nearest aisle nodes in sight.
            for n in [f'room_{L}'] + [d for d in nodes if d.startswith('door_') and L in d[5:7]]:
                if n not in nodes:
                    continue
                near = sorted(anodes, key=lambda m: math.dist(nodes[n], anodes[m]))
                joined = 0
                for m in near[:6]:
                    if math.dist(nodes[n], anodes[m]) < 0.05:
                        continue
                    if grid.segment_ok(nodes[n], anodes[m], clearance):
                        aisle_edges.append((n, m))
                        joined += 1
                        if joined == 2:
                            break
                if not joined:
                    report.append(f'{n}: no aisle node in sight with {clearance} m clearance')
    # Named goal nodes (--node name,x,y): moved to the nearest cell where the robot fits and
    # joined to up to two nodes in sight (aisle nodes first).
    for name, x, y in extra:
        ok = grid.free & (grid.clear >= clearance)
        rows, cols = np.nonzero(ok)
        cx, cy = grid.ox + (cols + 0.5) * grid.res, grid.oy + (rows + 0.5) * grid.res
        i = int(np.argmin((cx - x) ** 2 + (cy - y) ** 2))
        p = (float(cx[i]), float(cy[i]))
        others = sorted((m for m in nodes if m != name), key=lambda m: (not m.startswith('aisle'), math.dist(nodes[m], p)))
        joined = [m for m in others if math.dist(nodes[m], p) < 4.0 and grid.segment_ok(p, nodes[m], clearance)][:2]
        nodes[name] = p
        aisle_edges += [(name, m) for m in joined]
        report.append(f'{name}: asked ({x:.2f}, {y:.2f}), placed at ({p[0]:.2f}, {p[1]:.2f}) '
                      f'({math.dist(p, (x, y)):.2f} m away), clearance {grid.clearance_at(*p):.2f} m, '
                      f'joined to {", ".join(joined) or "nothing (no node in sight)"}')
    edges += [e for e in aisle_edges if e[0] != e[1]]
    seen = set()
    edges = [e for e in edges if not (frozenset(e) in seen or seen.add(frozenset(e)))]

    # Expand each edge into clear straight legs.
    final_edges = []
    for s, e in edges:
        legs = grid.legs(nodes[s], nodes[e], clearance)
        if legs is None:
            report.append(f'edge {s} - {e}: no path with {clearance} m clearance, left out')
            continue
        names = [s]
        for i, pt in enumerate(legs[1:-1], start=1):
            corner = f'{s}__{e}_{i}'
            nodes[corner] = pt
            names.append(corner)
        names.append(e)
        if len(names) > 2:
            report.append(f'edge {s} - {e}: routed around an obstacle with {len(names) - 2} corner(s)')
        final_edges += list(zip(names, names[1:]))

    # Keep only the part of the graph connected to the largest room's node: a piece the
    # robot cannot reach from there is no use as a goal.
    adj = {}
    for a, b in final_edges:
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)
    start = next((n for n in nodes if n.startswith('room_') and n in adj), None)
    if start:
        seen, todo = {start}, [start]
        while todo:
            for m in adj[todo.pop()]:
                if m not in seen:
                    seen.add(m)
                    todo.append(m)
        cut = sorted(n for n in adj if n not in seen)
        if cut:
            report.append(f'not connected to {start}, left out: {", ".join(cut)}')
        final_edges = [(a, b) for a, b in final_edges if a in seen and b in seen]
    used = {n for edge in final_edges for n in edge}
    for n in [n for n in nodes if n not in used]:
        report.append(f'{n}: no edges, left out')
        del nodes[n]
    # Landmarks for checking a live Quest scene against this graph (live_route): the anchors
    # aplc_scene_ros labels with their UUID (window frames, wall art) on this floor's rooms.
    landmarks = {}
    for a in scene['anchors']:
        if set(a['labels']) & {'WALL_ART', 'WINDOW_FRAME'} and set(a['room_uuids']) & set(floor['room_uuids']):
            landmarks[a['uuid'][:8]] = [round(v, 3) for v in a['pose']['position_m']]
    return nodes, final_edges, report, floor, room_uuid, manifest['source_map_id'], landmarks


def geojson(nodes, edges, name, room_uuid=None, source_map_id=None, floor=None):
    """Room nodes carry the scan's room UUID (metadata.room_uuid) so a live Quest scene can
    be checked against the graph; the collection carries the source map ID and floor."""
    room_uuid = room_uuid or {}
    ids = {n: i for i, n in enumerate(nodes)}
    features = [{
        'type': 'Feature',
        'properties': {'id': ids[n], 'frame': 'map', 'metadata': dict(
            {'name': n}, **({'room_uuid': room_uuid[n]} if n in room_uuid else {}))},
        'geometry': {'type': 'Point', 'coordinates': [round(x, 3), round(y, 3)]},
    } for n, (x, y) in nodes.items()]
    edge_id = 1000
    for a, b in edges:
        for s, e in ((a, b), (b, a)):
            features.append({
                'type': 'Feature',
                'properties': {'id': edge_id, 'startid': ids[s], 'endid': ids[e],
                               'metadata': {'name': f'{s}->{e}'}},
                'geometry': {'type': 'MultiLineString', 'coordinates': [[
                    [round(v, 3) for v in nodes[s]], [round(v, 3) for v in nodes[e]]]]},
            })
            edge_id += 1
    out = {'type': 'FeatureCollection', 'name': name,
            'crs': {'type': 'name', 'properties': {'name': 'urn:ogc:def:crs:EPSG::3857'}},
            'features': features}
    if source_map_id:
        out['aplc'] = {'source_map_id': source_map_id, 'floor_id': floor, 'z': None}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--maps', required=True, help='aplc-scene occupancy output directory')
    ap.add_argument('--floor', default='floor-01.yaml', help='floor YAML name in the manifest')
    ap.add_argument('--scene', required=True, help='portable scene the maps were made from')
    ap.add_argument('--clearance', type=float, default=DEFAULT_CLEARANCE,
                    help='required clear radius along edges (m); robot half width is 0.27')
    ap.add_argument('--aisle-tables', type=int, default=3,
                    help='rooms with at least this many TABLE anchors get aisle nodes (0 = none)')
    ap.add_argument('--aisle-spacing', type=float, default=1.5, help='aisle node spacing (m)')
    ap.add_argument('--node', action='append', default=[], metavar='NAME,X,Y',
                    help='extra named goal node, e.g. podium,22.1,-1.8 (repeatable)')
    ap.add_argument('-o', '--output', required=True)
    a = ap.parse_args()
    nodes, edges, report, floor, room_uuid, source_map_id, landmarks = build(a.maps, a.floor, a.scene, a.clearance,
                                                                  a.aisle_tables, a.aisle_spacing,
                                                                  [(n, float(x), float(y)) for n, x, y in
                                                                   (v.split(',') for v in a.node)])
    out = a.output
    if os.path.dirname(out) == '':
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'graphs', out)
    name = Path(out).stem
    with open(out, 'w') as f:
        data = geojson(nodes, edges, name, room_uuid, source_map_id, floor['id'])
        data['aplc']['z'] = round(floor['elevation_m'], 3)
        data['aplc']['landmarks'] = landmarks
        json.dump(data, f, indent=1)
        f.write('\n')
    for line in report:
        print(line)
    print(f'{len(nodes)} nodes, {len(edges)} edges (each both ways) -> {os.path.normpath(out)}')


if __name__ == '__main__':
    main()
