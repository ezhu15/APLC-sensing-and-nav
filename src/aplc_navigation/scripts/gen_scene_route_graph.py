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
from scipy.ndimage import distance_transform_edt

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


def area(poly):
    return abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]))) / 2


def build(maps_dir, floor_yaml, scene_path, clearance):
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

    used = {n for edge in final_edges for n in edge}
    for n in [n for n in nodes if n not in used]:
        report.append(f'{n}: no edges, left out')
        del nodes[n]
    return nodes, final_edges, report, floor, room_uuid, manifest['source_map_id']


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
    ap.add_argument('-o', '--output', required=True)
    a = ap.parse_args()
    nodes, edges, report, floor, room_uuid, source_map_id = build(a.maps, a.floor, a.scene, a.clearance)
    out = a.output
    if os.path.dirname(out) == '':
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'graphs', out)
    name = Path(out).stem
    with open(out, 'w') as f:
        data = geojson(nodes, edges, name, room_uuid, source_map_id, floor['id'])
        data['aplc']['z'] = round(floor['elevation_m'], 3)
        json.dump(data, f, indent=1)
        f.write('\n')
    for line in report:
        print(line)
    print(f'{len(nodes)} nodes, {len(edges)} edges (each both ways) -> {os.path.normpath(out)}')


if __name__ == '__main__':
    main()
