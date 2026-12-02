import json
from pathlib import Path
import tempfile
import unittest
from aplc_scene import nav
from aplc_scene.map import validate_map


def plane(uid, rooms, label, boundary, normal):
    g = dict(type='plane', boundary_m=boundary, normal=normal)
    return dict(uuid=uid, room_uuids=rooms, labels=[label],
                pose=dict(position_m=[0, 0, 0], orientation_xyzw=[0, 0, 0, 1], scale=[1, 1, 1]),
                geometry=g, plane=g)


def floor(uid, room, x0, y0, x1, y1, z):
    return plane(uid, [room], 'FLOOR', [[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]], [0, 0, 1])


def wall(uid, room, a, b, z0, z1, label='WALL_FACE'):
    dx, dy = b[0]-a[0], b[1]-a[1]; L = (dx*dx+dy*dy)**0.5
    return plane(uid, [room], label, [[a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]],
                 [-dy/L, dx/L, 0])


def scene():
    """Two 4 x 3 m rooms either side of a 0.25 m thick wall at x = 0 with a 1 m door
    at y = 1.5, captured as a frame on each face; a small room 3 m up."""
    anchors = [floor('fa', 'a', -4, 0, 0, 3, 0), floor('fb', 'b', 0.25, 0, 4.25, 3, 0.02),
               floor('fc', 'c', 0, 0, 2, 2, 3.0)]
    for room, x0, x1 in (('a', -4, 0), ('b', 0.25, 4.25)):
        corners = [(x0, 0), (x1, 0), (x1, 3), (x0, 3)]
        for k in range(4):
            anchors.append(wall(f'w{room}{k}', room, corners[k], corners[(k+1) % 4], 0, 2.5))
    # The doorway is captured from both rooms, once on each face of the wall.
    anchors.append(wall('da', 'a', (0, 1.0), (0, 2.0), 0.0, 2.0, 'DOOR_FRAME'))
    anchors.append(wall('db', 'b', (0.25, 2.0), (0.25, 1.0), 0.0, 2.0, 'DOOR_FRAME'))
    anchors.append(wall('art', 'a', (-4, 0.5), (-4, 1.5), 0.3, 0.8, 'WALL_ART'))
    anchors.append(wall('high', 'b', (2, 0), (2, 3), 1.5, 2.5))   # above the obstacle band
    rooms = {}
    for a in anchors:
        for r in a['room_uuids']: rooms.setdefault(r, []).append(a['uuid'])
    return validate_map(dict(format='aplc.scene', schema_version=1, map_id='sha256:test', frame_id='map',
                             units='meters', handedness='right', axes='x-forward y-left z-up',
                             alignment=dict(status='unresolved'), provenance={}, annotations={},
                             rooms=[dict(uuid=r, name=None, floor_id=None, anchor_uuids=u,
                                         pose=dict(position_m=[0, 0, 0], orientation_xyzw=[0, 0, 0, 1], scale=[1, 1, 1]))
                                    for r, u in rooms.items()],
                             anchors=anchors))


def cell(grid, x, y):
    i, j = grid.index(x, y)
    return grid.cells[j][i]


class LevelTests(unittest.TestCase):
    def test_levels_cluster_by_height(self):
        levels = nav.floor_levels(scene())
        self.assertEqual([lv['room_uuids'] for lv in levels], [['a', 'b'], ['c']])
        self.assertAlmostEqual(levels[0]['z'], 0.01)
        self.assertEqual(nav.select_level(levels)['index'], 0)
        self.assertEqual(nav.select_level(levels, 1)['index'], 1)
        with self.assertRaises(ValueError): nav.select_level(levels, 2)

    def test_duplicate_door_frames_merge(self):
        data = scene()
        level = nav.floor_levels(data)[0]
        found = nav.doors(data, level)
        self.assertEqual(len(found), 1)
        self.assertEqual(sorted(found[0]['uuids']), ['da', 'db'])
        self.assertEqual(nav.doors(data, nav.floor_levels(data)[1]), [])


class OccupancyTests(unittest.TestCase):
    def setUp(self):
        self.data = scene()
        self.level = nav.floor_levels(self.data)[0]
        self.grid, self.stats = nav.occupancy(self.data, self.level)

    def test_free_occupied_unknown(self):
        g = self.grid
        self.assertEqual(cell(g, -2, 1.5), nav.FREE)
        self.assertEqual(cell(g, 2, 1.5), nav.FREE)       # wall above the band is ignored
        self.assertEqual(cell(g, 0.01, 0.5), nav.OCCUPIED)  # wall faces beside the door
        self.assertEqual(cell(g, 0.26, 2.5), nav.OCCUPIED)
        self.assertEqual(cell(g, 0.12, 0.5), nav.UNKNOWN)   # inside the wall
        self.assertEqual(cell(g, -4, 2.5), nav.OCCUPIED)
        self.assertEqual(cell(g, -4.3, 1.5), nav.UNKNOWN)   # margin outside the building
        self.assertEqual(self.stats['doors'], 1)

    def test_door_is_carved(self):
        for y in (1.2, 1.5, 1.8):
            for x in (-0.1, 0.0, 0.12, 0.25, 0.35):
                self.assertEqual(cell(self.grid, x, y), nav.FREE, (x, y))

    def test_wall_art_is_not_an_obstacle(self):
        segments, _ = nav.obstacles(self.data, self.level, 0.05, 1.0)
        self.assertEqual(len(segments), 8)   # 2 rooms x 4 walls; art, doors and the high wall excluded

    def test_map_server_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = nav.write_occupancy(self.grid, Path(tmp)/'out', self.level)
            yaml = path.read_text()
            self.assertIn('mode: trinary', yaml)
            self.assertIn(f'origin: [{self.grid.x0:.4f}, {self.grid.y0:.4f}, 0.0]', yaml)
            raw = (Path(tmp)/'out'/'map.pgm').read_bytes()
            self.assertTrue(raw.startswith(b'P5\n'))
            self.assertEqual(len(raw.split(b'\n255\n', 1)[1]), self.grid.w*self.grid.h)
            # First image row is the top of the map.
            body = raw.split(b'\n255\n', 1)[1]
            self.assertEqual(list(body[:self.grid.w]), self.grid.cells[-1])
            with self.assertRaises(FileExistsError): nav.write_occupancy(self.grid, Path(tmp)/'out', self.level)


class RouteGraphTests(unittest.TestCase):
    def test_graph_structure(self):
        data = scene()
        geojson, warnings = nav.route_graph(data, nav.floor_levels(data)[0])
        self.assertEqual(warnings, [])
        nodes = {f['properties']['id']: f for f in geojson['features'] if f['geometry']['type'] == 'Point'}
        edges = [f['properties'] for f in geojson['features'] if f['geometry']['type'] == 'MultiLineString']
        self.assertEqual(len(nodes), 4)   # two rooms, two door sides
        self.assertEqual(len(edges), 6)   # three links, both directions
        self.assertFalse({e['id'] for e in edges} & set(nodes))
        for e in edges:
            self.assertIn(e['startid'], nodes); self.assertIn(e['endid'], nodes)
        pairs = {(e['startid'], e['endid']) for e in edges}
        self.assertTrue(all((b, a) in pairs for a, b in pairs))
        rooms = {f['properties']['metadata']['room_uuid']: f['geometry']['coordinates']
                 for f in nodes.values() if f['properties']['metadata']['kind'] == 'room'}
        self.assertEqual(rooms, {'a': [-2.0, 1.5], 'b': [2.25, 1.5]})
        sides = sorted(f['geometry']['coordinates'][0] for f in nodes.values()
                       if f['properties']['metadata']['kind'] == 'door_side')
        self.assertAlmostEqual(sides[0], -0.375, places=3); self.assertAlmostEqual(sides[1], 0.625, places=3)
        self.assertTrue(all(f['properties']['frame'] == 'map' for f in nodes.values()))

    def test_room_without_door_warns(self):
        data = scene()
        geojson, warnings = nav.route_graph(data, nav.floor_levels(data)[1])
        self.assertEqual(len(geojson['features']), 1)
        self.assertTrue(any('No doors' in w for w in warnings))

    def test_nonconvex_room_node_stays_inside(self):
        u = [(0, 0), (3, 0), (3, 3), (2, 3), (2, 1), (1, 1), (1, 3), (0, 3)]
        p = nav.interior_point(u)
        self.assertTrue(nav.inside(p, u))
        self.assertGreater(nav.clearance(p, u), 0.3)

    def test_written_graph_is_json_and_not_overwritten(self):
        data = scene()
        geojson, _ = nav.route_graph(data, nav.floor_levels(data)[0])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'graph.geojson'
            nav.write_route_graph(geojson, path)
            self.assertEqual(json.loads(path.read_text()), geojson)
            with self.assertRaises(FileExistsError): nav.write_route_graph(geojson, path)


if __name__ == '__main__': unittest.main()
