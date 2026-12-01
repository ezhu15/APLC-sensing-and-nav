import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree

from aplc_scene.map import validate_map

try:
    from aplc_scene.floorplan import Settings, build, export
    from shapely.geometry import Point, shape
except ImportError as exc:
    if 'shapely' not in str(exc):
        raise
    build = None


def add_plane(scene, room, label, coordinates, normal):
    uid = f"{room['uuid']}-{label}-{len(room['anchor_uuids'])}"
    plane = {'type': 'plane', 'normal': normal, 'boundary_m': coordinates}
    anchor = {
        'uuid': uid, 'labels': [label], 'room_uuids': [room['uuid']],
        'pose': {'position_m': coordinates[0], 'orientation_xyzw': [0, 0, 0, 1],
                 'scale': [1, 1, 1]},
        'plane': plane, 'geometry': plane,
    }
    scene['anchors'].append(anchor)
    room['anchor_uuids'].append(uid)
    return uid


def two_rooms(offset=0, elevation=0, overlap=0):
    scene = {'format': 'aplc.scene', 'schema_version': 1, 'map_id': 'fixture',
             'frame_id': 'capture', 'units': 'meters', 'handedness': 'right',
             'rooms': [], 'anchors': []}
    for uid, x1, x2, z in [('left', 0, 3, 0), ('right', 3 + offset - overlap, 6, elevation)]:
        room = {'uuid': uid, 'anchor_uuids': []}
        scene['rooms'].append(room)
        add_plane(scene, room, 'FLOOR', [[x1, 0, z], [x2, 0, z],
                  [x2, 3, z], [x1, 3, z]], [0, 0, 1])
    return scene


def vertical(scene, room, label, x=3, low=0, high=3, bottom=0, top=2.5):
    return add_plane(scene, room, label, [[x, low, bottom], [x, high, bottom],
                     [x, high, top], [x, low, top]], [1, 0, 0])


@unittest.skipIf(build is None, 'Install the floorplan extra')
class FloorplanTests(unittest.TestCase):
    def test_shared_clearance_and_corner_contact(self):
        scene = two_rooms()
        layer = build(validate_map(scene))['floors'][0]
        edge, = layer['connections']
        self.assertEqual(edge['evidence'], 'shared_free_space')
        self.assertEqual(edge['room_uuids'], ['left', 'right'])
        self.assertAlmostEqual(edge['point_m'][0], 3)
        self.assertAlmostEqual(shape(layer['free_space']).area, 18)
        for point in scene['anchors'][1]['plane']['boundary_m']:
            point[1] += 3
        self.assertEqual(build(scene)['floors'][0]['connections'], [])

    def test_wall_blocks_overlapping_room_polygons_even_with_window(self):
        scene = two_rooms(overlap=0.8)
        left = scene['rooms'][0]
        vertical(scene, left, 'WALL_FACE', x=2.7)
        vertical(scene, left, 'WINDOW_FRAME', x=2.7, low=1, high=2, bottom=0.8)
        layer = build(validate_map(scene))['floors'][0]
        self.assertEqual(layer['connections'], [])
        self.assertEqual(shape(layer['free_space']).geom_type, 'MultiPolygon')

    def test_door_must_clear_width_and_unrelated_obstacles(self):
        scene = two_rooms()
        left, right = scene['rooms']
        vertical(scene, left, 'WALL_FACE')
        door = vertical(scene, left, 'DOOR_FRAME', low=1, high=2)
        layer = build(validate_map(scene))['floors'][0]
        self.assertEqual(len(layer['connections']), 1)
        self.assertEqual(build(scene, Settings(min_passage_width_m=1.1))['floors'][0]['connections'], [])
        obstacle = add_plane(scene, right, 'TABLE', [[3, 0.9, 1], [3.5, 0.9, 1],
                             [3.5, 2.1, 1], [3, 2.1, 1]], [0, 0, 1])
        layer = build(validate_map(scene))['floors'][0]
        self.assertEqual(layer['connections'], [])
        self.assertEqual({obj['anchor_uuid']: obj['role'] for obj in layer['objects']}[obstacle],
                         'obstacle')
        self.assertIn(door, {obj['anchor_uuid'] for obj in layer['objects']})

    def test_gap_requires_a_captured_portal(self):
        scene = two_rooms(offset=0.2)
        self.assertEqual(build(scene)['floors'][0]['connections'], [])
        uid = vertical(scene, scene['rooms'][0], 'INVISIBLE_WALL_FACE', low=1, high=2)
        layer = build(validate_map(scene))['floors'][0]
        edge, = layer['connections']
        self.assertEqual(edge['evidence'], 'captured_opening')
        self.assertEqual(edge['anchor_uuids'], [uid])
        self.assertTrue(shape(layer['inferred_free_space']).covers(Point(edge['point_m'])))
        self.assertEqual(build(scene, Settings(max_gap_m=0.1))['floors'][0]['connections'], [])

    def test_layers_keep_elevation_and_honor_floor_ids(self):
        scene = two_rooms(overlap=1, elevation=3)
        result = build(validate_map(scene))
        self.assertEqual([f['elevation_m'] for f in result['floors']], [0, 3])
        self.assertFalse(any(f['connections'] for f in result['floors']))
        scene = two_rooms()
        scene['rooms'][0]['floor_id'] = 'West'
        scene['rooms'][1]['floor_id'] = 'East'
        self.assertEqual({f['id'] for f in build(scene)['floors']}, {'West', 'East'})
        del scene['rooms'][1]['floor_id']
        self.assertEqual([f['id'] for f in build(scene)['floors']], ['West'])

    def test_export_preserves_input_and_existing_output(self):
        scene = two_rooms()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'source.json'
            original = json.dumps(scene)
            source.write_text(original)
            output = root / 'result'
            result = export(source, output, Settings())
            with self.assertRaises(FileExistsError):
                export(source, output, Settings())
            self.assertEqual(source.read_text(), original)
            self.assertEqual(json.loads((output / 'object-map.json').read_text()),
                             json.loads(json.dumps(result)))
            svg = ElementTree.parse(output / 'floorplan.svg')
            self.assertEqual(svg.getroot().tag, '{http://www.w3.org/2000/svg}svg')
