from collections import deque
import json
from math import ceil, hypot
from pathlib import Path
import tempfile
import unittest

from test_floorplan import add_plane, build, two_rooms, vertical

if build is not None:
    import numpy as np

    from aplc_scene.occupancy import FREE, OCCUPIED, UNKNOWN, export


def read_grid(output, floor):
    magic, dimensions, maximum, data = (output / floor['image']).read_bytes().split(b'\n', 3)
    width, height = map(int, dimensions.split())
    assert magic == b'P5' and maximum == b'255'
    return np.frombuffer(data, dtype=np.uint8).reshape(height, width)[::-1]


def cell_at(floor, resolution, x, y):
    return (int((y - floor['origin'][1]) // resolution),
            int((x - floor['origin'][0]) // resolution))


def reachable(grid, source, resolution, radius):
    free = np.pad(grid == FREE, ceil(radius / resolution) + 1)
    valid = free.copy()
    offset = ceil(radius / resolution)
    for dy in range(-offset, offset + 1):
        for dx in range(-offset, offset + 1):
            nearest = hypot(max(abs(dx) - 0.5, 0), max(abs(dy) - 0.5, 0)) * resolution
            if nearest <= radius:
                valid &= np.roll(free, (dy, dx), axis=(0, 1))
    pad = offset + 1
    start = tuple(coordinate + pad for coordinate in source)
    if not valid[start]:
        return set()
    seen = {start}
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        for cell in ((row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)):
            if valid[cell] and cell not in seen:
                seen.add(cell)
                queue.append(cell)
    return {(row - pad, col - pad) for row, col in seen}


@unittest.skipIf(build is None, 'Install the floorplan extra')
class OccupancyTests(unittest.TestCase):
    def test_wall_opening_and_unknown_are_rasterized_in_map_coordinates(self):
        scene = two_rooms()
        left = scene['rooms'][0]
        vertical(scene, left, 'WALL_FACE')
        vertical(scene, left, 'DOOR_FRAME', low=1.6, high=2.6)
        vertical(scene, left, 'WINDOW_FRAME', low=0.1, high=0.8, bottom=0.8)
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / 'source.json'
            source.write_text(json.dumps(scene))
            output = Path(tmp) / 'maps'
            manifest = export(source, output)
            floor, = manifest['floors']
            self.assertEqual(manifest['source_map_id'], 'fixture')
            self.assertEqual(manifest['frame_id'], 'capture')
            self.assertEqual(json.loads((output / 'manifest.json').read_text()), manifest)
            self.assertIn('image: floor-01.pgm\n', (output / floor['yaml']).read_text())
            grid = read_grid(output, floor)

            def at(x, y):
                return grid[cell_at(floor, 0.05, x, y)]

            self.assertEqual(at(-0.02, 1.5), UNKNOWN)
            self.assertEqual(at(2, 1.5), FREE)
            self.assertEqual(at(3, 0.4), OCCUPIED)
            self.assertEqual(at(3, 2.1), FREE)
            left_cell = cell_at(floor, 0.05, 1, 1.5)
            right_cell = cell_at(floor, 0.05, 5, 1.5)
            self.assertIn(right_cell, reachable(grid, left_cell, 0.05, radius=0.30))
            with self.assertRaises(FileExistsError):
                export(source, output)

    def test_overlapping_floors_keep_hazards_on_their_own_level(self):
        scene = two_rooms(overlap=3, elevation=3)
        add_plane(scene, scene['rooms'][1], 'TABLE',
                  [[1, 1, 4], [2, 1, 4], [2, 2, 4], [1, 2, 4]], [0, 0, 1])
        overrides = {
            'source_map_id': 'fixture', 'room_floors': {'left': 'Ground', 'right': 'Upper'},
            'blocked_regions': [{'floor_id': 'Ground', 'boundary_m': [[2, 2], [3, 2], [3, 3], [2, 3]]}],
        }
        with tempfile.TemporaryDirectory() as tmp:
            source, site, output = (Path(tmp) / name for name in ('scene.json', 'site.json', 'maps'))
            source.write_text(json.dumps(scene))
            site.write_text(json.dumps(overrides))
            ground, upper = export(source, output, overrides=site)['floors']
            self.assertEqual([ground['id'], upper['id']], ['Ground', 'Upper'])
            self.assertFalse(ground['connections'] or upper['connections'])
            self.assertEqual([ground['elevation_m'], upper['elevation_m']], [0, 3])
            for floor, table, hazard in ((ground, FREE, OCCUPIED), (upper, OCCUPIED, FREE)):
                grid = read_grid(output, floor)
                self.assertEqual(grid[cell_at(floor, 0.05, 1.5, 1.5)], table)
                self.assertEqual(grid[cell_at(floor, 0.05, 2.5, 2.5)], hazard)
            site.write_text(json.dumps({**overrides, 'source_map_id': 'another-site'}))
            with self.assertRaisesRegex(ValueError, 'source_map_id'):
                export(source, Path(tmp) / 'other-maps', overrides=site)

    def test_quest3s_override_connects_the_rooms_in_the_exported_grid(self):
        maps = Path(__file__).resolve().parents[3] / 'maps'
        scene = maps / 'quest3s_20261201T005435.scene.json'
        site = maps / 'quest3s_20261201T005435.nav2.json'
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / 'maps'
            ground, upper = export(scene, output, overrides=site)['floors']
            self.assertEqual((len(ground['room_uuids']), len(upper['room_uuids'])), (4, 1))
            self.assertEqual(len(ground['connections']), 3)
            cells = [cell_at(ground, 0.05, x, y) for x, y in (
                (1.86, -13.84), (3.08, -3.06), (-2.41, 9.67), (-9.31, -17.56),
            )]
            linked = reachable(read_grid(output, ground), cells[0], 0.05, radius=0.30)
            self.assertTrue(all(cell in linked for cell in cells))
