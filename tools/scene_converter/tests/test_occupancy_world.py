from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

try:
    import numpy as np
    from aplc_scene.occupancy_world import merge_rectangles, wall_cells, world_sdf
except ImportError:  # numpy is part of the floorplan extra
    np = None

FREE, UNKNOWN, OCCUPIED = 255, 127, 0


def write_map(directory, pixels, resolution=0.1, origin=(-1.0, -2.0)):
    """pixels: list of rows, top row first (as in the PGM)."""
    directory = Path(directory)
    h, w = len(pixels), len(pixels[0])
    data = bytes(v for row in pixels for v in row)
    (directory / 'm.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode() + data)
    (directory / 'm.yaml').write_text(
        f'image: m.pgm\nmode: trinary\nresolution: {resolution}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return directory / 'm.yaml'


def boxes(sdf):
    out = []
    for c in ET.fromstring(sdf).iter('collision'):
        if c.find('geometry/box') is None:
            continue
        x, y, z = map(float, c.find('pose').text.split()[:3])
        sx, sy, sz = map(float, c.find('geometry/box/size').text.split())
        out.append((x, y, z, sx, sy, sz))
    return out


def covered(bxs, x, y):
    return any(abs(x - bx) < sx / 2 and abs(y - by) < sy / 2 for bx, by, _, sx, sy, _ in bxs)


@unittest.skipIf(np is None, 'Install the floorplan extra (numpy)')
class OccupancyWorldTests(unittest.TestCase):
    def test_rectangles_cover_mask_exactly_once(self):
        rng = np.random.default_rng(3)
        mask = rng.random((23, 31)) < 0.4
        mask[5:15, 4:20] = True
        count = np.zeros(mask.shape, int)
        for col, row, w, h in merge_rectangles(mask):
            count[row:row + h, col:col + w] += 1
        np.testing.assert_array_equal(count, mask.astype(int))

    def test_solid_block_is_one_rectangle(self):
        mask = np.zeros((10, 10), bool)
        mask[2:8, 3:6] = True
        self.assertEqual(merge_rectangles(mask), [(3, 2, 3, 6)])

    def test_unknown_next_to_free_becomes_wall(self):
        occupied = np.zeros((5, 5), bool)
        free = np.zeros((5, 5), bool)
        free[2, 2] = True
        walls = wall_cells(occupied, free)
        self.assertEqual(int(walls.sum()), 8)        # the ring around the free cell
        self.assertFalse(walls[2, 2])
        self.assertFalse(walls[0, 0])                # unknown far from free stays open

    def test_world_walls_doorway_and_coordinates(self):
        # 3 x 7 cells of free space split by a wall column with a one-cell doorway, all
        # surrounded by unknown. Top row of the image = highest y.
        U, F, O = UNKNOWN, FREE, OCCUPIED
        pixels = [
            [U, U, U, U, U, U, U, U, U],
            [U, F, F, F, O, F, F, F, U],
            [U, F, F, F, F, F, F, F, U],   # doorway in the wall column
            [U, F, F, F, O, F, F, F, U],
            [U, U, U, U, U, U, U, U, U],
            [U, U, U, U, U, U, U, U, U],   # unknown not touching free: no wall
        ]
        with tempfile.TemporaryDirectory() as tmp:
            sdf, stats = world_sdf(write_map(tmp, pixels), elevation=0.3, wall_height=2.0)
        bxs = boxes(sdf)
        self.assertGreater(len(bxs), 0)
        res, ox, oy = 0.1, -1.0, -2.0

        def centre(col, image_row):           # image row -> map row from the bottom
            return ox + (col + 0.5) * res, oy + (len(pixels) - 1 - image_row + 0.5) * res

        self.assertTrue(covered(bxs, *centre(4, 1)))    # occupied wall cell
        self.assertTrue(covered(bxs, *centre(0, 2)))    # unknown border cell
        self.assertFalse(covered(bxs, *centre(4, 2)))   # doorway is open
        self.assertFalse(covered(bxs, *centre(2, 2)))   # free
        self.assertFalse(covered(bxs, *centre(4, 5)))   # unknown away from free
        for _, _, z, _, _, sz in bxs:
            self.assertAlmostEqual(z, 0.3 + 1.0)
            self.assertAlmostEqual(sz, 2.0)
        plane = ET.fromstring(sdf).find("world/model[@name='ground_plane']/pose").text.split()
        self.assertAlmostEqual(float(plane[2]), 0.3)
        self.assertEqual(ET.fromstring(sdf).find('world').get('name'), 'house_ramp')
        self.assertEqual(stats['free_cells'], 3 * 7 - 2)


if __name__ == '__main__':
    unittest.main()
