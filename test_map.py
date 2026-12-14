"""Offline tests of the PCD -> 2D map converter with a synthetic tilted room."""
import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

import map_from_pcd as m

FIELDS = 'x y z intensity normal_x normal_y normal_z curvature'.split()


def write_pcd(path, xyz, mode='binary'):
    n = xyz.shape[0]
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS %s\nSIZE %s\nTYPE %s\nCOUNT %s\nWIDTH %d\nHEIGHT 1\n'
              'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA %s\n'
              % (' '.join(FIELDS), ' '.join(['4'] * 8), ' '.join(['F'] * 8), ' '.join(['1'] * 8), n, n, mode))
    data = np.zeros((n, 8), dtype='<f4')
    data[:, :3] = xyz
    data[:, 3] = 50
    with open(str(path), 'wb') as f:
        f.write(header.encode())
        if mode == 'binary':
            f.write(data.tobytes())
        else:
            np.savetxt(f, data, fmt='%.4f')


def room(tilt_deg=10.0, lidar_height=0.8, seed=0, upside_down=False):
    """6 x 4 m room (x -1..5, y -2..2), a 0.5 m box at (3, 1), ceiling at 2.5 m."""
    rng = np.random.RandomState(seed)
    parts = []
    def surface(n, fx, fy, fz):
        parts.append(np.column_stack([fx(rng, n), fy(rng, n), fz(rng, n)]))
    u = lambda a, b: (lambda r, n: r.uniform(a, b, n))
    c = lambda v: (lambda r, n: np.full(n, v))
    surface(60000, u(-1, 5), u(-2, 2), c(0.0))            # floor
    surface(30000, u(-1, 5), u(-2, 2), c(2.5))            # ceiling (must be ignored)
    for x in (-1.0, 5.0):
        surface(8000, c(x), u(-2, 2), u(0, 2.5))          # end walls
    for y in (-2.0, 2.0):
        surface(12000, u(-1, 5), c(y), u(0, 2.5))         # side walls
    surface(3000, u(2.75, 3.25), u(0.75, 1.25), u(0, 0.5))  # box obstacle
    world = np.concatenate(parts)
    world[:, :2] += rng.normal(0, 0.005, (world.shape[0], 2))
    world[:, 2] += rng.normal(0, 0.01, world.shape[0])
    # Start frame: LiDAR at (0, 0, lidar_height), pitched by tilt_deg about y.
    local = world - np.array([0.0, 0.0, lidar_height])
    t = math.radians(tilt_deg)
    pitch = np.array([[math.cos(t), 0, -math.sin(t)], [0, 1, 0], [math.sin(t), 0, math.cos(t)]])
    local = local.dot(pitch.T)
    if upside_down:  # LiDAR/IMU mounted inverted: start frame z points to the floor
        local = local * np.array([1.0, -1.0, -1.0])
    return local


def cell(report, image, x, y):
    ox, oy, _ = report['origin_m']
    r = report['resolution_m']
    h = image.shape[0]
    return image[h - 1 - int((y - oy) / r), int((x - ox) / r)]


class MapTests(unittest.TestCase):
    def build(self, tilt=10.0, mode='binary', upside_down=False):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'scans.pcd'
            write_pcd(p, room(tilt, upside_down=upside_down), mode)
            image, report = m.build_map([p], resolution=0.05)
            written = m.write_map(image, report, Path(d) / 'room_2d')
            self.assertTrue(Path(written['pgm']).read_bytes().startswith(b'P5\n'))
            yaml = Path(written['yaml']).read_text()
            self.assertIn('image: room_2d.pgm', yaml)
            self.assertIn('resolution: 0.05', yaml)
            again = m.write_map(image, report, Path(d) / 'room_2d')  # never overwrites
            self.assertTrue(again['pgm'].endswith('room_2d_2.pgm'))
            json.loads(Path(d, 'room_2d_report.json').read_text())
            self.assertIn('2D map', m.summary(written))
        return image, report

    def test_tilted_floor_is_levelled(self):
        image, report = self.build(10.0)
        self.assertAlmostEqual(report['floor_tilt_deg'], 10.0, delta=1.0)
        self.assertAlmostEqual(report['start_height_above_floor_m'], 0.8, delta=0.05)

    def test_walls_box_occupied_inside_free_ceiling_ignored(self):
        image, report = self.build(10.0)
        # Coordinates are in the levelled start frame (same as the room within ~1 cm).
        self.assertEqual(cell(report, image, 3.0, 1.0), m.OCCUPIED)       # box
        self.assertEqual(cell(report, image, 1.0, -0.5), m.FREE)          # open floor
        self.assertEqual(cell(report, image, 2.0, 1.99), m.OCCUPIED)      # side wall
        self.assertEqual(cell(report, image, 4.99, 0.0), m.OCCUPIED)      # end wall
        self.assertEqual(cell(report, image, 7.0 - 1.0, 0.0), m.UNKNOWN)  # outside the room
        # A ceiling projected as obstacle would make the whole room black.
        self.assertGreater(report['cells']['free'], 5 * report['cells']['occupied'])

    def test_upside_down_start_frame(self):
        image, report = self.build(6.0, upside_down=True)
        self.assertTrue(report['start_frame_upside_down'])
        self.assertAlmostEqual(report['floor_tilt_deg'], 6.0, delta=1.0)
        self.assertAlmostEqual(report['start_height_above_floor_m'], 0.8, delta=0.05)
        self.assertEqual(cell(report, image, 3.0, 1.0), m.OCCUPIED)   # same place as upright
        self.assertEqual(cell(report, image, 1.0, -0.5), m.FREE)

    def test_ceiling_dominant_upright(self):
        # Upright MID-360 sees mostly upward: more ceiling than floor points.
        with tempfile.TemporaryDirectory() as d:
            pts = room(3.0)
            ceiling = pts[pts[:, 2] > 1.4]
            p = Path(d) / 'scans.pcd'
            write_pcd(p, np.concatenate([pts, ceiling, ceiling]))
            image, report = m.build_map([p])
            self.assertFalse(report['start_frame_upside_down'])
            self.assertAlmostEqual(report['start_height_above_floor_m'], 0.8, delta=0.05)

    def test_rotation_is_proper_and_keeps_heading(self):
        for n in ([0.1, 0.05, 0.99], [0.1, 0.05, -0.99], [0, 0, -1.0], [0, 0, 1.0]):
            n = np.array(n) / np.linalg.norm(n)
            r = m.levelling_rotation(n)
            self.assertAlmostEqual(np.linalg.det(r), 1.0)
            np.testing.assert_allclose(r.dot(n), [0, 0, 1], atol=1e-9)
            self.assertGreater(r.dot([1.0, 0, 0])[0], 0.98)  # x (start heading) kept

    def test_level_input_and_ascii(self):
        image, report = self.build(0.0, mode='ascii')
        self.assertLess(report['floor_tilt_deg'], 1.0)
        self.assertEqual(cell(report, image, 3.0, 1.0), m.OCCUPIED)

    def test_truncated_and_compressed_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'bad.pcd'
            write_pcd(p, room(0.0)[:1000])
            p.write_bytes(p.read_bytes()[:-100])
            with self.assertRaises(m.MapError):
                m.build_map([p])
            q = Path(d) / 'compressed.pcd'
            write_pcd(q, room(0.0)[:1000])
            q.write_bytes(q.read_bytes().replace(b'DATA binary', b'DATA binary_compressed'))
            with self.assertRaises(m.MapError):
                m.build_map([q])

    def test_cli_exit_codes(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'scans.pcd'
            write_pcd(p, room(5.0))
            self.assertEqual(m.main([str(p), '--resolution', '0.1']), 0)
            self.assertTrue(Path(d, Path(d).name + '_2d.pgm').exists())
            self.assertEqual(m.main([str(Path(d) / 'missing.pcd')]), 1)


if __name__ == '__main__':
    unittest.main()
