"""1.6.2: keep a gap to obstacles (guard arc + band, blind-zone memory, low obstacles),
no floor tape needed (merged scans), foreign-motion lock, black-box recording."""
import math
import re
import unittest
from pathlib import Path

import numpy as np

import nav_panel
from test_161 import load_without_ros

HERE = Path(__file__).resolve().parent
GUARD = load_without_ros(HERE / 'tron_nav/scripts/tron_guard.py', 'tron_guard_162')
MEMORY = load_without_ros(HERE / 'tron_nav/scripts/tron_scan_memory.py', 'tron_scan_memory_162')
try:
    import yaml  # noqa: F401
    LOC = load_without_ros(HERE / 'tron_nav/scripts/tron_localizer.py', 'tron_localizer_162')
except ImportError:
    LOC = None

RECT = (0.32 + 0.04, 0.32 + 0.04, 0.28 + 0.04)     # footprint + margin, as the guard uses it


class GuardGeometry(unittest.TestCase):
    def test_chair_leg_next_to_the_wheel_blocks_a_curve_towards_it(self):
        leg = np.array([[0.30, 0.40]])                  # front-left, just outside the footprint
        self.assertFalse(GUARD.in_rect(leg, RECT).any())
        self.assertTrue(GUARD.arc_hits(leg, 0.3, 0.5, 1.4, RECT))      # curving left onto it
        self.assertFalse(GUARD.arc_hits(leg, 0.3, -0.5, 1.4, RECT))    # curving away from it

    def test_straight_ahead_reach_is_about_0_8_m(self):
        self.assertTrue(GUARD.arc_hits(np.array([[0.75, 0.0]]), 0.3, 0.0, 1.4, RECT))
        self.assertFalse(GUARD.arc_hits(np.array([[0.85, 0.0]]), 0.3, 0.0, 1.4, RECT))

    def test_side_gap_of_5_cm_is_kept_when_passing(self):
        side = np.array([[0.0, 0.31], [0.5, 0.31], [1.0, 0.31]])      # a wall 3 cm from the footprint
        self.assertTrue(GUARD.arc_hits(side, 0.3, 0.0, 1.4, RECT))
        wall = np.array([[0.0, 0.40], [0.5, 0.40], [1.0, 0.40]])      # 12 cm away: may pass
        self.assertFalse(GUARD.arc_hits(wall, 0.3, 0.0, 1.4, RECT))

    def test_front_band(self):
        self.assertTrue(GUARD.front_band_hits(np.array([[0.6, 0.30]]), 0.32, 0.8, 0.32))
        self.assertFalse(GUARD.front_band_hits(np.array([[0.6, 0.36]]), 0.32, 0.8, 0.32))
        self.assertFalse(GUARD.front_band_hits(np.array([[-0.6, 0.0]]), 0.32, 0.8, 0.32))   # behind
        self.assertFalse(GUARD.front_band_hits(np.zeros((0, 2)), 0.32, 0.8, 0.32))

    def test_turning_in_place_only_blocked_by_what_the_corners_reach(self):
        corner_obstacle = np.array([[0.40, 0.25]])        # in front of the front-left corner
        self.assertTrue(GUARD.arc_hits(corner_obstacle, 0.0, -0.4, 1.0, RECT))    # turning right sweeps it
        self.assertFalse(GUARD.arc_hits(corner_obstacle, 0.0, 0.4, 1.0, RECT))    # turning left moves away
        far = np.array([[0.0, 0.60]])                    # old rule (swept circle 0.475 m + margin) was fine too
        self.assertFalse(GUARD.arc_hits(far, 0.0, 0.5, 1.0, RECT))
        beside = np.array([[0.0, 0.36]])                 # beside the middle: turning does not touch it
        self.assertFalse(GUARD.arc_hits(beside, 0.0, 0.4, 1.0, RECT))   # (old rule: blocked)

    def test_guard_listens_to_the_low_obstacle_scan(self):
        src = (HERE / 'tron_nav/scripts/tron_guard.py').read_text(encoding='utf-8')
        self.assertIn("get_param('~scan', '/tron/scan_obs')", src)
        self.assertIn('inside_body', src)


class BlindMemory(unittest.TestCase):
    def test_leg_seen_then_in_blind_zone_is_kept(self):
        mem = np.zeros((0, 3))
        pose0 = (0.0, 0.0, 0.0)
        mem = MEMORY.update_memory(mem, np.array([[0.8, 0.35]]), pose0, 0.0, 0.5)
        pose1 = (0.6, 0.0, 0.0)                          # drove 0.6 m: leg now 0.2 m ahead, 0.35 left
        mem = MEMORY.update_memory(mem, np.zeros((0, 2)), pose1, 5.0, 0.5)
        pts = MEMORY.blind_points(mem, pose1, 0.5)
        self.assertEqual(len(pts), 1)
        self.assertAlmostEqual(pts[0][0], 0.2, places=6)
        self.assertAlmostEqual(pts[0][1], 0.35, places=6)
        mem = MEMORY.update_memory(mem, np.zeros((0, 2)), pose1, 25.0, 0.5)
        self.assertEqual(len(MEMORY.blind_points(mem, pose1, 0.5)), 1)    # still kept at 25 s
        mem = MEMORY.update_memory(mem, np.zeros((0, 2)), pose1, 31.0, 0.5)
        self.assertEqual(len(mem), 0)                                      # forgotten after 30 s

    def test_visible_points_expire_and_body_points_are_dropped(self):
        mem = MEMORY.update_memory(np.zeros((0, 3)), np.array([[1.0, 0.0], [0.5, 0.1]]), (0, 0, 0), 0.0, 0.5)
        self.assertEqual(len(mem), 2)
        mem = MEMORY.update_memory(mem, np.zeros((0, 2)), (0, 0, 0), 11.0, 0.5)
        self.assertEqual(len(mem), 0)                    # outside the blind zone: the live scan decides
        mem = MEMORY.update_memory(np.zeros((0, 3)), np.array([[0.9, 0.0]]), (0, 0, 0), 0.0, 0.5)
        mem = MEMORY.update_memory(mem, np.zeros((0, 2)), (0.9, 0.0, 0.0), 1.0, 0.5)   # robot on top of it
        self.assertEqual(len(mem), 0)

    def test_merge_puts_short_ranges_into_the_beams(self):
        ranges = np.full(720, np.inf)
        inc = 2 * math.pi / 720
        out = MEMORY.merge_ranges(ranges, -math.pi, inc, np.array([[0.2, 0.0]]))
        k = int(np.argmin(out))
        self.assertAlmostEqual(float(out[k]), 0.2, places=5)
        self.assertAlmostEqual(-math.pi + k * inc, 0.0, places=5)
        self.assertEqual(int(np.isfinite(out).sum()), 1)

    def test_costmap_uses_the_memory_scan(self):
        common = (HERE / 'tron_nav/params/costmap_common.yaml').read_text(encoding='utf-8')
        self.assertIn('topic: /tron/scan_nav', common)
        self.assertRegex(common, r'footprint_padding:\s*0\.05')
        launch = (HERE / 'tron_nav/launch/move_base.launch').read_text(encoding='utf-8')
        self.assertIn('tron_scan_memory.py', launch)


class LowObstacles(unittest.TestCase):
    def test_obstacle_scan_from_6_cm(self):
        src = (HERE / 'tron_nav/scripts/tron_scan_odom.py').read_text(encoding='utf-8')
        self.assertIn("get_param('~obs_min_h', 0.06)", src)
        self.assertIn("get_param('~min_h', 0.12)", src)          # localization scan unchanged
        self.assertIn("'/tron/scan_obs'", src)

    def test_beam_ranges(self):
        odom = load_without_ros(HERE / 'tron_nav/scripts/tron_scan_odom.py', 'tron_scan_odom_162')
        pts = np.array([[1.0, 0.0], [2.0, 0.0], [0.0, 1.5]])
        r = odom.beam_ranges(pts, np.hypot(pts[:, 0], pts[:, 1]), 360)
        self.assertEqual(sorted(r[np.isfinite(r)].tolist()), [1.0, 1.5])


@unittest.skipIf(LOC is None, 'yaml missing')
class MergedScans(unittest.TestCase):
    def test_scans_merge_into_the_last_frame(self):
        p = np.array([[1.0, 0.0]])
        a = (p + [0.05, 0.0], (0.0, 0.0, 0.0))           # robot was 5 cm behind
        b = (p, (0.05, 0.0, 0.0))
        m = LOC.merge_scans([a, b])
        self.assertEqual(len(m), 2)
        self.assertTrue(np.allclose(m, [[1.0, 0.0], [1.0, 0.0]]))

    def test_moved_scans_are_skipped(self):
        p = np.array([[1.0, 0.0]])
        m = LOC.merge_scans([(p, (0.0, 0.0, 0.0)), (p, (0.5, 0.0, 0.0))])
        self.assertEqual(len(m), 1)
        m = LOC.merge_scans([(p, (0.0, 0.0, 0.0)), (p, (0.0, 0.0, math.radians(20)))])
        self.assertEqual(len(m), 1)


class ForeignMotionAndRecording(unittest.TestCase):
    def test_bridge_locks_on_remote_speed(self):
        src = (HERE / 'bridge/tron_cmd_bridge.py').read_text(encoding='utf-8')
        self.assertIn('FOREIGN_SPEED = 0.40', src)
        panel = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
        self.assertIn("'FOREIGN MOTION' in line", panel)

    def test_record_command(self):
        cmd = nav_panel.record_command('http://10.192.1.3:11311', '10.192.1.214', '/tmp/x y/nav')
        self.assertIn("rosbag record --lz4 --split --size=100 --max-splits=5 -o '/tmp/x y/nav'", cmd)
        for topic in ('/tron/scan_nav', '/cmd_vel', '/cmd_vel_nav', '/tron/guard', '/tron/loc_status', '/tf'):
            self.assertIn(' ' + topic, cmd)

    def test_new_texts_have_english(self):
        src = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
        for text in re.findall(r"self\.t\('([^']*(?:idegen mozgás|Rögzítés|gyorsabban mozog)[^']*)'\)", src):
            self.assertNotEqual(nav_panel.tr(text, 'en'), text, text)
        label = re.search(r"'(⌂[^']*Kezdőpont[^']*)'", src).group(1)
        self.assertNotIn('szalag', label)


class NoTape(unittest.TestCase):
    def test_demo_steps_do_not_need_a_floor_mark(self):
        text = (HERE / 'BEMUTATO_HU.txt').read_text(encoding='utf-8')
        self.assertNotIn('szalag', text.lower())
        self.assertIn('2D Pose Estimate', text)


class Version(unittest.TestCase):
    def test_version_everywhere(self):
        self.assertIn('<version>1.6.2</version>', (HERE / 'package.xml').read_text(encoding='utf-8'))
        self.assertIn('tron-control-1.6.2', (HERE / 'install.sh').read_text(encoding='utf-8'))
        self.assertIn("APP_VERSION = '1.6.2'", (HERE / 'tron_control.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
