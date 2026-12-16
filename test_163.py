"""1.6.3: Normál / Szűk navigation mode, back out when stuck, robot-vacuum style pop-ups,
battery warning. Pure functions only (runs on Windows too)."""
import sys
import unittest
from pathlib import Path

import numpy as np

import nav_panel
from test_161 import load_without_ros

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'tron_nav/scripts'))
import nav_modes  # noqa: E402

GUARD = load_without_ros(HERE / 'tron_nav/scripts/tron_guard.py', 'tron_guard_163')
GUARD.String = str            # std_msgs is stubbed: keep the event text


class Modes(unittest.TestCase):
    def test_normal_is_the_162_setup(self):
        n = nav_modes.MODES['normal']
        self.assertEqual((n['padding'], n['inflation_radius'], n['cost_scaling_factor']), (0.05, 0.70, 3.0))
        self.assertEqual(nav_modes.guard_params('normal'),
                         {'margin': 0.04, 'front_reach': 0.80, 'front_band': 0.04, 'arc_s': 1.4})

    def test_gaps(self):
        self.assertGreaterEqual(nav_modes.min_gap_to_real_body('normal'), 0.10)
        self.assertGreaterEqual(nav_modes.min_gap_to_real_body('tight'), 0.08)
        self.assertLess(nav_modes.min_gap_to_real_body('tight'), nav_modes.min_gap_to_real_body('normal'))

    def test_tight_is_smaller_everywhere(self):
        n, t = nav_modes.MODES['normal'], nav_modes.MODES['tight']
        for k in ('padding', 'inflation_radius', 'occdist_scale', 'max_vel_theta'):
            self.assertLess(t[k], n[k], k)
        for k in ('margin', 'front_reach', 'front_band', 'arc_s'):
            self.assertLess(t['guard'][k], n['guard'][k], k)
        self.assertGreaterEqual(t['max_vel_theta'], 0.3)   # TRON1 does not turn much below 0.15-0.3 rad/s

    def test_reconfigure_targets_cover_both_costmaps_and_dwa(self):
        servers = [s for s, _ in nav_modes.reconfigure_targets('tight')]
        for s in ('/move_base/local_costmap', '/move_base/global_costmap', '/move_base/local_costmap/inflation_layer',
                  '/move_base/global_costmap/inflation_layer', '/move_base/DWAPlannerROS'):
            self.assertIn(s, servers)

    def test_unknown_mode(self):
        with self.assertRaises(ValueError):
            nav_modes.guard_params('fast')

    def test_inflation_layer_name_matches_costmap_config(self):
        text = (HERE / 'tron_nav/params/costmap_common.yaml').read_text(encoding='utf-8')
        text += (HERE / 'tron_nav/params/local_costmap.yaml').read_text(encoding='utf-8') \
            if (HERE / 'tron_nav/params/local_costmap.yaml').exists() else ''
        self.assertIn('inflation_layer', text)

    def test_launch_starts_the_mode_node(self):
        text = (HERE / 'tron_nav/launch/move_base.launch').read_text(encoding='utf-8')
        self.assertIn('tron_mode.py', text)
        for f in ('tron_nav.launch', 'tron_sim.launch'):
            self.assertIn('name="mode"', (HERE / 'tron_nav/launch' / f).read_text(encoding='utf-8'))


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(getattr(m, 'data', m))


class _Twist:
    class _V:
        x = 0.0
        z = 0.0

    def __init__(self):
        self.linear, self.angular = self._V(), self._V()


def guard(points):
    g = GUARD.Guard.__new__(GUARD.Guard)
    g.front, g.half_w, g.back, g.margin = 0.32, 0.28, 0.32, 0.04
    g.backout_enabled, g.backout_wait, g.backout_dist, g.backout_speed, g.backout_max = True, 3.0, 0.25, 0.3, 2
    g.backouts, g.backout_until, g.stuck_since = 0, 0.0, None
    g.pub_ev = _Pub()
    g.scan_xy = np.array(points, dtype=float).reshape(-1, 2)
    g.points = lambda: g.scan_xy
    return g


class BackOut(unittest.TestCase):
    def blocked(self):
        return _Twist(), 'STOP: obstacle ahead, too close to turn'

    def test_backs_out_after_waiting_when_rear_is_clear(self):
        g = guard([[0.45, 0.0], [0.2, 0.40], [-0.2, 0.40]])
        out, why = g.backout_step(100.0, *self.blocked())
        self.assertNotEqual(why, 'backing out')
        out, why = g.backout_step(103.5, *self.blocked())
        self.assertEqual(why, 'backing out')
        self.assertLess(out.linear.x, 0)
        self.assertEqual(out.angular.z, 0.0)
        self.assertTrue(any(m.startswith('BACK OUT') for m in g.pub_ev.msgs))

    def test_never_backs_into_something(self):
        g = guard([[0.45, 0.0], [-0.55, 0.0]])        # something 0.23 m behind the footprint
        g.backout_step(100.0, *self.blocked())
        out, why = g.backout_step(110.0, *self.blocked())
        self.assertNotEqual(why, 'backing out')
        self.assertEqual(out.linear.x, 0.0)

    def test_at_most_backout_max_times(self):
        g = guard([[0.45, 0.0]])
        t, n = 100.0, 0
        for _ in range(40):
            out, why = g.backout_step(t, *self.blocked())
            n += why == 'backing out' and g.backout_until > t and abs(g.backout_until - t - 0.25 / 0.3) < 1e-6
            t += 1.0
        self.assertEqual(g.backouts, 2)

    def test_moving_forward_rearms(self):
        g = guard([[0.45, 0.0]])
        g.backouts = 2
        tw = _Twist()
        tw.linear.x = 0.3
        g.backout_step(100.0, tw, '')
        self.assertEqual(g.backouts, 0)

    def test_mode_switch_sets_guard_limits(self):
        g = guard([])
        g.on_mode(type('M', (), {'data': 'tight'})())
        self.assertEqual((g.margin, g.front_reach), (0.02, 0.60))
        g.on_mode(type('M', (), {'data': 'bogus'})())
        self.assertEqual(g.mode, 'tight')


class Notices(unittest.TestCase):
    def test_every_notice_has_hungarian_text_and_a_known_level(self):
        for kind in nav_panel.NOTICES:
            level, title, text = nav_panel.notice(kind, s=9, p=22, msg='x')
            self.assertIn(level, nav_panel.NOTICE_COLORS)
            self.assertIn(level, nav_panel.NOTICE_SOUNDS)
            self.assertTrue(title and len(text) > 30, kind)
            self.assertNotIn('%(', text)

    def test_values_fill_in(self):
        self.assertIn('22%', nav_panel.notice('battery_low', p=22)[2])
        self.assertIn('12 másodperce', nav_panel.notice('stuck', s=12)[2])
        self.assertIn('20%', nav_panel.notice('battery_low', p=22)[2])

    def test_bridge_lines(self):
        bn = nav_panel.bridge_notice
        self.assertEqual(bn('12:00 BATTERY LOW: 24% -> finish'), ('battery_low', {'p': 24}))
        self.assertEqual(bn('12:00 BATTERY LOW: 19% -> finish')[0], 'battery_critical')
        self.assertEqual(bn('FOREIGN MOTION: 0.5 m/s')[0], 'foreign')
        self.assertEqual(bn('DRIFT 0.08 m/s')[0], 'drift')
        self.assertEqual(bn('FENCE: 8.1 m')[0], 'fence')
        self.assertIsNone(bn('odom: twist_linear=[0,0,0]'))

    def test_guard_timing(self):
        gn = nav_panel.guard_notice
        self.assertIsNone(gn('STOP: obstacle ahead', 100.0, True, 104.0))
        self.assertEqual(gn('STOP: obstacle ahead', 100.0, True, 109.0), 'stuck')
        self.assertEqual(gn('STOP: too close to turn', 100.0, True, 105.5), 'cant_turn')
        self.assertIsNone(gn('STOP: obstacle ahead', 100.0, False, 200.0))    # no goal: nothing to say
        self.assertEqual(gn('BACK OUT 0.25 m (1/2)', None, True, 0), 'backout')
        self.assertIsNone(gn('BACK OUT stopped: something behind', None, True, 0))
        self.assertIsNone(gn('clear', None, True, 0))

    def test_sounds_are_free_desktop_sounds(self):
        self.assertEqual(str(nav_panel.SOUND_DIR).replace('\\', '/'), '/usr/share/sounds/freedesktop/stereo')


class Commands(unittest.TestCase):
    def test_nav_command_carries_tight_mode(self):
        self.assertEqual(nav_panel.robot_nav_command('lab'), 'bash ~/tron_ws/tron_nav/tools/start_nav.sh place:=lab')
        self.assertTrue(nav_panel.robot_nav_command('lab', 'tight').endswith('mode:=tight'))

    def test_nav_status_knows_mode(self):
        src = (HERE / 'tron_nav/tools/nav_status.py').read_text(encoding='utf-8')
        self.assertIn("'/tron/nav_mode'", src)
        self.assertIn("'/tron/nav_mode_state'", src)


class Version(unittest.TestCase):
    def test_version_everywhere(self):
        self.assertIn('<version>1.6.3</version>', (HERE / 'package.xml').read_text(encoding='utf-8'))
        self.assertIn('tron-control-1.6.3', (HERE / 'install.sh').read_text(encoding='utf-8'))
        self.assertIn("APP_VERSION = '1.6.3'", (HERE / 'tron_control.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
