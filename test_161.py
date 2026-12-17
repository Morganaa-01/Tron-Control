"""1.6.1: localizer keeps a good pose, Kezdőpont button, live panel, clean close, no scans.pcd."""

import importlib.util
import math
import re
import sys
import types
import unittest
from pathlib import Path

import nav_panel

HERE = Path(__file__).resolve().parent


class _Obj:
    """Stand-in for a ROS message: attributes appear on first use."""

    def __init__(self, *args, **kwargs):
        pass

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = _Obj()
        setattr(self, name, value)
        return value


def load_without_ros(path, name):
    """Import a ROS node file with rospy & friends stubbed (pure functions only)."""
    saved = {}
    for m in (
        'rospy',
        'rosgraph',
        'tf2_ros',
        'actionlib_msgs',
        'actionlib_msgs.msg',
        'geometry_msgs',
        'geometry_msgs.msg',
        'nav_msgs',
        'nav_msgs.msg',
        'sensor_msgs',
        'sensor_msgs.msg',
        'std_msgs',
        'std_msgs.msg',
        'visualization_msgs',
        'visualization_msgs.msg',
    ):
        saved[m] = sys.modules.get(m)
        mod = types.ModuleType(m)
        mod.__getattr__ = lambda attr: _Obj
        sys.modules[m] = mod
    try:
        spec = importlib.util.spec_from_file_location(name, str(path))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for m, old in saved.items():
            if old is None:
                sys.modules.pop(m, None)
            else:
                sys.modules[m] = old


try:
    import numpy, yaml  # noqa: F401  (the localizer needs them)

    LOC = load_without_ros(HERE / 'tron_nav/scripts/tron_localizer.py', 'tron_localizer_161')
except ImportError:
    LOC = None
STATUS = load_without_ros(HERE / 'tron_nav/tools/nav_status.py', 'nav_status_161')

D = math.radians


@unittest.skipIf(LOC is None, 'numpy/yaml missing')
class KeepPose(unittest.TestCase):
    """The 14:11 case: ④ while localized must not throw the good pose away."""

    args = dict(min_score=0.55, track_score=0.50, margin=0.05)

    def test_ambiguous_while_localized_keeps_current(self):
        places = [(0.997, (3.0, 1.0, 0.0)), (0.955, (0.0, 0.0, 0.0))]
        current = (0.84, (0.1, 0.0, D(2)))
        action, score, pose, text = LOC.decide_global(places, current, True, **self.args)
        self.assertEqual(action, 'keep')
        self.assertEqual(pose, current[1])
        self.assertTrue(text.startswith('KEPT'))

    def test_search_agrees_with_current(self):
        places = [(0.80, (0.2, 0.1, D(5))), (0.60, (4.0, 2.0, 0.0))]
        action, _, pose, _ = LOC.decide_global(places, (0.78, (0.0, 0.0, 0.0)), True, **self.args)
        self.assertEqual(action, 'keep')
        self.assertEqual(pose, (0.0, 0.0, 0.0))

    def test_clearly_better_far_place_is_accepted(self):
        # current pose is poor-but-tracking and another place is much better and unique
        places = [(0.95, (5.0, 1.0, 0.0)), (0.70, (0.0, 0.0, 0.0))]
        action, score, pose, _ = LOC.decide_global(places, (0.55, (0.0, 0.0, 0.0)), True, **self.args)
        self.assertEqual(action, 'accept')
        self.assertEqual(pose, (5.0, 1.0, 0.0))

    def test_failed_search_keeps_when_localized(self):
        places = [(0.40, (5.0, 1.0, 0.0))]
        action, _, pose, text = LOC.decide_global(places, (0.45, (0.0, 0.0, 0.0)), True, **self.args)
        self.assertEqual(action, 'keep')
        self.assertIn('failed', text)
        self.assertEqual(LOC.decide_global([], (0.6, (0, 0, 0)), True, **self.args)[0], 'keep')

    def test_not_localized_behaves_as_before(self):
        amb = [(0.771, (1.0, 0.0, 0.0)), (0.762, (3.0, 0.0, 0.0)), (0.752, (5.0, 1.0, 0.0))]
        action, _, pose, text = LOC.decide_global(amb, None, False, **self.args)
        self.assertEqual(action, 'ambiguous')
        self.assertIsNone(pose)
        self.assertIn('Kezdopont', text)
        self.assertEqual(LOC.decide_global([(0.3, (0, 0, 0))], None, False, **self.args)[0], 'failed')
        self.assertEqual(LOC.decide_global([], None, False, **self.args)[0], 'failed')
        self.assertEqual(
            LOC.decide_global([(0.9, (1, 2, 0)), (0.7, (4, 2, 0))], None, False, **self.args)[0], 'accept'
        )

    def test_angle_diff_wraps(self):
        self.assertAlmostEqual(LOC.angle_diff(D(179), D(-179)), D(2), places=6)


@unittest.skipIf(LOC is None, 'numpy/yaml missing')
class InitWindow(unittest.TestCase):
    def test_rviz_default_covariance_keeps_wide_window(self):
        for cov in (0.0, 0.25, 0.06):
            xy, yaw = LOC.init_window(cov, 0.0685)
            self.assertAlmostEqual(xy, 0.7)
            self.assertAlmostEqual(yaw, D(25))

    def test_start_pose_sigma_gives_narrow_window(self):
        xy, yaw = LOC.init_window(0.15**2, D(7.5) ** 2)
        self.assertAlmostEqual(xy, 0.3)
        self.assertAlmostEqual(yaw, D(15))
        self.assertAlmostEqual(LOC.init_window(0.01**2, D(1) ** 2)[0], 0.1)  # clamped
        self.assertAlmostEqual(LOC.init_window(0.01**2, D(1) ** 2)[1], D(5))
        self.assertAlmostEqual(LOC.init_window(0.15**2, 0.0)[1], D(25))

    def test_max_jump_is_a_parameter(self):
        src = (HERE / 'tron_nav/scripts/tron_localizer.py').read_text(encoding='utf-8')
        self.assertIn("rospy.get_param('~max_jump', 0.20)", src)
        self.assertIn('jump < self.max_jump', src)


class StartPose(unittest.TestCase):
    def test_command_from_lab_place(self):
        lab = {p['id']: p for p in nav_panel.list_places()}['lab']
        cmd = nav_panel.start_pose_command(lab)
        parts = cmd.split()
        self.assertEqual(parts[0], 'init')
        self.assertEqual([float(v) for v in parts[1:4]], [float(v) for v in lab['start']])
        self.assertEqual(parts[4:], ['0.15', '7.5'])

    def test_bad_start_refused(self):
        for place in (
            {},
            {'start': [0, 0]},
            {'start': [float('nan'), 0, 0]},
            {'start': [0, float('inf'), 0]},
        ):
            with self.assertRaises(ValueError):
                nav_panel.start_pose_command(place)

    def test_init_message_covariance(self):
        msg = STATUS.init_message(1.0, 2.0, 90.0, 0.15, 7.5)
        cov = msg.pose.covariance
        self.assertAlmostEqual(cov[0], 0.0225)
        self.assertAlmostEqual(cov[7], 0.0225)
        self.assertAlmostEqual(cov[35], D(7.5) ** 2)
        self.assertAlmostEqual(msg.pose.pose.orientation.z, math.sin(D(45)))
        self.assertEqual(STATUS.init_message(0, 0, 0).pose.covariance, [0.0] * 36)
        for bad in ((float('nan'), 0, 0), (0, 0, 0, -1), (0, 0, 0, 0, -1)):
            with self.assertRaises(ValueError):
                STATUS.init_message(*bad)

    def test_button_has_english(self):
        src = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
        label = re.search(r"'(⌂[^']*Kezdőpont[^']*)'", src).group(1)
        self.assertNotEqual(nav_panel.tr(label, 'en'), label)


class LivePanel(unittest.TestCase):
    def test_summary(self):
        now = [100.0]
        live = STATUS.Live(clock=lambda: now[0])
        d = live.summary()
        self.assertEqual(d['type'], 'live')
        self.assertIsNone(d['odom_age'])
        self.assertIsNone(d['nodes'])
        live.odom_t, live.scan_t = 99.5, 97.0
        live.pose, live.goal, live.goal_status = (0.0, 0.0), (3.0, 4.0), 'ACTIVE'
        live.plan_len, live.plan_t = STATUS.path_length([(0, 0), (3, 0), (3, 4)]), 99.0
        live.cmd, live.cmd_t = (0.2, -0.1), 99.8
        live.nodes = {'loc', 'fastlio'}
        d = live.summary()
        self.assertEqual((d['odom_age'], d['scan_age']), (0.5, 3.0))
        self.assertEqual(d['plan_len'], 7.0)
        self.assertEqual((d['v'], d['w'], d['remaining']), (0.2, -0.1, 5.0))
        self.assertEqual(d['nodes'], ['fastlio', 'loc'])
        now[0] = 110.0  # old plan and old command disappear
        d = live.summary()
        self.assertIsNone(d['plan_len'])
        self.assertEqual((d['v'], d['w']), (0.0, 0.0))

    def test_running_nodes(self):
        names = ['/laserMapping', '/tron_localizer', '/move_base', '/tron_guard', '/rosout']
        self.assertEqual(
            STATUS.running_nodes(names) & {'fastlio', 'loc', 'planner', 'guard'},
            {'fastlio', 'loc', 'planner', 'guard'},
        )
        self.assertNotIn('bridge', STATUS.running_nodes(names))
        self.assertTrue({'fastlio', 'scan'} <= STATUS.running_nodes(['/tron_sim']))

    def test_lines_cover_every_stage(self):
        live = {
            'nodes': ['fastlio', 'scan', 'loc', 'planner', 'guard'],
            'odom_age': 0.1,
            'scan_age': 0.2,
            'goal_status': 'ACTIVE',
            'plan_len': 3.2,
            'v': 0.2,
            'w': 0.0,
            'remaining': 2.5,
            'guard': 'clear',
        }
        lines = nav_panel.live_lines(live, {'localized': True, 'score': 0.78, 'pose': [0.1, 0.2, 0.0]}, '')
        self.assertEqual(set(lines), {k for k, _, _ in nav_panel.LIVE_STAGES})
        self.assertIn('0.78', lines['loc'][0])
        self.assertIn('3.2', lines['plan'][0])
        self.assertIn('2.5', lines['drive'][0])
        self.assertEqual(lines['bridge'][0], 'tiltva')

    def test_lines_show_problems(self):
        live = {'nodes': ['scan', 'loc', 'planner'], 'scan_age': 5.0, 'goal_status': 'ABORTED'}
        lines = nav_panel.live_lines(live, {'localized': False, 'score': 0.3}, '')
        self.assertEqual(lines['odom'][0], 'nem fut')
        self.assertIn('nincs friss', lines['scan'][0])
        self.assertIn('ABORTED', lines['plan'][0])
        self.assertEqual(lines['guard'][0], 'nem fut')
        self.assertIn('nincs lokalizálva', lines['loc'][0])

    def test_guard_announces_itself(self):
        src = (HERE / 'tron_nav/scripts/tron_guard.py').read_text(encoding='utf-8')
        self.assertIn("publish(String('clear'))", src)


class CleanClose(unittest.TestCase):
    def test_close_action(self):
        spec = importlib.util.spec_from_file_location('control161', str(HERE / 'tron_control.py'))
        control = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(control)
        self.assertEqual(control.close_action(False, False, False), 'quit')
        self.assertEqual(control.close_action(True, False, False), 'ask')
        self.assertEqual(control.close_action(False, False, True), 'ask')
        self.assertEqual(control.close_action(True, True, False), 'refuse')


class Config(unittest.TestCase):
    def test_navigation_does_not_save_scans(self):
        text = (HERE / 'tron_nav/launch/tron_localize.launch').read_text(encoding='utf-8')
        self.assertRegex(text, r'name="/pcd_save/pcd_save_en" type="bool" value="false"')

    def test_costmap_tolerance(self):
        for name in ('global_costmap.yaml', 'local_costmap.yaml'):
            text = (HERE / 'tron_nav/params' / name).read_text(encoding='utf-8')
            self.assertRegex(text, r'transform_tolerance:\s*0\.8\b')

    def test_install_can_skip_launch(self):
        self.assertIn('TRON_NO_LAUNCH', (HERE / 'install.sh').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
