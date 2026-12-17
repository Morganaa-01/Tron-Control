"""1.5.7: clock check before LiDAR, survey summary, still-countdown before FAST-LIO."""

import threading
import unittest
from unittest.mock import MagicMock, Mock, patch

import robot_probe
import tron_control as c

# Shape of a real probe report (2026-12-12, LiDAR + FAST-LIO running).
REPORT = """== ROS graph at http://10.192.1.3:11311 ==
-- nodes (3)
   /laserMapping
-- what the navigation needs, found by message type
  velocity command (Twist):  NONE
  odometry:                  /Odometry
  pose:                      NONE
  2D scans:                  NONE
  3D clouds:                 /cloud_registered, /livox/lidar
  IMU:                       /livox/imu
  maps:                      NONE
-- message rates over 5 s (topics with a publisher)
  /Odometry                                       10.0 Hz    50 msgs      0.7 kB/msg
  /cloud_registered                               10.0 Hz    50 msgs    300.0 kB/msg
  /livox/imu                                     200.0 Hz  1000 msgs      0.3 kB/msg
  /livox/lidar                                    10.0 Hz    50 msgs    400.0 kB/msg
-- one message of each key topic (header and frame names)
  /Odometry: frame=camera_init child_frame_id=body1
-- TF tree (3 s of /tf and /tf_static)
  camera_init -> body1 (dynamic)
"""


class SurveyTests(unittest.TestCase):
    def tearDown(self):
        c.LANGUAGE = 'hu'

    def test_summary_from_real_report_shape(self):
        items = {k: (ok, d) for k, ok, d in robot_probe.summarize(REPORT)}
        self.assertTrue(items['odometry'][0])
        self.assertIn('/Odometry 10 Hz', items['odometry'][1])
        self.assertTrue(items['tf'][0])
        self.assertIn('camera_init -> body1', items['tf'][1])
        self.assertTrue(items['cloud'][0])
        self.assertIn('/livox/imu 200 Hz', items['imu'][1])
        self.assertEqual(items['velocity'], (False, 'NONE'))

    def test_lidar_only_and_unreachable_master(self):
        lidar_only = REPORT.replace('/Odometry  ', '/Other  ').replace(
            '  camera_init -> body1 (dynamic)\n', '  (no transforms)\n'
        )
        items = {k: (ok, d) for k, ok, d in robot_probe.summarize(lidar_only)}
        self.assertFalse(items['odometry'][0])
        self.assertIn('no messages', items['odometry'][1])
        self.assertEqual(items['tf'], (False, 'NONE'))
        self.assertEqual(
            robot_probe.summarize('master unreachable: refused'),
            [('master', False, 'ROS master unreachable')],
        )

    def test_text_both_languages(self):
        text = c.survey_text(robot_probe.summarize(REPORT))
        self.assertIn('✔ Odometria: /Odometry 10 Hz', text)
        self.assertIn('✘ Sebességparancs (Twist): nem található a ROS-gráfban', text)
        c.LANGUAGE = 'en'
        text = c.survey_text(robot_probe.summarize(REPORT))
        self.assertIn('✔ Odometry: /Odometry 10 Hz', text)
        self.assertIn('never sends motion commands', text)
        self.assertIn('ROS master is unreachable', c.survey_text([('master', False, 'x')]))


class ClockTests(unittest.TestCase):
    def test_offset_and_limit(self):
        offset, unc = c.clock_offset(1000.0, 998.0, 1000.0)
        self.assertEqual((offset, unc), (1.0, 1.0))
        self.assertTrue(c.clock_ok(offset, unc))
        self.assertFalse(c.clock_ok(4.5, 1.0))
        self.assertEqual(c.format_offset(-1.76e9)[0], '-')
        self.assertTrue(c.format_offset(-1.76e9).endswith(' y'))
        self.assertEqual(c.format_offset(2.04), '+2.0 s')

    def make_app(self):
        app = c.App.__new__(c.App)
        app.processes = {}
        app.expected_stops = set()
        app.name = Mock(get=Mock(return_value='Jenna_test'))
        app.task = lambda fn: fn('10.192.1.3')
        app.emit = Mock()
        app.master = Mock()
        app.node = Mock(return_value=False)
        return app

    def test_1970_clock_blocks_lidar_and_offers_sync(self):
        app = self.make_app()
        app.remote = Mock(side_effect=['', '120.5'])  # 'true', then robot date in 1970
        with patch.object(c.subprocess, 'Popen') as launch:
            app.start('lidar')
            launch.assert_not_called()
        kinds = [call.args[0] for call in app.emit.call_args_list]
        self.assertIn('clock_offer', kinds)
        status = [
            call.args
            for call in app.emit.call_args_list
            if call.args[0] == 'status' and call.args[1] == 'lidar'
        ]
        self.assertTrue(status[-1][2].startswith('!'))  # red

    def test_good_clock_starts_lidar(self):
        app = self.make_app()
        app.remote = Mock(side_effect=lambda ip, cmd, timeout=20: str(c.time.time()) if 'date' in cmd else '')
        app.log_dir = MagicMock()
        app.process_logs = {}
        with patch.object(c.subprocess, 'Popen') as launch, patch.object(c.threading, 'Thread'), patch.object(
            c.time, 'sleep'
        ):
            app.open_process_terminal = Mock()
            launch.return_value.poll.return_value = None
            app.node = Mock(side_effect=[False, True])
            app.start('lidar')
            self.assertIn('msg_MID360.launch', launch.call_args.args[0][-1])
        self.assertNotIn('clock_offer', [call.args[0] for call in app.emit.call_args_list])

    def test_sync_then_chains_lidar(self):
        app = self.make_app()
        app.processes = {}
        app.robot_clock = Mock(return_value=(0.2, 0.05, 'now'))
        with patch.object(c.subprocess, 'run'):
            app.sync_clock(then='lidar')
        self.assertIn(('chain', 'lidar'), [call.args for call in app.emit.call_args_list])

    def test_failed_sync_does_not_chain(self):
        app = self.make_app()
        app.robot_clock = Mock(return_value=(1e9, 0.05, '1970'))
        with patch.object(c.subprocess, 'run'):
            with self.assertRaises(RuntimeError):
                app.sync_clock(then='lidar')
        self.assertNotIn('chain', [call.args[0] for call in app.emit.call_args_list])


class CountdownTests(unittest.TestCase):
    def test_countdown_then_go(self):
        app = c.App.__new__(c.App)
        app.emit = Mock()
        app.countdown_cancel = threading.Event()
        app.countdown_cancel.wait = Mock(return_value=False)
        app.hold_still(5)
        texts = [call.args[1] for call in app.emit.call_args_list]
        self.assertEqual(len(texts), 6)
        self.assertIn('5 mp', texts[0])
        self.assertIn('1 mp', texts[4])

    def test_cancel_prevents_start(self):
        app = c.App.__new__(c.App)
        app.emit = Mock()
        app.countdown_cancel = threading.Event()
        app.countdown_cancel.set()
        original = app.countdown_cancel.clear
        app.countdown_cancel.clear = Mock()  # keep the operator's cancel
        with self.assertRaises(RuntimeError):
            app.hold_still(5)
        del original


if __name__ == '__main__':
    unittest.main()
