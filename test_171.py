"""1.7.1: Gazebo world made from the real Campus Heart V3 map. 1.7.0: Campus Heart: people who step close and walk off are forgotten at once, guard never dies. 1.6.9: per-place fence (Campus Heart V3: one goal across the atrium). 1.6.8: goal approach fix, no false error on a second stop-all. 1.6.7: real Campus Heart map (place campus_v3). 1.6.6: animated walking person + green virtual walls in Gazebo.

Carried over from the 1.6.5 clean-up, these tests guard what can be checked automatically:
  * the version number is the same everywhere,
  * every module, class and function of the product code has a docstring,
  * the safety limits that the comments describe are still the real values.
"""

import ast
import math
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent

# Product code (tests excluded): every def / class here must explain itself.
DOCUMENTED = [
    'tron_control.py',
    'nav_panel.py',
    'campus_nav.py',
    'local_tools.py',
    'map_from_pcd.py',
    'make_campus_map.py',
    'sim/campus_v3/make_v3_world.py',
    'clock_sync.py',
    'robot_probe.py',
    'walker.py',
    'bridge/tron_cmd_bridge.py',
    'bridge/livox_live_view.py',
] + sorted(str(p.relative_to(HERE)) for p in (HERE / 'tron_nav').rglob('*.py'))


class Version(unittest.TestCase):
    def test_version_everywhere(self):
        self.assertIn('<version>1.7.1</version>', (HERE / 'package.xml').read_text(encoding='utf-8'))
        install = (HERE / 'install.sh').read_text(encoding='utf-8')
        self.assertIn('tron-control-1.7.1', install)
        self.assertIn('StartupWMClass=TronControl171', install)
        app = (HERE / 'tron_control.py').read_text(encoding='utf-8')
        self.assertIn("APP_VERSION = '1.7.1'", app)
        self.assertIn("className='TronControl171'", app)


class Documented(unittest.TestCase):
    def test_every_module_class_and_function_has_a_docstring(self):
        missing = []
        for name in DOCUMENTED:
            tree = ast.parse((HERE / name).read_text(encoding='utf-8'))
            if not ast.get_docstring(tree):
                missing.append(name)
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                    if not ast.get_docstring(node):
                        missing.append('%s: %s (line %d)' % (name, node.name, node.lineno))
        self.assertEqual(missing, [])


class SafetyLimitsUnchanged(unittest.TestCase):
    """The comments explain these numbers; a clean-up must never change them."""

    def test_bridge_defaults_and_ceilings(self):
        src = (HERE / 'bridge/tron_cmd_bridge.py').read_text(encoding='utf-8')
        for text in (
            "default=0.2, help='m/s, hard ceiling 0.5'",
            "default=0.5, help='rad/s, hard ceiling 1.0'",
            "default=0.3, help='watchdog seconds'",
            'args.max_x = min(abs(args.max_x), 0.5)',
            'args.max_z = min(abs(args.max_z), 1.0)',
            'args.timeout = min(max(args.timeout, 0.1), 1.0)',
            'args.fence_max = min(max(args.fence_max, args.fence), 40.0)',  # 1.6.9 (Morgana)
            'args.fence_margin = min(max(args.fence_margin, 0.5), 8.0)',
            'STATUS_MAX_AGE = 1.0',
            'FOREIGN_SPEED = 0.40',
        ):
            self.assertIn(text, src)

    def test_navigation_start_script(self):
        src = (HERE / 'tron_nav/tools/start_bridge.sh').read_text(encoding='utf-8')
        self.assertIn('--max-x ${MAX_X:-0.3}', src)
        self.assertIn(
            '--fence ${FENCE:-3} --fence-per-goal --fence-max ${FENCE_MAX:-8} --fence-margin ${FENCE_MARGIN:-1.5} --require-localized',
            src,
        )


class WalkingPerson(unittest.TestCase):
    """walker.py: the animated person faces where it walks and turns round at the ends."""

    def test_heading_follows_the_walk(self):
        import math
        import sys
        import types

        # walker.py imports ROS at the top; stub what it needs so the pure helpers can be tested
        for name in ('rospy', 'gazebo_msgs', 'gazebo_msgs.msg', 'gazebo_msgs.srv', 'geometry_msgs',
                     'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg', 'std_msgs', 'std_msgs.msg'):
            module = sys.modules.setdefault(name, types.ModuleType(name))
            for attr in ('ModelState', 'GetModelState', 'SetModelState', 'SpawnModel', 'Point', 'Pose',
                         'Quaternion', 'OccupancyGrid', 'Float64MultiArray'):
                setattr(module, attr, getattr(module, attr, object))
        sys.path.insert(0, str(HERE))
        import walker

        x, y, heading = walker.position_on_walk(1.0, 0, 0, 0, 4, 1.0)
        self.assertAlmostEqual((x, y), (0, 1.0))
        self.assertAlmostEqual(heading, math.pi / 2)
        x, y, heading = walker.position_on_walk(5.0, 0, 0, 0, 4, 1.0)
        self.assertAlmostEqual((x, y), (0, 3.0))
        self.assertAlmostEqual(heading, -math.pi / 2)

    def test_install_builds_the_actor_plugin(self):
        install = (HERE / 'install.sh').read_text(encoding='utf-8')
        self.assertIn('sim/walker_actor_plugin.cc', install)
        self.assertIn('libtron_walker_actor.so', install)
        self.assertIn("'/walking_person/pose'", (HERE / 'walker.py').read_text(encoding='utf-8'))
        self.assertIn('"/walking_person/pose"', (HERE / 'sim/walker_actor_plugin.cc').read_text(encoding='utf-8'))


class GreenVirtualWalls(unittest.TestCase):
    """Gazebo shows the virtual walls green; the original world file and its geometry stay unchanged."""

    WORLD = (
        '<?xml version="1.0"?><sdf version="1.6"><world name="w">'
        '<model name="CampusHeart_scan"><link name="l"><visual name="v"><geometry><box><size>1 1 1</size>'
        '</box></geometry><material><ambient>0.15 0.65 0.25 1</ambient></material></visual></link></model>'
        '<model name="virtual_wall_1"><static>true</static><link name="body"><visual name="visual"><geometry>'
        '<box><size>15.75 0.15 2.9</size></box></geometry><material><ambient>0.8 0.035 0.02 1</ambient>'
        '<diffuse>0.95 0.08 0.04 1</diffuse></material></visual><collision name="collision"><geometry><box>'
        '<size>15.75 0.15 2.9</size></box></geometry></collision></link></model>'
        '</world></sdf>'
    )

    def test_walls_turn_green_and_nothing_else_changes(self):
        import sys
        import tempfile
        import xml.etree.ElementTree as ET

        sys.path.insert(0, str(HERE))
        import local_tools

        with tempfile.TemporaryDirectory() as d:
            world = Path(d, 'campus.world')
            world.write_text(self.WORLD, encoding='utf-8')
            shown = local_tools.green_virtual_walls(world, Path(d))
            self.assertNotEqual(shown, world)
            self.assertEqual(world.read_text(encoding='utf-8'), self.WORLD)  # original untouched
            root = ET.parse(str(shown)).getroot()
            wall = root.find(".//model[@name='virtual_wall_1']//material")
            self.assertEqual(wall.findtext('diffuse'), local_tools.VIRTUAL_WALL_COLOUR['diffuse'])
            self.assertIsNone(wall.find('script'))
            scan = root.find(".//model[@name='CampusHeart_scan']//material")
            self.assertEqual(scan.findtext('ambient'), '0.15 0.65 0.25 1')
            size = root.find(".//model[@name='virtual_wall_1']//collision//size")
            self.assertEqual(size.text, '15.75 0.15 2.9')

    def test_world_without_virtual_walls_is_used_as_it_is(self):
        import sys
        import tempfile

        sys.path.insert(0, str(HERE))
        import local_tools

        with tempfile.TemporaryDirectory() as d:
            world = Path(d, 'plain.world')
            world.write_text('<sdf version="1.6"><world name="w"/></sdf>', encoding='utf-8')
            self.assertEqual(local_tools.green_virtual_walls(world, Path(d)), world)


class StopAllWhenAlreadyStopped(unittest.TestCase):
    """1.6.8: "stop all" after everything stopped must not report a false error, but must fail closed."""

    def setUp(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location('control168', HERE / 'tron_control.py')
        self.control = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.control)

    def fake(self, master_up, remote_out=None, remote_fails=False):
        class Fake:
            def master(self, ip):
                if not master_up:
                    raise RuntimeError('down')

            def remote(self, ip, cmd, timeout=None):
                if remote_fails:
                    raise RuntimeError('ssh failed')
                return remote_out

        return Fake()

    def check(self, *args, **kwargs):
        return self.control.App.robot_ros_stopped(self.fake(*args, **kwargs), '10.192.1.3')

    def test_master_down_and_no_process_means_stopped(self):
        self.assertTrue(self.check(False, 'NONE\n'))

    def test_master_up_is_not_stopped(self):
        self.assertFalse(self.check(True, 'NONE\n'))

    def test_a_process_still_running_is_not_stopped(self):
        self.assertFalse(self.check(False, '1234\n'))

    def test_ssh_failure_fails_closed(self):
        self.assertFalse(self.check(False, remote_fails=True))


class PersonWalksOff(unittest.TestCase):
    """1.7.0: remembered points that the LiDAR can see again as gone are dropped at once."""

    def setUp(self):
        import numpy as np
        from test_161 import load_without_ros

        self.np = np
        self.mem_mod = load_without_ros(HERE / 'tron_nav/scripts/tron_scan_memory.py', 'tron_scan_memory_170')

    def scan(self, value, n=360):
        """Live scan with every beam = value (inf = nothing seen)."""
        return ([value] * n, -math.pi, 2 * math.pi / n)

    def test_person_in_visible_band_is_forgotten_when_beam_is_free(self):
        np, M = self.np, self.mem_mod
        pose = (0.0, 0.0, 0.0)
        mem = M.update_memory(np.zeros((0, 3)), np.array([[0.48, 0.0]]), pose, 0.0, 0.5)
        self.assertEqual(len(M.blind_points(mem, pose, 0.5)), 1)
        # The person walked off: the beam straight ahead now sees nothing.
        mem = M.update_memory(mem, np.zeros((0, 2)), pose, 1.0, 0.5, scan=self.scan(float('inf')))
        self.assertEqual(len(mem), 0)

    def test_point_still_seen_is_kept(self):
        np, M = self.np, self.mem_mod
        pose = (0.0, 0.0, 0.0)
        mem = M.update_memory(np.zeros((0, 3)), np.array([[0.48, 0.0]]), pose, 0.0, 0.5)
        mem = M.update_memory(mem, np.array([[0.48, 0.0]]), pose, 1.0, 0.5, scan=self.scan(0.48))
        self.assertEqual(len(M.blind_points(mem, pose, 0.5)), 2)

    def test_point_too_close_to_check_is_kept(self):
        np, M = self.np, self.mem_mod
        mem = M.update_memory(np.zeros((0, 3)), np.array([[0.8, 0.0]]), (0.0, 0.0, 0.0), 0.0, 0.5)
        pose = (0.45, 0.0, 0.0)  # drove up: the leg is 0.35 m ahead, the LiDAR cannot see it
        mem = M.update_memory(mem, np.zeros((0, 2)), pose, 1.0, 0.5, scan=self.scan(float('inf')))
        self.assertEqual(len(M.blind_points(mem, pose, 0.5)), 1)

    def test_guard_uses_the_same_rule_and_cannot_die(self):
        src = (HERE / 'tron_nav/scripts/tron_guard.py').read_text(encoding='utf-8')
        self.assertIn('from tron_scan_memory import seen_free', src)
        self.assertIn('rospy.Timer(rospy.Duration(0.05), self.safe_tick)', src)
        self.assertIn('plan = self.plan', src)
        self.assertIn('self.pub.publish(Twist())', src)


if __name__ == '__main__':
    unittest.main()


class CampusHeartV3World(unittest.TestCase):
    """1.7.1: the Gazebo world made from the real Campus Heart V3 map, and its campus_nav map."""

    WORLD_DIR = HERE / 'sim/campus_v3/world'

    def rasterize(self, world, shape, res=0.05, origin=(-8.2195, -10.3909)):
        """Grid cells covered by the box collisions of the world (floor excluded)."""
        import numpy as np
        import xml.etree.ElementTree as ET

        h, w = shape
        grid = np.zeros(shape, bool)
        for model in ET.parse(str(world)).getroot().iter('model'):
            if model.get('name') == 'tron_test_floor':
                continue
            for col in model.iter('collision'):
                x, y = (float(v) for v in col.find('pose').text.split()[:2])
                sx, sy, _ = (float(v) for v in col.find('geometry/box/size').text.split())
                c0 = int(round((x - sx / 2 - origin[0]) / res))
                c1 = int(round((x + sx / 2 - origin[0]) / res))
                r1 = h - int(round((y - sy / 2 - origin[1]) / res))
                r0 = h - int(round((y + sy / 2 - origin[1]) / res))
                grid[r0:r1, c0:c1] = True
        return grid

    def test_shipped_world_and_map_agree(self):
        import sys

        sys.path.insert(0, str(HERE / 'tron_nav/tools'))
        from make_nav_map import read_pgm

        grid = read_pgm(self.WORLD_DIR / 'campus_v3_map.pgm')
        boxes = self.rasterize(self.WORLD_DIR / 'CampusHeart_V3.world', grid.shape)
        self.assertTrue(((grid == 0) == boxes).all(), 'map and world boxes differ')
        # The robot starts on free floor, with room around it.
        r, c = grid.shape[0] - 1 - int(10.3909 / 0.05), int(8.2195 / 0.05)
        self.assertTrue((grid[r - 8 : r + 9, c - 8 : c + 9] == 254).all())

    def test_world_has_virtual_walls_meshes_and_floor(self):
        import xml.etree.ElementTree as ET

        root = ET.parse(str(self.WORLD_DIR / 'CampusHeart_V3.world')).getroot()
        names = [m.get('name') for m in root.iter('model')]
        self.assertEqual(names, ['tron_test_floor', 'campusheart_v3_scan', 'virtual_wall_v3'])
        for uri in root.iter('uri'):
            if uri.text.startswith('model://campusheart_v3/'):
                self.assertTrue((self.WORLD_DIR / 'models' / uri.text[len('model://') :]).is_file(), uri.text)
        self.assertGreater(len(list(root.iter('collision'))), 1000)

    def test_generator_runs_without_point_cloud(self):
        import importlib.util
        import tempfile

        spec = importlib.util.spec_from_file_location('make_v3_world', HERE / 'sim/campus_v3/make_v3_world.py')
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        with tempfile.TemporaryDirectory() as d:
            summary = mod.build(d)
            self.assertFalse(summary['cloud'])
            self.assertGreater(summary['virtual_wall_boxes'], 10)
            from make_nav_map import read_pgm

            grid = read_pgm(Path(d, 'campus_v3_map.pgm'))
            self.assertTrue(((grid == 0) == self.rasterize(Path(d, 'CampusHeart_V3.world'), grid.shape)).all())

    def test_rectangles_cover_exactly(self):
        import importlib.util
        import numpy as np

        spec = importlib.util.spec_from_file_location('make_v3_world_r', HERE / 'sim/campus_v3/make_v3_world.py')
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        mask = np.random.default_rng(3).random((40, 50)) > 0.6
        cover = np.zeros(mask.shape, int)
        for r, c, nr, nc in mod.rectangles(mask):
            cover[r : r + nr, c : c + nc] += 1
        self.assertTrue((cover == mask).all())

    def test_simulation_command_uses_v3_start_and_map(self):
        import tempfile
        import local_tools

        with tempfile.TemporaryDirectory() as d:
            ws = Path(d, 'ws')
            (ws / 'install/share/pointfoot_gazebo/launch').mkdir(parents=True)
            (ws / 'install/share/robot_hw/launch').mkdir(parents=True)
            (ws / 'install/setup.bash').write_text('')
            (ws / 'install/share/pointfoot_gazebo/launch/empty_world.launch').write_text(
                '<launch><param name="robot_description" command="xacro robot.xacro"/>'
                '<include file="$(find gazebo_ros)/launch/empty_world.launch"><arg name="world_name" value="x"/></include>'
                '<node name="spawn_urdf" pkg="gazebo_ros" type="spawn_model" args="-urdf -model point_foot_robot -x 5"/>'
                '</launch>'
            )
            (ws / 'install/share/robot_hw/launch/pointfoot_hw_sim.launch').write_text(
                '<launch><include file="$(find pointfoot_gazebo)/launch/empty_world.launch"/></launch>'
            )
            out = Path(d, 'launch')
            out.mkdir()
            world = self.WORLD_DIR / 'CampusHeart_V3.world'
            cmd = local_tools.campus_heart_simulation_command(ws, world, out, navigation=True)
            gazebo = (out / 'campus_gazebo.launch').read_text()
            for flag in ('-x 0.0', '-y 0.0', '-Y 0.0'):
                self.assertIn(flag, gazebo)
            self.assertIn('CampusHeart_V3', gazebo)
            preset = (out / 'campus_wheelfoot.launch').read_text()
            self.assertIn(str(self.WORLD_DIR / 'campus_v3_map.yaml'), preset)
            self.assertIn(str(self.WORLD_DIR / 'models'), cmd)
            # A saved start position still wins over the V3 default.
            local_tools.campus_heart_simulation_command(ws, world, out, start=(3.5, -1.0))
            self.assertIn('-x 3.5', (out / 'campus_gazebo.launch').read_text())
