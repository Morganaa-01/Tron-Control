"""Navigation safety tests; no ROS or Gazebo needed."""

import ast
import hashlib
import math
from pathlib import Path
import random
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campus_nav as nav
import local_tools


class Scan:
    def __init__(self, ranges, half=math.pi):
        self.ranges, self.range_min, self.range_max = ranges, 0.08, 8.0
        self.angle_min, self.angle_increment = -half, 2 * half / max(1, len(ranges) - 1)


def simulate(points, request, seconds=30, person=None, latency=3):
    """Closed loop with delayed commands; returns the pose and the closest approach."""
    x = y = heading = speed = turn = 0.0
    queue, closest = [(0.0, 0.0)] * latency, math.inf
    for step in range(int(seconds / nav.PERIOD)):
        t = step * nav.PERIOD
        world = list(points) + ([person(t)] if person else [])
        c, s = math.cos(heading), math.sin(heading)
        local = [(c * (a - x) + s * (b - y), -s * (a - x) + c * (b - y)) for a, b in world]
        v, w = nav.limit_command(local, *request(t))
        speed = nav.ramp(speed, v, nav.ACCELERATION * nav.PERIOD, nav.DECELERATION * nav.PERIOD)
        turn = nav.ramp(turn, w, nav.TURN_ACCELERATION * nav.PERIOD, 2 * nav.TURN_ACCELERATION * nav.PERIOD)
        queue.append((speed, turn))
        dv, dw = queue.pop(0)
        heading += dw * nav.PERIOD
        x += dv * math.cos(heading) * nav.PERIOD
        y += dv * math.sin(heading) * nav.PERIOD
        for a, b in world:
            closest = min(closest, math.hypot(a - x, b - y))
    return x, y, heading, closest


class Safety(unittest.TestCase):
    def test_stops_before_wall(self):
        wall = [(2.0, i * 0.05) for i in range(-40, 41)]
        x, _, _, closest = simulate(wall, lambda t: (0.2, 0.0))
        self.assertGreater(x, 1.4)
        self.assertGreaterEqual(closest, nav.BODY_RADIUS)

    def test_person_behind_does_not_block(self):
        self.assertEqual(nav.limit_command([(-0.36, 0.0)], 0.2, 0.0), (0.2, 0.0))

    def test_person_beside_does_not_block_turn(self):
        self.assertEqual(nav.limit_command([(0.0, 0.35)], 0.0, 0.2), (0.0, 0.2))

    def test_person_in_front_blocks_forward_not_turn(self):
        self.assertEqual(nav.limit_command([(0.401, 0.0)], 0.2, 0.15), (0.0, 0.15))

    def test_reverse_is_checked(self):
        self.assertEqual(nav.limit_command([(-0.401, 0.0)], -0.1, 0.0)[0], 0.0)

    def test_can_leave_contact_distance(self):
        self.assertLess(nav.limit_command([(0.35, 0.0)], -0.1, 0.0)[0], 0.0)

    def test_object_appearing_ahead(self):
        for distance in (0.5, 0.6, 0.8, 1.2):

            def person(t, seen=[]):
                return (50.0, 0.0) if t < 4 else (0.75 + distance, 0.0)

            closest = simulate([], lambda t: (0.2, 0.0), 20, person)[3]
            self.assertGreaterEqual(closest, nav.BODY_RADIUS, distance)

    def test_random_clutter_with_any_request(self):
        rng = random.Random(1)
        for _ in range(300):
            points = [(rng.uniform(-4, 4), rng.uniform(-4, 4)) for _ in range(30)]
            points = [p for p in points if math.hypot(*p) > 0.6]
            seq = [(rng.uniform(-0.3, 0.4), rng.uniform(-1, 1)) for _ in range(30)]
            closest = simulate(points, lambda t: seq[int(t) % 30], 30)[3]
            self.assertGreaterEqual(closest, nav.BODY_RADIUS)

    def test_bad_numbers(self):
        self.assertEqual(nav.limit_command([], math.nan, 0.1), (0.0, 0.0))
        self.assertEqual(nav.limit_command([], 0.1, math.inf), (0.0, 0.0))

    def test_ramp_never_jumps(self):
        self.assertAlmostEqual(nav.ramp(0.2, 0.0, 0.01, 0.02), 0.18)
        self.assertAlmostEqual(nav.ramp(0.01, -0.1, 0.01, 0.02), 0.0)

    def test_escape(self):
        e, out = nav.Escape(), []
        for i in range(200):
            out.append(e.update(i * 0.05, True, [(0.42, 0.0)], False))
        self.assertIsNone(out[60])
        self.assertIn(-0.08, out)
        self.assertIsNone(nav.Escape().update(0, False, [(0.42, 0.0)], False))


class Scans(unittest.TestCase):
    def one(self, frame, distance):
        half = nav.SENSORS[frame][5]
        ranges = [math.inf] * 721
        ranges[360] = distance
        return nav.scan_points(Scan(ranges, half), frame, 0, 0, 0.7)

    def test_front(self):
        ((x, y),) = self.one(nav.LOW_SCAN_FRAME, 1.0)
        self.assertAlmostEqual(x, 1.38)
        self.assertAlmostEqual(y, 0.0)

    def test_rear_is_behind(self):
        ((x, y),) = self.one(nav.REAR_SCAN_FRAME, 1.0)
        self.assertAlmostEqual(x, -1.38)
        self.assertAlmostEqual(y, 0.0)

    def test_floor_return_is_ignored(self):
        self.assertEqual(nav.scan_points(Scan([2.2] * 9, 0.1), nav.LOW_SCAN_FRAME, 0, 0.2, 0.7), [])

    def test_too_close_is_an_obstacle(self):
        for value in (-math.inf, 0.01):
            scan = Scan([math.inf, value, math.inf], 0.1)
            self.assertEqual(len(nav.scan_points(scan, nav.LOW_SCAN_FRAME, 0, 0, 0.7)), 1)

    def test_unusable(self):
        self.assertIsNone(nav.scan_points(Scan([]), nav.SCAN_FRAME, 0, 0, 0.7))
        self.assertIsNone(nav.scan_points(Scan([math.nan] * 5), nav.SCAN_FRAME, 0, 0, 0.7))

    def test_low_scanners_cover_every_direction(self):
        for degree in range(360):
            a = math.radians(degree)
            px, py = 0.75 * math.cos(a), 0.75 * math.sin(a)
            self.assertTrue(
                any(
                    abs(math.remainder(math.atan2(py, px - s[1]) - s[4], 2 * math.pi)) <= s[5]
                    for f, s in nav.SENSORS.items()
                    if f != nav.SCAN_FRAME
                ),
                degree,
            )


class Files(unittest.TestCase):
    def test_urdf_gets_three_unique_sensors(self):
        root = ET.fromstring(nav.with_laser('<robot name="r"><link name="base"/></robot>'))
        self.assertEqual(len({s.get('name') for s in root.iter('sensor')}), 3)
        self.assertEqual(
            sorted(t.text for t in root.iter('topicName')),
            ['/campus/scan', '/campus/scan_low', '/campus/scan_rear'],
        )

    def test_python38_syntax(self):
        for name in ('campus_nav.py', 'make_campus_map.py', 'local_tools.py', 'tron_control.py'):
            ast.parse((HERE / name).read_text(encoding='utf-8'), feature_version=(3, 8))

    def test_world_hash_gate(self):
        with tempfile.TemporaryDirectory() as d:
            world = Path(d, 'x.world')
            world.write_text('<sdf/>')
            with self.assertRaisesRegex(ValueError, 'nav_vilag'):
                local_tools.campus_heart_simulation_command(d, world, d, navigation=True)

    def test_map_matches_world(self):
        world = HERE.parent / 'CampusHeart_nav_vilag/CampusHeart_centered_green.world'
        if not world.is_file():
            self.skipTest('navigation world not next to the program')
        import make_campus_map

        with tempfile.TemporaryDirectory() as d:
            make_campus_map.main(str(world), d)
            self.assertEqual(Path(d, 'campus_map.pgm').read_bytes(), (HERE / 'campus_map.pgm').read_bytes())
        self.assertIn(
            hashlib.sha256(world.read_bytes()).hexdigest(),
            (HERE / 'local_tools.py').read_text(encoding='utf-8'),
        )


class Following(unittest.TestCase):
    def drive(self, plan, goal, seconds=120, noise=0.3, seed=2):
        """Kinematic robot whose heading sways like the TRON's; returns the final pose and state."""
        rng, f = random.Random(seed), nav.Follower()
        x, y, yaw = plan[0][0], plan[0][1], 0.0
        for _ in range(int(seconds / nav.PERIOD)):
            v, w, state = f.command(x, y, yaw, plan, goal)
            if state == 'arrived':
                break
            yaw += (w + rng.uniform(-noise, noise)) * nav.PERIOD
            x += v * math.cos(yaw) * nav.PERIOD
            y += v * math.sin(yaw) * nav.PERIOD
        return x, y, yaw, state

    def test_reaches_goal_despite_heading_sway(self):
        plan = [(i * 0.05, 0.0) for i in range(161)]
        x, y, yaw, state = self.drive(plan, (8.0, 0.0, 0.0))
        self.assertEqual(state, 'arrived')
        self.assertLess(math.hypot(x - 8, y), 0.2)
        self.assertLess(abs(yaw), 0.25)

    def test_follows_a_detour(self):
        plan = (
            [(i * 0.05, 0.0) for i in range(40)]
            + [(2.0, i * 0.05) for i in range(40)]
            + [(2.0 + i * 0.05, 2.0) for i in range(41)]
        )
        x, y, _, state = self.drive(plan, (4.0, 2.0, math.pi / 2), 200)
        self.assertEqual(state, 'arrived')

    def test_settles_back_after_sliding_during_the_final_turn(self):
        f = nav.Follower()
        f.at_goal = True
        v, w, state = f.command(-0.3, 0, 0, [], (0, 0, 0))
        self.assertEqual(state, 'settling at the goal')
        self.assertGreater(v, 0)
        self.assertEqual(f.command(0.3, 0, 0, [], (0, 0, 0))[0] < 0, True)
        self.assertEqual(f.command(-0.1, 0, 0, [], (0, 0, 0))[2], 'arrived')

    def test_turns_in_place_when_path_is_behind(self):
        v, w, state = nav.Follower().command(0, 0, 0, [(0, 0), (-1, 0), (-2, 0)], (-2, 0, 0))
        self.assertEqual((v, state), (0.0, 'turning towards the path'))
        self.assertNotEqual(w, 0.0)

    def test_no_plan_stops(self):
        self.assertEqual(nav.Follower().command(0, 0, 0, [], (3, 0, 0)), (0.0, 0.0, 'no path'))

    def test_mission_gives_up_without_path(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        self.assertIsNone(m.update(10.0, 0, 0, 'no path'))
        self.assertIn('no free path', m.update(41.0, 0, 0, 'no path'))
        self.assertIsNone(m.goal)

    def test_mission_gives_up_without_progress(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        self.assertIsNone(m.update(60.0, 0, 0, 'driving'))
        self.assertIn('no progress', m.update(121.0, 0, 0, 'driving'))

    def test_mission_detour_is_progress(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        for t in range(0, 300, 10):
            # moving away from the goal while the remaining planned path shrinks
            self.assertIsNone(m.update(float(t), -t / 50, 0, 'driving', 30 - t / 12), t)

    def test_mission_longer_route_after_new_obstacle(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        m.update(0.0, 0, 0, 'driving', 9.0)
        m.update(50.0, 0, 0, 'driving', 25.0)  # wall seen: the detour is longer
        for t in range(60, 400, 10):
            self.assertIsNone(m.update(float(t), 0, 0, 'driving', 25 - (t - 50) / 20), t)

    def test_mission_arrival(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        self.assertEqual(m.update(3.0, 5, 0, 'arrived'), 'arrived at the goal')

    def test_mission_cancel(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        self.assertIn('cancelled', m.cancel())
        self.assertIsNone(m.goal)
        self.assertIsNone(m.update(5.0, 0, 0, 'driving'))

    def test_rejected_goal_ends_the_current_one(self):
        m = nav.Mission()
        m.start(0.0, (5.0, 0.0, 0.0))
        number = m.id
        self.assertTrue(m.reject('the goal is outside the map').startswith('rejected: the goal is outside'))
        self.assertIsNone(m.goal)
        self.assertNotEqual(m.id, number)  # a plan computed for the old goal is not used


class ScanFreshness(unittest.TestCase):
    def test_slow_gazebo_is_not_stale(self):
        # real time factor 0.3: a 10 Hz scan arrives every 0.33 wall seconds and is 0.1 s old in sim time
        self.assertTrue(nav.scan_fresh(100.1, 100.0, 50.5, 49.9))

    def test_missing_scans_are_stale(self):
        self.assertFalse(nav.scan_fresh(100.5, 100.0, 50.1, 50.0))

    def test_frozen_sensor_is_stale_even_if_sim_time_stops(self):
        self.assertFalse(nav.scan_fresh(100.0, 100.0, 53.0, 50.0))

    def test_time_jump_back_is_stale(self):
        self.assertFalse(nav.scan_fresh(99.0, 100.0, 50.0, 50.0))


class WalkerForm(unittest.TestCase):
    def test_default_route(self):
        self.assertEqual(
            local_tools.walker_arguments(local_tools.WALKER_DEFAULT), ['-8.4', '-4.4', '-8.4', '0.5', '0.6']
        )

    def test_decimal_comma(self):
        self.assertEqual(local_tools.walker_arguments(['-6', '-4', '-6', '0,5', '0,4'])[3:], ['0.5', '0.4'])

    def test_bad_values(self):
        for values in (['a', 0, 1, 1, 0.5], [0, 0, 0, 0.2, 0.5], [0, 0, 3, 0, 5], [0, 0, 3, 0, 'nan']):
            with self.assertRaises(ValueError, msg=values):
                local_tools.walker_arguments(values)

    def test_command_is_quoted_and_local(self):
        cmd = local_tools.walker_command('/tmp/a b/walker.py', ['-8.4', '0.5'])
        self.assertIn("'/tmp/a b/walker.py' -8.4 0.5", cmd)
        self.assertIn('ROS_MASTER_URI=http://127.0.0.1:11321', cmd)

    def test_walker_never_deletes_models(self):
        source = (HERE / 'walker.py').read_text(encoding='utf-8')
        self.assertNotIn('delete_model', source)
        ast.parse(source, feature_version=(3, 8))

    def test_installer_copies_walker(self):
        self.assertIn('walker.py', (HERE / 'install.sh').read_text(encoding='utf-8'))


def load_map():
    """campus_map.pgm as map_server publishes it (trinary)."""
    raw = (HERE / 'campus_map.pgm').read_bytes()
    parts, pos = [], 0
    while len(parts) < 4:
        while raw[pos : pos + 1].isspace():
            pos += 1
        if raw[pos : pos + 1] == b'#':
            pos = raw.index(b'\n', pos)
            continue
        end = pos
        while not raw[end : end + 1].isspace():
            end += 1
        parts.append(raw[pos:end])
        pos = end
    width, height = int(parts[1]), int(parts[2])
    pixels = raw[pos + 1 : pos + 1 + width * height]
    data = []
    for j in range(height):
        row = pixels[(height - 1 - j) * width : (height - j) * width]
        for v in row:
            occ = (255 - v) / 255
            data.append(100 if occ > 0.65 else 0 if occ < 0.196 else -1)
    return (0.05, -16.0, -8.5, width, height), data


class GoalCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.info, cls.data = load_map()

    def problem(self, x, y):
        return nav.goal_problem(self.info, self.data, x, y)

    def test_test_points_are_accepted(self):
        for x, y in ((-12.8, -2.2), (-12.77, -2.26), (-4.0, -2.6), (-8.4, -2.7)):
            self.assertIsNone(self.problem(x, y), (x, y))

    def test_wall_and_outside_are_rejected(self):
        self.assertIn('outside', self.problem(-30.0, 0.0))
        self.assertIn('not a valid', self.problem(float('nan'), 0.0))
        occupied = next(
            (self.info[1] + (k % self.info[3] + 0.5) * 0.05, self.info[2] + (k // self.info[3] + 0.5) * 0.05)
            for k, v in enumerate(self.data)
            if v == 100
        )
        self.assertIn('wall', self.problem(*occupied))

    def test_corridor_edges(self):
        # free floor across the corridor at x=-8.4 runs from about y=-4.0 to -1.4
        self.assertIn('wall', self.problem(-8.4, -4.4))
        self.assertIn('wall', self.problem(-8.4, -0.9))


if __name__ == '__main__':
    unittest.main()
