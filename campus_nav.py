#!/usr/bin/env python3
"""Gazebo-only pose and velocity interface for the Campus Heart experiment.

Simulation only (it refuses to run unless ROS_MASTER_URI is the local Gazebo master on 11321).
The real robot uses tron_nav + bridge/tron_cmd_bridge.py instead.

What it does, every 50 ms (run()):
  1. reads the robot pose from Gazebo (/gazebo/model_states) and publishes TF + /campus/odom,
  2. turns the three simulated laser scans into obstacle points (scan_points),
  3. follows the move_base global plan towards the goal (Follower), or backs out of a tight
     spot (Escape), or obeys a manual /campus/nav_cmd_vel request when there is no goal,
  4. scales the command down until stopping is still possible before every obstacle (limit_command),
  5. ramps the speed smoothly (a balancing robot must never get a step change) and converts it
     into the robot's own command scale (Motion), publishes /cmd_vel and logs a CSV line.
Mission keeps the goal state and ends it with a clear message (arrived / no path / no progress).

Run with `--urdf CMD...` it prints the robot description with the simulated lasers added (with_laser).
"""

import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

# Frame names published by this node and the Gazebo model name of the robot.
SCAN_FRAME = 'campus_laser'
LOW_SCAN_FRAME = 'campus_low_laser'
REAR_SCAN_FRAME = 'campus_rear_laser'
BASE_FRAME = 'campus_base'
MAP_FRAME = 'campus_map'
MODEL = 'point_foot_robot'

# Sensor mounts on the root link: frame -> (topic, x, y, z, yaw, half field of view, self filter).
# The low scanners sit in front of and behind the body so that they do not see the legs.
SENSORS = {
    SCAN_FRAME: ('/campus/scan', 0.0, 0.0, 0.18, 0.0, math.pi, 0.25),
    LOW_SCAN_FRAME: ('/campus/scan_low', 0.38, 0.0, -0.50, 0.0, 2.2, 0.0),
    REAR_SCAN_FRAME: ('/campus/scan_rear', -0.38, 0.0, -0.50, math.pi, 2.2, 0.0),
}

# Initial simulation values. BODY_RADIUS and the decelerations must be measured.
BODY_RADIUS = 0.32  # circle assumed to contain the robot
MARGIN = 0.08
STOP_RADIUS = BODY_RADIUS + MARGIN
MAX_FORWARD, MAX_REVERSE, MAX_TURN = 0.20, 0.10, 0.20
REACTION = 0.90  # measured in Gazebo: sensing, ramp and the balancing response
DECELERATION = 0.40  # ramp used for every stop, m/s^2
ACCELERATION = 0.25
TURN_ACCELERATION = 0.90
PERIOD = 0.05
RAYS = 240  # per full circle; ray casting slows Gazebo, and the balance loop runs on wall time
SCAN_AGE = 0.45  # simulated seconds: more than four missed 10 Hz scans
SCAN_WALL_LIMIT = 2.0  # wall seconds: a scan this old is stale however slowly Gazebo runs
MIN_OBSTACLE_Z, MAX_OBSTACLE_Z = 0.08, 1.30


def with_laser(description):
    """Return the robot URDF with the three simulated laser sensors (SENSORS) attached to its root link."""
    robot = ET.fromstring(description)
    child_links = {node.attrib['link'] for node in robot.findall('./joint/child')}
    roots = [link.attrib['name'] for link in robot.findall('link') if link.attrib['name'] not in child_links]
    if len(roots) != 1:
        raise ValueError('Expected one robot root link for the Campus Heart laser')
    gazebo = ET.SubElement(robot, 'gazebo', reference=roots[0])
    for frame, (topic, x, y, z, yaw, half, _) in SENSORS.items():
        gazebo.append(ET.fromstring(f"""
    <sensor name="{frame}" type="ray">
      <pose>{x} {y} {z} 0 0 {yaw:.8f}</pose>
      <always_on>true</always_on><update_rate>10</update_rate>
      <ray>
        <scan><horizontal><samples>{int(half * RAYS / math.pi)}</samples><resolution>1</resolution>
          <min_angle>{-half:.8f}</min_angle><max_angle>{half:.8f}</max_angle>
        </horizontal></scan>
        <range><min>0.08</min><max>8.0</max><resolution>0.01</resolution></range>
      </ray>
      <plugin name="{frame}_ros" filename="libgazebo_ros_laser.so">
        <topicName>{topic}</topicName><frameName>{frame}</frameName>
      </plugin>
    </sensor>
    """))
    return ET.tostring(robot, encoding='unicode')


def scan_points(scan, frame, roll, pitch, height):
    """Obstacle points in the yaw-aligned base frame; None when the scan is unusable."""
    _, sx, sy, sz, mount_yaw, _, self_filter = SENSORS[frame]
    if all(math.isnan(d) for d in scan.ranges):
        return None
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    points = []
    for index, distance in enumerate(scan.ranges):
        if math.isnan(distance) or distance >= scan.range_max - 0.02:
            continue
        # Below range_min (including -inf) something touches the sensor: keep it as an obstacle.
        distance = max(distance, scan.range_min)
        angle = scan.angle_min + index * scan.angle_increment + mount_yaw
        x, y, z = sx + distance * math.cos(angle), sy + distance * math.sin(angle), sz
        if math.hypot(x, y) < self_filter:
            continue
        y, z = cr * y - sr * z, sr * y + cr * z
        x, z = cp * x + sp * z, -sp * x + cp * z
        if MIN_OBSTACLE_Z <= z + height <= MAX_OBSTACLE_Z:
            points.append((x, y))
    return points


def motion_allowed(points, linear, angular):
    """Would executing this command, and then braking, keep clear of every point?

    A point already inside STOP_RADIUS does not freeze the robot: rotation is still
    possible, and so is any translation that moves away from that point.
    """
    distance = abs(linear) * REACTION + linear * linear / (2 * DECELERATION)
    if not distance:
        return True
    direction = 1 if linear > 0 else -1
    steps = math.ceil(distance / 0.02)
    path, x, y, heading = [], 0.0, 0.0, 0.0
    for _ in range(steps):
        step = distance / steps
        heading += angular / abs(linear) * step
        x += direction * step * math.cos(heading)
        y += direction * step * math.sin(heading)
        path.append((x, y))
    for px, py in points:
        now = math.hypot(px, py)
        if now > STOP_RADIUS + distance:
            continue
        limit = min(STOP_RADIUS, now)
        if any(math.hypot(px - x, py - y) < limit - 1e-6 for x, y in path):
            return False
    return True


def limit_command(points, linear, angular):
    """Scale the requested motion down until it is safe; turning in place stays possible."""
    if not (math.isfinite(linear) and math.isfinite(angular)):
        return 0.0, 0.0
    linear = max(-MAX_REVERSE, min(MAX_FORWARD, linear))
    angular = max(-MAX_TURN, min(MAX_TURN, angular))
    for scale in (1.0, 0.8, 0.6, 0.4, 0.2):
        if motion_allowed(points, linear * scale, angular * scale):
            return linear * scale, angular * scale
    return 0.0, angular


def scan_fresh(sim_now, sim_stamp, wall_now, wall_received):
    """A scan is fresh when it is recent in simulated time, which the robot moves in.

    Measured in wall time, a slow Gazebo (real time factor 0.3) delivers every scan late
    and the robot would stop again and again. A time jump backwards (a reset) is stale.
    """
    age = sim_now - sim_stamp
    return -0.05 <= age < SCAN_AGE and wall_now - wall_received < SCAN_WALL_LIMIT


def ramp(current, target, step_up, step_down):
    """Limit the change; a sign change passes through zero."""
    if current * target < 0:
        target = 0.0
    step = step_up if abs(target) > abs(current) else step_down
    return max(current - step, min(current + step, target))


class Motion:
    """Make the robot do what is requested.

    Measured in Gazebo on WF_TRON1B: v = 1.35 * command - 0.04 m/s, so a zero command rolls
    backwards. Yaw is non-linear, noisy and asymmetric: in place nothing below about 0.4, right
    turns are weaker and can drift backwards. The balance controller holds neither
    position nor heading, so both are closed here around the measured pose.
    """

    GAIN, BIAS = 1.35, -0.04
    LEFT, RIGHT = (0.30, 0.60), (-0.25, 0.40)  # (dead zone, gain) of the feed-forward

    def __init__(self):
        """history: recent poses for the speed estimate; hold: where to stand still; iv/iw: integrators."""
        self.history, self.hold = [], None
        self.iv = self.iw = 0.0

    def measure(self, stamp, x, y, yaw):
        """Velocity over the last half second; short samples only show balancing sway."""
        if self.history and stamp < self.history[-1][0]:
            self.history = []
        if not self.history or stamp > self.history[-1][0]:
            self.history.append((stamp, x, y, yaw))
        while len(self.history) > 2 and stamp - self.history[0][0] > 0.5:
            self.history.pop(0)
        old = self.history[0]
        dt = stamp - old[0]
        if dt < 0.1:
            return 0.0, 0.0
        turned = math.remainder(yaw - old[3], 2 * math.pi)
        heading = old[3] + turned / 2
        return (((x - old[1]) * math.cos(heading) + (y - old[2]) * math.sin(heading)) / dt, turned / dt)

    def station(self, x, y, yaw, idle):
        """Small correcting velocity towards the spot where the robot was told to stop."""
        if not idle:
            self.hold = None
            return 0.0, 0.0
        if self.hold is None:
            self.hold = (x, y, yaw)
        hx, hy, hyaw = self.hold
        along = (hx - x) * math.cos(yaw) + (hy - y) * math.sin(yaw)
        turn = math.remainder(hyaw - yaw, 2 * math.pi)
        return (
            max(-0.06, min(0.06, 0.5 * along)),
            0.0 if abs(turn) < 0.06 else max(-0.2, min(0.2, 0.8 * turn)),
        )

    def command(self, v, w, real_v, real_w):
        """Wanted (v, w) and measured (real_v, real_w) -> the command to publish.

        Inverse of the measured speed model plus a slow integral correction; turning adds a
        feed-forward that jumps over the dead zone (left and right differ).
        """
        self.iv = max(-0.15, min(0.15, self.iv + 0.25 * (v - real_v) * PERIOD))
        self.iw = max(-0.5, min(0.5, self.iw + 1.2 * (w - real_w) * PERIOD))
        forward = (v - self.BIAS) / self.GAIN + self.iv
        turn = self.iw
        if abs(w) > 0.03:
            dead, gain = self.LEFT if w > 0 else self.RIGHT
            turn += dead + w / gain
        return max(-0.5, min(0.5, forward)), max(-1.0, min(1.0, turn))


class Follower:
    """Follow the global plan: steer towards a point ahead on it, turn in place when far off.

    Replaces DWA, which could not cope with the robot's noisy heading (+-0.3 rad/s sway)
    and drove it into the wall inflation, where it found no command at all.
    """

    LOOKAHEAD = 0.8
    GOAL_TOLERANCE, YAW_TOLERANCE = 0.20, 0.25
    TURN_IN_PLACE = 0.7  # heading error, rad
    HEADING_GAIN = 1.2

    def __init__(self):
        """at_goal is latched so balancing drift near the goal does not restart the approach."""
        self.at_goal = False

    def command(self, x, y, yaw, plan, goal):
        """(linear, angular, state) for the pose, the latest plan and the goal (x, y, yaw)."""
        gx, gy, gyaw = goal
        distance = math.hypot(gx - x, gy - y)
        # Latched: once there, small balancing drift does not restart the approach.
        if distance < self.GOAL_TOLERANCE or self.at_goal and distance < 2 * self.GOAL_TOLERANCE:
            self.at_goal = True
            error = math.remainder(gyaw - yaw, 2 * math.pi)
            turn = max(-MAX_TURN, min(MAX_TURN, self.HEADING_GAIN * error))
            if abs(error) >= self.YAW_TOLERANCE:
                return 0.0, turn, 'turning at the goal'
            # Turning in place lets the robot slide: creep back along the final heading.
            along = (gx - x) * math.cos(yaw) + (gy - y) * math.sin(yaw)
            if distance < self.GOAL_TOLERANCE or abs(along) < 0.05:
                return 0.0, 0.0, 'arrived'
            creep = max(0.04, min(0.06, 0.5 * abs(along)))
            return math.copysign(creep, along), turn, 'settling at the goal'
        self.at_goal = False
        if not plan:
            return 0.0, 0.0, 'no path'
        nearest = min(range(len(plan)), key=lambda i: math.hypot(plan[i][0] - x, plan[i][1] - y))
        tx, ty = plan[-1]
        for px, py in plan[nearest:]:
            if math.hypot(px - x, py - y) >= self.LOOKAHEAD:
                tx, ty = px, py
                break
        alpha = math.remainder(math.atan2(ty - y, tx - x) - yaw, 2 * math.pi)
        turn = max(-MAX_TURN, min(MAX_TURN, self.HEADING_GAIN * alpha))
        if abs(alpha) > self.TURN_IN_PLACE:
            return 0.0, turn, 'turning towards the path'
        speed = (
            MAX_FORWARD * max(0.3, 1 - abs(alpha) / self.TURN_IN_PLACE) * min(1.0, max(0.3, distance / 0.8))
        )
        return speed, turn, 'driving'


GOAL_CLEARANCE = 0.45  # move_base robot_radius: closer to a wall the planner finds no path


def goal_problem(info, data, x, y, clearance=GOAL_CLEARANCE):
    """Why a goal cannot be reached on the static map, or None.

    info = (resolution, origin x, origin y, width, height); data = row-major occupancy (-1, 0..100).
    Only the fixed map is checked: a live obstacle at the goal may still move away.
    """
    resolution, ox, oy, width, height = info
    if not (math.isfinite(x) and math.isfinite(y)):
        return 'the goal is not a valid point'
    i0, j0 = int(math.floor((x - ox) / resolution)), int(math.floor((y - oy) / resolution))
    if not (0 <= i0 < width and 0 <= j0 < height):
        return 'the goal is outside the map'
    n = int(math.ceil(clearance / resolution))
    for j in range(j0 - n, j0 + n + 1):
        for i in range(i0 - n, i0 + n + 1):
            if (i - i0) ** 2 + (j - j0) ** 2 > n * n:
                continue
            if not (0 <= i < width and 0 <= j < height):
                return 'the goal is too close to the edge of the map'
            if data[j * width + i] != 0:
                return 'the goal is in or too close to a wall or obstacle'
    return None


class Mission:
    """Goal bookkeeping: give up clearly instead of standing or circling forever."""

    NO_PATH_TIMEOUT = 30.0
    PROGRESS_TIMEOUT, PROGRESS, LONGER_ROUTE = 120.0, 0.25, 1.0

    def __init__(self):
        """No goal yet; id counts goals so an old plan is never used for a new goal."""
        self.goal, self.result = None, 'idle: waiting for a goal'
        self.id = 0

    def start(self, now, goal):
        """A new goal: reset the progress and no-path timers."""
        self.goal, self.id = goal, self.id + 1
        self.no_path_since, self.best, self.best_at = None, math.inf, now
        self.result = None

    def update(self, now, x, y, state, remaining=None):
        """Returns the final message when the goal ends, otherwise None.

        Progress is measured on the remaining planned path: on a detour the straight-line
        distance to the goal grows for a while.
        """
        if self.goal is None:
            return None
        distance = math.hypot(self.goal[0] - x, self.goal[1] - y) if remaining is None else remaining
        if self.best == math.inf:
            self.best = distance
        elif distance < self.best - self.PROGRESS:
            self.best, self.best_at = distance, now
        elif distance > self.best + self.LONGER_ROUTE:
            # A newly seen obstacle forced a longer route: measure progress along that one.
            self.best, self.best_at = distance, now
        if state == 'arrived':
            return self.finish('arrived at the goal')
        if state == 'no path':
            self.no_path_since = self.no_path_since or now
            if now - self.no_path_since > self.NO_PATH_TIMEOUT:
                return self.finish('stopped: no free path to the goal, set a new goal')
        else:
            self.no_path_since = None
        if (
            state not in ('turning at the goal', 'settling at the goal')
            and now - self.best_at > self.PROGRESS_TIMEOUT
        ):
            return self.finish('stopped: no progress towards the goal, set a new goal')
        return None

    def finish(self, message):
        """End the goal with this message (it is shown as the status)."""
        self.goal, self.result = None, message
        return message

    def cancel(self):
        """Operator stop: drop the goal; the caller ramps the robot down and holds it."""
        return self.finish('stopped: navigation cancelled, set a new goal')

    def reject(self, problem):
        """A goal that cannot be reached also ends the current one: the operator wanted to go elsewhere."""
        self.id += 1
        return self.finish('rejected: %s, choose a free spot' % problem)


class Escape:
    """Back out of a footprint-in-collision spot where move_base finds no command."""

    def __init__(self):
        """Not stuck, not backing."""
        self.still_since = None
        self.until = 0.0

    def update(self, now, goal_active, points, moving):
        """Back-out speed (m/s, sign away from the nearest point) while backing, else None."""
        nearest = min(points, key=lambda p: math.hypot(*p), default=None)
        close = nearest is not None and math.hypot(*nearest) < STOP_RADIUS + 0.08
        if not goal_active or not close:
            self.still_since, self.until = None, 0.0
            return None
        if now < self.until:
            return -0.08 if nearest[0] > 0 else 0.08
        if moving or self.still_since is None:
            self.still_since = now
        elif now - self.still_since > 4.0:
            self.until, self.still_since = now + 3.0, None
        return None


def run():
    """The ROS node (see the module docstring for the steps). Imports ROS only here, so the pure
    functions above can be unit-tested without ROS.
    """
    import os
    from urllib.parse import urlparse

    master = urlparse(os.environ.get('ROS_MASTER_URI', ''))
    if master.hostname not in ('127.0.0.1', 'localhost') or master.port != 11321:
        raise SystemExit('Campus navigation requires the local simulation ROS master on port 11321.')

    import threading
    import rospy
    import tf
    from gazebo_msgs.msg import ModelStates
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from nav_msgs.srv import GetPlan
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Empty, String
    from visualization_msgs.msg import Marker

    # Publishers, controller objects and the shared state of the callbacks.
    rospy.init_node('campus_nav_bridge')
    transforms = tf.TransformBroadcaster()
    velocity = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    odometry = rospy.Publisher('/campus/odom', Odometry, queue_size=1)
    pose_sample = None
    scan_samples = {}
    request = None
    escape = Escape()
    motion = Motion()
    follower = Follower()
    mission = Mission()
    plan = (0, 0.0, [])  # (mission id, time, points)
    status_text = rospy.Publisher('/campus/nav_status', String, queue_size=1, latch=True)
    status_marker = rospy.Publisher('/campus/nav_status_marker', Marker, queue_size=1)
    path_out = rospy.Publisher('/campus/plan', Path, queue_size=1)
    shown = None
    log = open(os.path.expanduser('~/.local/state/tron-control/campus_motion.csv'), 'w', buffering=1)
    log.write(
        'sim_time,x,y,yaw,roll,pitch,request_v,request_w,target_v,target_w,actual_v,actual_w,cmd_v,cmd_w,reason\n'
    )
    speed = turn = 0.0
    last_stamp = None
    static_map = None

    def on_models(message):
        """Gazebo model states: keep the robot's pose and twist with the arrival time."""
        nonlocal pose_sample
        if MODEL in message.name:
            index = message.name.index(MODEL)
            pose_sample = (time.monotonic(), message.pose[index], message.twist[index])
        else:
            pose_sample = None

    def on_scan(message, frame):
        """Keep the newest scan of each simulated laser with its arrival time."""
        scan_samples[frame] = (time.monotonic(), message)

    def on_request(message):
        """Manual velocity request (tests / teleoperation), used only when no goal is active."""
        nonlocal request
        request = (time.monotonic(), message)

    def on_map(message):
        """Static map, used to reject goals inside or next to walls (goal_problem)."""
        nonlocal static_map
        info = message.info
        static_map = (
            (info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height),
            message.data,
        )

    def on_cancel(_):
        """Operator stop from the GUI (/campus/cancel)."""
        if mission.goal is not None:
            mission.cancel()
            rospy.loginfo('Campus navigation: goal cancelled by the operator')

    def on_goal(message):
        """New goal from RViz (/campus/goal): reject it if unreachable on the map, otherwise start it."""
        if message.header.frame_id.lstrip('/') not in ('', MAP_FRAME):
            rospy.logwarn('Campus navigation: goal ignored, it must be in %s', MAP_FRAME)
            return
        x, y = message.pose.position.x, message.pose.position.y
        problem = 'the map is not loaded yet' if static_map is None else goal_problem(*static_map, x, y)
        if problem:
            mission.reject(problem)
            rospy.logwarn('Campus navigation: goal %.2f %.2f rejected: %s', x, y, problem)
            return
        q = message.pose.orientation
        yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
        mission.start(time.monotonic(), (message.pose.position.x, message.pose.position.y, yaw))
        follower.at_goal = False
        rospy.loginfo(
            'Campus navigation: new goal %.2f %.2f', message.pose.position.x, message.pose.position.y
        )

    def planner():
        """Replan twice a second on move_base's global costmap, which holds the live obstacles."""
        nonlocal plan
        make_plan = rospy.ServiceProxy('/move_base/make_plan', GetPlan)
        while not rospy.is_shutdown():
            goal, number, model = mission.goal, mission.id, pose_sample
            if goal and model:
                start, end = PoseStamped(), PoseStamped()
                start.header.frame_id = end.header.frame_id = MAP_FRAME
                start.pose.position.x, start.pose.position.y = model[1].position.x, model[1].position.y
                start.pose.orientation = model[1].orientation
                end.pose.position.x, end.pose.position.y = goal[:2]
                end.pose.orientation.w = 1.0
                points = []
                try:
                    found = make_plan(start, end, 0.0).plan
                    points = [(p.pose.position.x, p.pose.position.y) for p in found.poses]
                    found.header.frame_id = MAP_FRAME
                    path_out.publish(found)
                except (rospy.ServiceException, rospy.ROSException) as error:
                    rospy.logwarn_throttle(5, 'Campus navigation: planner unavailable: %s' % error)
                plan = (number, time.monotonic(), points)
            time.sleep(0.5)

    # Wire up the inputs, start the planner thread, and publish zero on shutdown.
    rospy.Subscriber('/gazebo/model_states', ModelStates, on_models, queue_size=1)
    for frame, sensor in SENSORS.items():
        rospy.Subscriber(sensor[0], LaserScan, on_scan, frame, queue_size=1)
    rospy.Subscriber('/campus/nav_cmd_vel', Twist, on_request, queue_size=1)
    rospy.Subscriber('/campus/map', OccupancyGrid, on_map, queue_size=1)
    rospy.Subscriber('/campus/goal', PoseStamped, on_goal, queue_size=1)
    rospy.Subscriber('/campus/cancel', Empty, on_cancel, queue_size=1)
    threading.Thread(target=planner, daemon=True).start()
    rospy.on_shutdown(lambda: velocity.publish(Twist()))
    # Main loop, every PERIOD (50 ms).
    while not rospy.is_shutdown():
        now = time.monotonic()
        model, desired = pose_sample, request
        state = None
        upright, points, reason = False, None, 'no fresh pose from Gazebo'
        # 1-2. Fresh pose (< 0.35 s): publish TF and odometry, then collect obstacle points.
        if model and now - model[0] < 0.35:
            _, pose, twist = model
            q = pose.orientation
            roll, pitch, yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))
            upright = abs(roll) < 0.24 and abs(pitch) < 0.24 and pose.position.z > 0.25
            reason = '' if upright else 'robot is tilted or down'
            stamp = rospy.Time.now()
            if stamp.to_sec() > 0 and stamp != last_stamp:
                last_stamp = stamp
                rotation = tf.transformations.quaternion_from_euler(0, 0, yaw)
                transforms.sendTransform(
                    (pose.position.x, pose.position.y, 0), rotation, stamp, BASE_FRAME, MAP_FRAME
                )
                tilt = tf.transformations.quaternion_from_euler(roll, pitch, 0)
                tilt_matrix = tf.transformations.quaternion_matrix(tilt)[:3, :3]
                for frame, (_, x, y, z, mount_yaw, _, _) in SENSORS.items():
                    sx, sy, sz = tilt_matrix.dot((x, y, z))
                    mount = tf.transformations.quaternion_from_euler(0, 0, mount_yaw)
                    transforms.sendTransform(
                        (sx, sy, sz + pose.position.z),
                        tf.transformations.quaternion_multiply(tilt, mount),
                        stamp,
                        frame,
                        BASE_FRAME,
                    )
                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = MAP_FRAME
                odom.child_frame_id = BASE_FRAME
                odom.pose.pose.position.x = pose.position.x
                odom.pose.pose.position.y = pose.position.y
                (
                    odom.pose.pose.orientation.x,
                    odom.pose.pose.orientation.y,
                    odom.pose.pose.orientation.z,
                    odom.pose.pose.orientation.w,
                ) = rotation
                # The tracked velocity, not Gazebo's raw twist: balancing sway of +-0.1 m/s and
                # +-0.4 rad/s would push DWA's acceleration window off every useful command.
                odom.twist.twist.linear.x, odom.twist.twist.angular.z = speed, turn
                odometry.publish(odom)
            # Every scanner must be fresh: without one of them a direction is blind.
            points = []
            for frame in SENSORS:
                sample = scan_samples.get(frame)
                found = None
                if sample and scan_fresh(stamp.to_sec(), sample[1].header.stamp.to_sec(), now, sample[0]):
                    found = scan_points(sample[1], frame, roll, pitch, pose.position.z)
                if found is None:
                    points, reason = None, 'no fresh scan from ' + frame
                    break
                points += found

        # Choose the target command: plan follower, back-out, or a manual request; then make it safe.
        target, target_turn = 0.0, 0.0
        if upright and points is not None:
            active = mission.goal is not None
            moving = abs(speed) > 0.02 or abs(turn) > 0.08
            back_out = escape.update(now, active, points, moving)
            if active:
                number, planned_at, route = plan
                if number != mission.id or now - planned_at > 2.0:
                    route = []
                target, target_turn, state = follower.command(
                    pose.position.x, pose.position.y, yaw, route, mission.goal
                )
                if state == 'no path' and number != mission.id:
                    state = 'planning'
            if back_out is not None:
                target, target_turn, reason = back_out, 0.0, 'backing out of a tight spot'
            elif not active and desired and now - desired[0] < 0.30:
                # Manual requests (tests, teleoperation) only without a goal; still safety-limited.
                target, target_turn = desired[1].linear.x, desired[1].angular.z
            wanted = target
            target, target_turn = limit_command(points, target, target_turn)
            if wanted and not target:
                reason = 'obstacle in the direction of travel'
            if active:
                # Progress is measured along the remaining planned path.
                remaining = None
                if route:
                    nearest = min(
                        range(len(route)),
                        key=lambda i: math.hypot(
                            route[i][0] - pose.position.x, route[i][1] - pose.position.y
                        ),
                    )
                    remaining = sum(
                        math.hypot(b[0] - a[0], b[1] - a[1])
                        for a, b in zip(route[nearest:], route[nearest + 1 :])
                    )
                finished = mission.update(now, pose.position.x, pose.position.y, state, remaining)
                if finished:
                    target = target_turn = 0.0
        else:
            escape.update(now, False, [], False)
        # One clear line for the person watching: what the robot is doing and why.
        if mission.goal is None and upright and points is not None:
            text = mission.result
        elif reason:
            text = ('waiting: ' if reason.startswith(('obstacle', 'backing')) else 'stopped: ') + reason
        else:
            text = state or 'planning'
        if text != shown:
            shown = text
            status_text.publish(String(text))
            rospy.loginfo('Campus navigation: %s', text)
        if model and now - model[0] < 0.35:
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = MAP_FRAME, rospy.Time.now()
            marker.ns, marker.type, marker.action = 'campus_nav_status', Marker.TEXT_VIEW_FACING, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (
                pose.position.x,
                pose.position.y,
                1.4,
            )
            marker.pose.orientation.w, marker.scale.z = 1.0, 0.3
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
                (0.2, 0.9, 0.2, 1.0)
                if text.startswith(('driving', 'arrived', 'turning'))
                else (1.0, 0.6, 0.1, 1.0)
            )
            marker.text = text
            marker.lifetime = rospy.Duration(1.0)
            status_marker.publish(marker)
        if reason:
            rospy.logwarn_throttle(2, 'Campus navigation: ' + reason)
        # Never jump to zero: an abrupt step can topple a balancing robot.
        measured = (0.0, 0.0)
        if model and now - model[0] < 0.35:
            measured = motion.measure(rospy.Time.now().to_sec(), pose.position.x, pose.position.y, yaw)
            idle = not target and not target_turn and abs(speed) < 0.01 and abs(turn) < 0.05
            # Correcting the standing position is a motion too: only with fresh sensors.
            keep = motion.station(
                pose.position.x,
                pose.position.y,
                yaw,
                idle or motion.hold is not None and not target and not target_turn,
            )
            if upright and points is not None and motion.hold is not None:
                target, target_turn = limit_command(points, *keep)
        speed = ramp(speed, target, ACCELERATION * PERIOD, DECELERATION * PERIOD)
        turn = ramp(turn, target_turn, TURN_ACCELERATION * PERIOD, 2 * TURN_ACCELERATION * PERIOD)
        output = Twist()
        output.linear.x, output.angular.z = motion.command(speed, turn, *measured)
        if model and now - model[0] < 0.35:
            request_v, request_w = (
                (desired[1].linear.x, desired[1].angular.z) if desired and now - desired[0] < 0.30 else (0, 0)
            )
            log.write(
                ','.join(
                    '%.3f' % v
                    for v in (
                        rospy.Time.now().to_sec(),
                        pose.position.x,
                        pose.position.y,
                        yaw,
                        roll,
                        pitch,
                        request_v,
                        request_w,
                        speed,
                        turn,
                        measured[0],
                        measured[1],
                        output.linear.x,
                        output.angular.z,
                    )
                )
                + ','
                + reason.replace(',', ';')
                + '\n'
            )
        velocity.publish(output)
        time.sleep(PERIOD)


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == '--urdf':
        print(with_laser(subprocess.check_output(sys.argv[2:], text=True)))
    else:
        run()
