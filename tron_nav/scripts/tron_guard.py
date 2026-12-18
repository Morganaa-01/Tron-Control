#!/usr/bin/env python3
"""Last safety layer between move_base and the bridge: /cmd_vel_nav -> /cmd_vel.

* 1.6.2 - keep a gap: the footprint (+ margin 0.04 m on every side) is moved along the commanded
  arc for ~arc_s~ seconds (forward speed at least 0.3 m/s, the robot's real minimum). If any
  obstacle point (live ~scan~ or remembered in the blind zone) falls inside on the way, forward
  motion is cut to 0. This covers the front AND the sides of the wheels while the robot curves.
* Front band: anything within ~front_reach~ (0.8 m from the body centre) ahead and less than
  half width + ~front_band~ to the side stops forward motion too, whatever the arc does.
* Turning is cut when the footprint + margin, turned by what the command does in ~turn_s~,
  would touch an obstacle (old rule: anything in the whole swept circle - far too strict).
  Otherwise turning in place stays allowed, so the planner can still turn away.
* Everything is cut to 0 if the obstacle scan (/tron/scan_obs) or /cmd_vel_nav is older than 0.5 s.
* Blind-zone memory: the LiDAR reports nothing closer than ~0.45 m, so an obstacle that the robot
  approaches (or that is pushed in front of it) VANISHES from the scan. Obstacle points seen
  near the robot are kept in the odom frame for ~memory_s; while such a remembered point lies
  in the blind zone it still blocks forward motion. Turning in place (and time) clears it.
* Release hysteresis: after a STOP, forward motion is allowed only once the box has been clear
  for clear_s (no stop/go bursts into an obstacle at the edge of the box).
* Turn assist: DWA dithers when the path starts behind the robot (it sends tiny
  rotations, below what a wheel-foot robot reacts to). If the global path 0.7 m ahead lies more
  than 60 deg off the heading, the guard turns the robot IN PLACE (x = 0, |z| = turn_speed) until
  it is within 25 deg. It never adds forward motion.
  1.6.8: within the last 0.7 m it aims at the goal itself (turn if > 30 deg off, until < 10 deg),
  Facing the goal it crawls at least at goal_creep: DWA's last-metre crawl (~0.07 m/s) is below the
  bridge dead band, so the robot used to stop 0.3-0.6 m short until move_base gave up.
* 1.6.3 - modes: /tron/nav_mode "normal" | "tight" (nav_modes.py) switches margin, front reach,
  front band and arc look-ahead while running (TRON Control "Normál / Szűk" switch).
* 1.6.3 - back out: when forward motion AND turning have both been blocked for ~backout_wait~ s
  while the planner still commands, and nothing is behind the robot (footprint + margin moved back
  ~backout_dist~ + 0.1 m, live scan and blind-zone memory), the robot backs ~backout_dist~ straight at
  the robot's minimum speed, then the planner tries again. At most ~backout_max~ times per goal
  attempt (until it moves forward again); never when the rear is not clear.
"""

import math

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# nav_modes.py lives next to this script; rosrun does not put this folder on the import path.
import os as _os
import sys as _sys

_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
import nav_modes  # noqa: E402
from tron_scan_memory import seen_free  # noqa: E402


# ---------------------------------------------------------------------------------------------------
# Geometry helpers (pure functions, also used by the unit tests)
# ---------------------------------------------------------------------------------------------------
def in_rect(pts, rect):
    """Points inside the box [-back, front] x [-half_w, half_w] (body frame)."""
    front, back, half_w = rect
    return (pts[:, 0] < front) & (pts[:, 0] > -back) & (np.abs(pts[:, 1]) < half_w)


def arc_hits(pts, vx, wz, seconds, rect, dt=0.1):
    """Would the box, driven at (vx, wz) for `seconds`, touch any point (body frame, Nx2)?"""
    if pts is None or not len(pts):
        return False
    # Step along the arc every dt seconds. At each step, move the obstacle points into the frame of
    # the robot's future pose and check them against the box. (Constant-speed circular arc model.)
    for t in np.arange(0.0, seconds + 1e-9, dt):
        th = wz * t
        if abs(wz) > 1e-6:
            # Position on a circle of radius vx/wz after turning by th.
            x, y = vx / wz * math.sin(th), vx / wz * (1 - math.cos(th))
        else:
            x, y = vx * t, 0.0
        c, s = math.cos(th), math.sin(th)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        # Rotate by -th: world (body-at-start) -> future body frame.
        if in_rect(np.c_[c * dx + s * dy, -s * dx + c * dy], rect).any():
            return True
    return False


def front_band_hits(pts, front, reach, half_w):
    """Anything ahead of the body, closer than reach and within the wide band."""
    if pts is None or not len(pts):
        return False
    return bool(((pts[:, 0] >= front - 0.05) & (pts[:, 0] < reach) & (np.abs(pts[:, 1]) < half_w)).any())


class Guard:
    """The guard node. Inputs, outputs and its 20 Hz decision loop (tick).

    Inputs:  /cmd_vel_nav (planner command), /tron/scan_obs (low obstacle scan, body frame),
             /move_base/GlobalPlanner/plan (for turn assist), /tron/nav_mode, TF odom->body.
    Outputs: /cmd_vel (to the bridge), /tron/guard (latched text events for the GUI:
             "clear", "STOP: ...", "TURN in place ...", "BACK OUT ...", "mode ...").
    Geometry is in the body frame: x forward, y left, metres.
    """

    def __init__(self):
        """Read the parameters (defaults = Normal mode), set up subscribers/publishers and the 20 Hz timer."""
        # Footprint (m from the body centre). Same numbers as the move_base footprint.
        self.front = rospy.get_param('~front', 0.32)  # footprint front from body (m)
        self.half_w = rospy.get_param('~half_width', 0.28)  # footprint half width (m)
        self.back = rospy.get_param('~back', 0.32)  # footprint back from body (m)
        # Gap kept on every side of the footprint. The footprint itself is ~6-8 cm larger than the real
        # body, so real gap >= ~0.10 m. Slightly below the costmap padding (0.05 m): the guard must not be
        # stricter than the planner, or the robot waits for ever in front of a path the planner likes.
        self.margin = rospy.get_param('~margin', 0.04)
        self.arc_s = rospy.get_param('~arc_s', 1.4)  # look-ahead along the commanded arc (s)
        self.turn_s = rospy.get_param('~turn_s', 1.0)
        self.front_reach = rospy.get_param('~front_reach', 0.80)
        self.front_band = rospy.get_param('~front_band', 0.04)
        # The bridge raises smaller commands to this
        self.min_moving_x = rospy.get_param('~min_moving_x', 0.3)
        self.blind = rospy.get_param('~blind_range', 0.50)  # LiDAR range_min + a little
        self.memory_s = rospy.get_param('~memory_s', 10.0)
        self.clear_s = rospy.get_param('~clear_s', 1.0)
        self.blind_keep_s = rospy.get_param('~blind_keep_s', 5.0)  # 1.7.0: was 30 s (Morgana: 5 s)
        self.lidar_min = rospy.get_param('~lidar_min', 0.45)  # closer points cannot be re-checked
        self.scan_raw = None  # (ranges, angle_min, angle_increment) of the newest scan
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        # Internal state.
        self.mem = np.zeros((0, 3))  # remembered obstacle points: x, y (odom), time
        self.last_obstacle = -1e9
        self.scan_xy = None
        self.scan_time = -1e9
        self.cmd = Twist()
        self.cmd_time = -1e9
        self.blocked = False
        self.turn_speed = rospy.get_param('~turn_speed', 0.4)
        # 1.6.8 goal approach: within 0.7 m of the goal, turn in place towards it when it is more than
        # goal_turn_start off (until goal_turn_stop); not within goal_assist_min (the goal tolerance).
        self.goal_turn_start = math.radians(rospy.get_param('~goal_turn_start_deg', 30.0))
        self.goal_turn_stop = math.radians(rospy.get_param('~goal_turn_stop_deg', 10.0))
        self.goal_assist_min = rospy.get_param('~goal_assist_min', 0.22)
        # DWA slows to a crawl (~0.07 m/s) in the last 0.3-0.6 m; that is below the bridge dead band
        # (0.12 m/s), so the robot stood still short of the goal until move_base aborted
        # ("oscillating", Campus Heart V3 sim 2026-12-18). Facing the goal, crawl at goal_creep instead
        # (the bridge lifts it to the robot's minimum speed); the obstacle checks below still apply.
        self.goal_creep = rospy.get_param('~goal_creep', 0.15)
        # Smallest DWA forward command that counts as 'wants to go forward' for the path creep (2c).
        self.creep_min = rospy.get_param('~creep_min', 0.02)
        self.near_goal = False
        self.turning = 0.0  # current assisted turn direction (0 = off)
        self.plan = None
        self.plan_time = -1e9
        self.tf_buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buf)
        self.plan_frame = rospy.get_param('~plan_frame', 'map')
        self.mode = 'normal'  # current navigation mode (set by on_mode)
        # Back-out (1.6.3): reverse a little when fully stuck, see backout_step().
        self.backout_enabled = rospy.get_param('~backout', True)
        self.backout_wait = rospy.get_param('~backout_wait', 3.0)
        self.backout_dist = rospy.get_param('~backout_dist', 0.25)
        self.backout_speed = rospy.get_param('~backout_speed', 0.3)  # the robot's real minimum
        self.backout_max = rospy.get_param('~backout_max', 2)
        self.backouts = 0
        self.backout_until = 0.0
        self.stuck_since = None
        # ROS wiring.
        rospy.Subscriber('/tron/nav_mode', String, self.on_mode, queue_size=2)
        rospy.Subscriber('/move_base/GlobalPlanner/plan', Path, self.on_plan, queue_size=1)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.pub_ev = rospy.Publisher('/tron/guard', String, queue_size=5, latch=True)
        # Latched start-up state: the GUI shows "running (clear)" before the first STOP/clear change.
        self.pub_ev.publish(String('clear'))
        rospy.Subscriber(rospy.get_param('~scan', '/tron/scan_obs'), LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/cmd_vel_nav', Twist, self.on_cmd, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.safe_tick)

    def on_mode(self, m):
        """/tron/nav_mode changed (GUI Normal / Tight switch): apply that mode's guard limits at once.

        The limits themselves live in nav_modes.py, shared with tron_mode.py, so the guard and the
        planner always use the same numbers. Unknown mode names are ignored (old limits stay).
        """
        mode = m.data.strip()
        try:
            params = nav_modes.guard_params(mode)
        except ValueError as ex:
            rospy.logwarn('tron_guard: %s', ex)
            return
        for k, v in params.items():
            setattr(self, k, v)
        self.mode = mode
        self.pub_ev.publish(
            String('mode %s: margin %.2f m, front %.2f m' % (mode, self.margin, self.front_reach))
        )

    def on_scan(self, m):
        """New obstacle scan: convert ranges to body-frame (x, y) points and update the blind-zone memory.
        Invalid (inf/NaN) ranges are dropped.
        """
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r)
        self.scan_xy = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]
        self.scan_raw = (m.ranges, m.angle_min, m.angle_increment)
        self.scan_time = rospy.get_time()
        self.remember(m.header.stamp)

    def body_in_odom(self, stamp=rospy.Time(0)):
        """Robot pose (x, y, yaw) in the odom frame at `stamp`, or None if TF has no answer yet.
        Used to store obstacle points in a fixed frame so they stay put while the robot moves.
        """
        try:
            t = self.tf_buf.lookup_transform(self.odom_frame, 'body', stamp, rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            return None
        q = t.transform.rotation
        return (
            t.transform.translation.x,
            t.transform.translation.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        )

    def remember(self, stamp):
        """Keep near obstacle points (< 1.2 m) in the odom frame, for the blind zone."""
        pose = self.body_in_odom(stamp) or self.body_in_odom()
        now = rospy.get_time()
        keep = self.mem
        if len(keep) and pose is not None:
            # A point the LiDAR can see again is refreshed by the live scan, so it may expire after
            # memory_s. A point inside the blind zone cannot be re-checked: keep it (up to blind_keep_s).
            x, y, th = pose
            dx, dy = keep[:, 0] - x, keep[:, 1] - y
            c, s_ = math.cos(th), math.sin(th)
            in_blind = np.hypot(c * dx + s_ * dy, -s_ * dx + c * dy) < self.blind
            age = now - keep[:, 2]
            bx, by = c * dx + s_ * dy, -s_ * dx + c * dy
            inside_body = (np.abs(bx) < 0.20) & (np.abs(by) < 0.15)  # the robot stands there: gone
            # Keep a point if it is young, or if it is in the blind zone and not too old; drop it if the
            # robot is now standing on it (then it was not a real obstacle, or it has moved away).
            # 1.7.0: drop points the LiDAR can see again but that are gone (person walked off).
            gone = seen_free(np.c_[bx, by], self.scan_raw, self.lidar_min)
            keep = keep[np.where(in_blind, age < self.blind_keep_s, age < self.memory_s) & ~inside_body & ~gone]
        elif len(keep):
            # No pose from TF: only age-out, cannot tell which points are in the blind zone.
            keep = keep[now - keep[:, 2] < self.blind_keep_s]
        if pose is not None:
            # Add the near live points (body -> odom) with the current time.
            near = self.scan_xy[np.hypot(self.scan_xy[:, 0], self.scan_xy[:, 1]) < 1.2]
            if len(near):
                x, y, th = pose
                c, s_ = math.cos(th), math.sin(th)
                ox = x + c * near[:, 0] - s_ * near[:, 1]
                oy = y + s_ * near[:, 0] + c * near[:, 1]
                keep = np.vstack([keep, np.c_[ox, oy, np.full(len(ox), now)]])
        # Bound the memory size (oldest points are dropped first).
        if len(keep) > 4000:
            keep = keep[-4000:]
        self.mem = keep

    def blind_points(self):
        """Remembered points that are now in the LiDAR blind zone (body frame)."""
        mem = self.mem  # local copy: the scan callback replaces self.mem from another thread
        if not len(mem):
            return np.zeros((0, 2))
        pose = self.body_in_odom()
        if pose is None:
            return np.zeros((0, 2))
        x, y, th = pose
        dx, dy = mem[:, 0] - x, mem[:, 1] - y
        c, s_ = math.cos(th), math.sin(th)
        bx, by = c * dx + s_ * dy, -s_ * dx + c * dy
        sel = np.hypot(bx, by) < self.blind
        return np.c_[bx[sel], by[sel]]

    def on_plan(self, m):
        """Store the newest global path (map frame) for the turn assist."""
        self.plan = np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]) if m.poses else None
        self.plan_time = rospy.get_time()

    def heading_error(self):
        """(angle from the robot heading to the plan point 0.7 m ahead, start, stop threshold), or None.

        Near the goal (less than 0.7 m of path left) the angle is to the goal itself, with the
        tighter goal_turn_start / goal_turn_stop thresholds (1.6.8).
        """
        # Local copy: on_plan replaces self.plan from another thread. Reading it twice while it was
        # replaced crashed the guard on the real robot (shapes 776 vs 773, campus 2026-12-18 17:00).
        plan = self.plan
        if plan is None or len(plan) < 2 or rospy.get_time() - self.plan_time > 3.0:
            return None
        try:
            t = self.tf_buf.lookup_transform(self.plan_frame, 'body', rospy.Time(0), rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            return None
        x, y = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        d = np.hypot(plan[:, 0] - x, plan[:, 1] - y)
        # Closest path point to the robot, then the first point at least 0.7 m away from it.
        k = int(np.argmin(d))
        ahead = np.nonzero(d[k:] > 0.7)[0]
        self.near_goal = not len(ahead)
        if not len(ahead):
            # 1.6.8: near the goal aim at the goal itself. The TRON1 cannot drive slower than
            # ~0.3 m/s, so with DWA's turn rates its tightest arc is ~0.6 m wide: a goal 0.3-0.7 m
            # off to the side was circled until move_base gave up ("oscillating"). Facing it first
            # lets DWA drive straight in. Inside the goal tolerance the bearing is noise: no assist.
            tx, ty = plan[-1]
            if math.hypot(tx - x, ty - y) <= self.goal_assist_min:
                return None
            bearing = math.atan2(ty - y, tx - x) - yaw
            return math.atan2(math.sin(bearing), math.cos(bearing)), self.goal_turn_start, self.goal_turn_stop
        tx, ty = plan[k + ahead[0]]
        bearing = math.atan2(ty - y, tx - x) - yaw
        return math.atan2(math.sin(bearing), math.cos(bearing)), math.radians(60), math.radians(25)

    def on_cmd(self, m):
        """Store the newest planner command; tick() treats it as stale after 0.5 s."""
        self.cmd = m
        self.cmd_time = rospy.get_time()

    def points(self):
        """All obstacle points to check, body frame: remembered blind-zone points + the live scan."""
        pts = self.blind_points()
        if self.scan_xy is not None and len(self.scan_xy):
            pts = np.vstack([pts, self.scan_xy])
        return pts

    def rect(self):
        """Footprint box enlarged by the current margin: (front, back, half width) in metres."""
        m = self.margin
        return (self.front + m, self.back + m, self.half_w + m)

    def obstacle_ahead(self, vx, wz):
        """Should forward motion be cut? True if the footprint driven along the commanded arc would touch
        something, or something is in the front band. Speed is raised to min_moving_x for the check
        because the bridge raises small speeds to the robot's real minimum anyway.
        No scan yet -> False here; tick() already blocks everything while the scan is stale.
        """
        if self.scan_xy is None:
            return False
        pts = self.points()
        return arc_hits(pts, max(vx, self.min_moving_x), wz, self.arc_s, self.rect()) or front_band_hits(
            pts, self.front, self.front_reach, self.half_w + self.front_band
        )

    def too_close_to_turn(self, wz):
        """Turning by what the command does in turn_s would bring the footprint + margin onto
        something (seen now or remembered in the blind zone)."""
        return arc_hits(self.points(), 0.0, wz, self.turn_s, self.rect())

    def rear_clear(self):
        """Backing straight by backout_dist (+0.1 m) would touch nothing seen or remembered."""
        if self.scan_xy is None:
            return False
        seconds = (self.backout_dist + 0.1) / self.backout_speed
        return not arc_hits(self.points(), -self.backout_speed, 0.0, seconds, self.rect())

    def backout_step(self, now, out, why):
        """Back-out state machine. Returns (out, why) to publish; may start/continue/stop backing."""
        if now < self.backout_until:
            if self.rear_clear():
                out.linear.x, out.angular.z = -self.backout_speed, 0.0
                return out, 'backing out'
            self.backout_until = 0.0
            self.pub_ev.publish(String('BACK OUT stopped: something behind'))
            return out, (why + ', ' if why else '') + 'nothing free behind'
        # blocked ahead or blocked from turning, and nothing else left to do (no stale data)
        fully_blocked = bool(why) and out.linear.x == 0.0 and out.angular.z == 0.0 and 'no fresh' not in why
        if not fully_blocked:
            if out.linear.x > 0.0:
                self.backouts = 0  # it moves again: a new attempt may back out again
            self.stuck_since = None
            return out, why
        if self.stuck_since is None:
            self.stuck_since = now
        if (
            self.backout_enabled
            and now - self.stuck_since > self.backout_wait
            and self.backouts < self.backout_max
            and self.rear_clear()
        ):
            self.backouts += 1
            self.stuck_since = None
            self.backout_until = now + self.backout_dist / self.backout_speed
            self.pub_ev.publish(
                String('BACK OUT %.2f m (%d/%d)' % (self.backout_dist, self.backouts, self.backout_max))
            )
            out.linear.x, out.angular.z = -self.backout_speed, 0.0
            return out, 'backing out'
        return out, why

    def safe_tick(self, event):
        """Timer callback: run tick(); on any error publish zero and keep the guard alive (1.7.0).

        An exception in a rospy.Timer callback ends the timer thread for good: the guard then went
        silent, the bridge watchdog stopped the robot and navigation stood still for 1.5 minutes
        (real campus run 2026-12-18 17:00). Now one bad tick only gives one zero command.
        """
        try:
            self.tick(event)
        except Exception as e:  # noqa: BLE001 - any error must fail safe, not kill the timer
            self.pub.publish(Twist())
            rospy.logerr_throttle(5.0, 'tron_guard: tick error, zero sent: %r' % (e,))

    def tick(self, _):
        """20 Hz decision: turn the planner's command into a safe /cmd_vel.

        Steps:
          1. no fresh planner command -> zero; no fresh scan -> zero with a reason,
          2. turn assist: if the path starts far behind the robot, replace the command by a turn in place,
          3. obstacle along the arc / in the front band -> forward speed 0 (and stay 0 for clear_s),
          4. turning in place would hit something -> turn rate 0,
          5. back-out state machine (only with a fresh scan),
          6. publish a GUI event when the blocked state changes, and publish the command.
        """
        now = rospy.get_time()
        out = Twist()
        why = ''
        # 1. Fresh inputs?
        if now - self.cmd_time > 0.5 and now >= self.backout_until:
            pass  # no planner command: zero (the bridge also has a watchdog)
        elif now - self.scan_time > 0.5:
            why = 'no fresh obstacle scan'
        else:
            out.angular.z = self.cmd.angular.z
            out.linear.x = self.cmd.linear.x
            # 2. Turn assist: start turning when the path is > 60 deg off; keep turning until < 25 deg
            #    (hysteresis, so it does not flip between turning and driving).
            heading = self.heading_error()
            err, start, stop = heading if heading is not None else (None, 0.0, 0.0)
            # 1.6.9: also turn in place when the path is between the stop and start angles and DWA
            # only crawls (below goal_creep): such a crawl is below the bridge deadband, so the robot
            # would stand still while DWA waits for it to turn (blocked-path detour sim, 2026-12-18).
            slow = 0.0 <= out.linear.x < self.goal_creep
            if err is not None and (abs(err) > start or (abs(err) > stop and (self.turning or slow))):
                if not self.turning:
                    self.turning = math.copysign(1.0, err)
                    self.pub_ev.publish(String('TURN in place %.0f deg' % math.degrees(err)))
                out.linear.x, out.angular.z = 0.0, self.turning * self.turn_speed
            else:
                self.turning = 0.0
                # 2b. Goal approach: facing the goal (within goal_turn_start) and outside the goal
                #     tolerance, never crawl slower than goal_creep (see __init__).
                if err is not None and self.near_goal and out.linear.x >= 0.0:
                    out.linear.x = max(out.linear.x, self.goal_creep)
                # 2c. Path creep (1.6.9): mid-path, DWA sometimes asks for a slow forward crawl
                #     (~0.07 m/s) that is below the bridge deadband, so the robot stands still for
                #     minutes (blocked-path detour sim, 2026-12-18). If DWA wants to go forward and
                #     the path ahead is within the turn-stop angle, crawl at goal_creep instead.
                #     The obstacle check below still applies.
                elif err is not None and abs(err) < stop and out.linear.x > self.creep_min:
                    out.linear.x = max(out.linear.x, self.goal_creep)
            # 3. Forward check. last_obstacle makes the stop "sticky": forward stays 0 until the box has
            #    been clear for clear_s (release hysteresis, no stop/go pulses into an obstacle).
            if out.linear.x > 0 and self.obstacle_ahead(out.linear.x, out.angular.z):
                self.last_obstacle = now
            if out.linear.x > 0 and now - self.last_obstacle < self.clear_s:
                out.linear.x = 0.0
                why = 'obstacle ahead'
            # 4. Turn-in-place check.
            if out.angular.z != 0.0 and out.linear.x == 0.0 and self.too_close_to_turn(out.angular.z):
                out.angular.z = 0.0  # a corner of the body would sweep into it
                why = (why + ', ' if why else '') + 'too close to turn'
        # 5. Back-out (needs a fresh scan to know the rear is clear).
        if now - self.scan_time <= 0.5:
            out, why = self.backout_step(now, out, why)
        # 6. Backing out is a planned action, not a "blocked" state. Events go to the GUI only on change.
        backing = why == 'backing out'
        if backing:
            why = ''
        blocked = bool(why)
        if blocked != self.blocked:
            self.pub_ev.publish(String('STOP: ' + why if blocked else 'clear'))
            if blocked:
                rospy.logwarn('tron_guard: %s -> forward motion cut', why)
        self.blocked = blocked
        # Publish while the planner is active, while blocked (explicit zeros) or while backing out.
        # When the planner is silent we publish nothing and the bridge watchdog sends zero.
        if now - self.cmd_time <= 0.5 or blocked or backing:
            self.pub.publish(out)


if __name__ == '__main__':
    rospy.init_node('tron_guard')
    Guard()
    rospy.spin()
