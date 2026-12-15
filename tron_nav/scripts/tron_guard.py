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
"""
import math

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def in_rect(pts, rect):
    """Points inside the box [-back, front] x [-half_w, half_w] (body frame)."""
    front, back, half_w = rect
    return (pts[:, 0] < front) & (pts[:, 0] > -back) & (np.abs(pts[:, 1]) < half_w)


def arc_hits(pts, vx, wz, seconds, rect, dt=0.1):
    """Would the box, driven at (vx, wz) for `seconds`, touch any point (body frame, Nx2)?"""
    if pts is None or not len(pts):
        return False
    for t in np.arange(0.0, seconds + 1e-9, dt):
        th = wz * t
        if abs(wz) > 1e-6:
            x, y = vx / wz * math.sin(th), vx / wz * (1 - math.cos(th))
        else:
            x, y = vx * t, 0.0
        c, s = math.cos(th), math.sin(th)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        if in_rect(np.c_[c * dx + s * dy, -s * dx + c * dy], rect).any():
            return True
    return False


def front_band_hits(pts, front, reach, half_w):
    """Anything ahead of the body, closer than reach and within the wide band."""
    if pts is None or not len(pts):
        return False
    return bool(((pts[:, 0] >= front - 0.05) & (pts[:, 0] < reach) & (np.abs(pts[:, 1]) < half_w)).any())


class Guard:
    def __init__(self):
        self.front = rospy.get_param('~front', 0.32)        # footprint front from body (m)
        self.half_w = rospy.get_param('~half_width', 0.28)  # footprint half width (m)
        self.back = rospy.get_param('~back', 0.32)           # footprint back from body (m)
        # Gap kept on every side of the footprint. The footprint itself is ~6-8 cm larger than the real
        # body, so real gap >= ~0.10 m. Slightly below the costmap padding (0.05 m): the guard must not be
        # stricter than the planner, or the robot waits for ever in front of a path the planner likes.
        self.margin = rospy.get_param('~margin', 0.04)
        self.arc_s = rospy.get_param('~arc_s', 1.4)          # look-ahead along the commanded arc (s)
        self.turn_s = rospy.get_param('~turn_s', 1.0)
        self.front_reach = rospy.get_param('~front_reach', 0.80)
        self.front_band = rospy.get_param('~front_band', 0.04)
        self.min_moving_x = rospy.get_param('~min_moving_x', 0.3)   # the bridge raises smaller commands to this
        self.blind = rospy.get_param('~blind_range', 0.50)     # LiDAR range_min + a little
        self.memory_s = rospy.get_param('~memory_s', 10.0)
        self.clear_s = rospy.get_param('~clear_s', 1.0)
        self.blind_keep_s = rospy.get_param('~blind_keep_s', 30.0)
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.mem = np.zeros((0, 3))     # remembered obstacle points: x, y (odom), time
        self.last_obstacle = -1e9
        self.scan_xy = None
        self.scan_time = -1e9
        self.cmd = Twist()
        self.cmd_time = -1e9
        self.blocked = False
        self.turn_speed = rospy.get_param('~turn_speed', 0.4)
        self.turning = 0.0          # current assisted turn direction (0 = off)
        self.plan = None
        self.plan_time = -1e9
        self.tf_buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buf)
        self.plan_frame = rospy.get_param('~plan_frame', 'map')
        rospy.Subscriber('/move_base/GlobalPlanner/plan', Path, self.on_plan, queue_size=1)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.pub_ev = rospy.Publisher('/tron/guard', String, queue_size=5, latch=True)
        # Latched start-up state: the GUI shows "running (clear)" before the first STOP/clear change.
        self.pub_ev.publish(String('clear'))
        rospy.Subscriber(rospy.get_param('~scan', '/tron/scan_obs'), LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/cmd_vel_nav', Twist, self.on_cmd, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.tick)

    def on_scan(self, m):
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r)
        self.scan_xy = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]
        self.scan_time = rospy.get_time()
        self.remember(m.header.stamp)

    def body_in_odom(self, stamp=rospy.Time(0)):
        try:
            t = self.tf_buf.lookup_transform(self.odom_frame, 'body', stamp, rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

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
            inside_body = (np.abs(bx) < 0.20) & (np.abs(by) < 0.15)   # the robot stands there: gone
            keep = keep[((age < self.memory_s) | (in_blind & (age < self.blind_keep_s))) & ~inside_body]
        elif len(keep):
            keep = keep[now - keep[:, 2] < self.blind_keep_s]
        if pose is not None:
            near = self.scan_xy[np.hypot(self.scan_xy[:, 0], self.scan_xy[:, 1]) < 1.2]
            if len(near):
                x, y, th = pose
                c, s_ = math.cos(th), math.sin(th)
                ox = x + c * near[:, 0] - s_ * near[:, 1]
                oy = y + s_ * near[:, 0] + c * near[:, 1]
                keep = np.vstack([keep, np.c_[ox, oy, np.full(len(ox), now)]])
        if len(keep) > 4000:
            keep = keep[-4000:]
        self.mem = keep

    def blind_points(self):
        """Remembered points that are now in the LiDAR blind zone (body frame)."""
        if not len(self.mem):
            return np.zeros((0, 2))
        pose = self.body_in_odom()
        if pose is None:
            return np.zeros((0, 2))
        x, y, th = pose
        dx, dy = self.mem[:, 0] - x, self.mem[:, 1] - y
        c, s_ = math.cos(th), math.sin(th)
        bx, by = c * dx + s_ * dy, -s_ * dx + c * dy
        sel = np.hypot(bx, by) < self.blind
        return np.c_[bx[sel], by[sel]]

    def on_plan(self, m):
        self.plan = np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]) if m.poses else None
        self.plan_time = rospy.get_time()

    def heading_error(self):
        """Angle from the robot heading to the plan point 0.7 m ahead (None if unknown)."""
        if self.plan is None or len(self.plan) < 2 or rospy.get_time() - self.plan_time > 3.0:
            return None
        try:
            t = self.tf_buf.lookup_transform(self.plan_frame, 'body', rospy.Time(0), rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            return None
        x, y = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        d = np.hypot(self.plan[:, 0] - x, self.plan[:, 1] - y)
        k = int(np.argmin(d))
        ahead = np.nonzero(d[k:] > 0.7)[0]
        if not len(ahead):
            return None                       # near the goal: leave it to DWA
        tx, ty = self.plan[k + ahead[0]]
        return math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw), math.cos(math.atan2(ty - y, tx - x) - yaw))

    def on_cmd(self, m):
        self.cmd = m
        self.cmd_time = rospy.get_time()

    def points(self):
        pts = self.blind_points()
        if self.scan_xy is not None and len(self.scan_xy):
            pts = np.vstack([pts, self.scan_xy])
        return pts

    def rect(self):
        m = self.margin
        return (self.front + m, self.back + m, self.half_w + m)

    def obstacle_ahead(self, vx, wz):
        if self.scan_xy is None:
            return False
        pts = self.points()
        return (arc_hits(pts, max(vx, self.min_moving_x), wz, self.arc_s, self.rect()) or
                front_band_hits(pts, self.front, self.front_reach, self.half_w + self.front_band))

    def too_close_to_turn(self, wz):
        """Turning by what the command does in turn_s would bring the footprint + margin onto
        something (seen now or remembered in the blind zone)."""
        return arc_hits(self.points(), 0.0, wz, self.turn_s, self.rect())

    def tick(self, _):
        now = rospy.get_time()
        out = Twist()
        why = ''
        if now - self.cmd_time > 0.5:
            pass                                   # no planner command: zero (the bridge also has a watchdog)
        elif now - self.scan_time > 0.5:
            why = 'no fresh obstacle scan'
        else:
            out.angular.z = self.cmd.angular.z
            out.linear.x = self.cmd.linear.x
            err = self.heading_error()
            if err is not None and (abs(err) > math.radians(60) or (self.turning and abs(err) > math.radians(25))):
                if not self.turning:
                    self.turning = math.copysign(1.0, err)
                    self.pub_ev.publish(String('TURN in place %.0f deg' % math.degrees(err)))
                out.linear.x, out.angular.z = 0.0, self.turning * self.turn_speed
            else:
                self.turning = 0.0
            if out.linear.x > 0 and self.obstacle_ahead(out.linear.x, out.angular.z):
                self.last_obstacle = now
            if out.linear.x > 0 and now - self.last_obstacle < self.clear_s:
                out.linear.x = 0.0
                why = 'obstacle ahead'
            if out.angular.z != 0.0 and out.linear.x == 0.0 and self.too_close_to_turn(out.angular.z):
                out.angular.z = 0.0              # a corner of the body would sweep into it
                why = (why + ', ' if why else '') + 'too close to turn'
        blocked = bool(why)
        if blocked != self.blocked:
            self.pub_ev.publish(String('STOP: ' + why if blocked else 'clear'))
            if blocked:
                rospy.logwarn('tron_guard: %s -> forward motion cut', why)
        self.blocked = blocked
        if now - self.cmd_time <= 0.5 or blocked:
            self.pub.publish(out)


if __name__ == '__main__':
    rospy.init_node('tron_guard')
    Guard()
    rospy.spin()
