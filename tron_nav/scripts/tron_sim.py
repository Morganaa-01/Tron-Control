#!/usr/bin/env python3
"""Small 2D simulator of TRON1 for home testing of tron_nav (no robot, no Gazebo).

It replaces the robot + LiDAR + tron_scan_odom:
* /cmd_vel  ->  robot motion. Commands are shaped like tron_cmd_bridge.py does on the
  real robot: --min-x start threshold, clamps, 0.3 s watchdog. A first-order lag models inertia.
* publishes odom -> body TF, /tron/odom and a ray-cast /tron/scan from the map walls + boxes.
* boxes: param ~boxes [[x, y, size], ...]. RViz "Publish Point" (/clicked_point) drops a
  0.4 m box where you click; /tron_sim/add_box uses point.z as the size if > 0 (0.03 = chair leg).
  /tron_sim/clear_boxes (std_msgs/Empty) removes them.
* /tron_sim/truth (PoseStamped, map frame), /tron_sim/boxes (MarkerArray),
  /tron_sim/events (String: COLLISION ..., MINCLEAR <m>: smallest gap so far between the
  real body (~body~ half sizes, URDF + LiDAR offset reserve) and any wall or box).

The odom frame starts at the robot's start pose, like FAST-LIO, so the localizer must find
map -> odom itself (from /initialpose), exactly as on the robot.
"""

import math
import os
import threading

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker, MarkerArray

from tron_localizer import read_pgm, compose, inverse  # same package


class Sim:
    """The simulated robot and world. Two timers drive it:
      * step() every 20 ms: move the robot, detect collisions, publish odometry / TF / truth,
      * scan() every 100 ms: ray-cast the LiDAR scan.
    The world is the map's occupied cells plus square boxes (grid = walls + boxes).
    """

    def __init__(self):
        """Load the map, read the robot model parameters, set up topics and the two timers."""
        yaml_path = rospy.get_param('~map_yaml')
        meta = yaml.safe_load(open(yaml_path))
        img_path = (
            meta['image']
            if os.path.isabs(meta['image'])
            else os.path.join(os.path.dirname(yaml_path), meta['image'])
        )
        p = 1.0 - read_pgm(img_path)
        self.walls = np.flipud(p > meta.get('occupied_thresh', 0.65))  # row 0 = min y
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.h, self.w = self.walls.shape
        self.boxes = [tuple(b) for b in rospy.get_param('~boxes', [])]
        self.grid = self.walls.copy()
        self.rebuild()
        start = rospy.get_param('~start', [0.1, 0.2, 0.0])
        self.truth = (float(start[0]), float(start[1]), math.radians(float(start[2])))
        self.odom_origin = self.truth  # odom frame = start pose (like FAST-LIO)
        self.min_x = rospy.get_param('~min_x', 0.3)
        self.deadband_x = rospy.get_param('~deadband_x', 0.12)
        self.max_x = rospy.get_param('~max_x', 0.3)
        self.min_z = rospy.get_param('~min_z', 0.0)
        self.max_z = rospy.get_param('~max_z', 0.5)
        self.tau = rospy.get_param('~tau', 0.3)
        self.beams = int(rospy.get_param('~beams', 720))
        # Like the real LiDAR: nothing closer is reported
        self.range_min = rospy.get_param('~range_min', 0.45)
        self.noise = rospy.get_param('~noise', 0.01)
        self.footprint = (0.32, 0.28)  # collision box = the planning footprint (stricter than the body)
        self.body = tuple(rospy.get_param('~body', [0.25, 0.22]))  # real body half sizes for MINCLEAR
        self.min_clear = float('inf')
        self.last_clear_pub = -1e9
        self.cmd = (0.0, 0.0)
        self.cmd_time = -1e9
        self.vel = (0.0, 0.0)
        self.collided = False
        self.lock = threading.Lock()
        self.tfb = tf2_ros.TransformBroadcaster()
        self.pub_odom = rospy.Publisher('/tron/odom', Odometry, queue_size=10)
        self.pub_scan = rospy.Publisher('/tron/scan', LaserScan, queue_size=2)
        self.pub_scan_obs = rospy.Publisher('/tron/scan_obs', LaserScan, queue_size=2)  # same scan (1.6.2)
        self.pub_truth = rospy.Publisher('/tron_sim/truth', PoseStamped, queue_size=5)
        self.pub_boxes = rospy.Publisher('/tron_sim/boxes', MarkerArray, queue_size=1, latch=True)
        self.pub_ev = rospy.Publisher('/tron_sim/events', String, queue_size=10)
        rospy.Subscriber('/cmd_vel', Twist, self.on_cmd, queue_size=1)
        rospy.Subscriber('/clicked_point', PointStamped, self.on_click, queue_size=5)
        rospy.Subscriber('/tron_sim/add_box', PointStamped, self.on_add_box, queue_size=20)
        rospy.Subscriber('/tron_sim/clear_boxes', Empty, self.on_clear, queue_size=1)
        self.publish_boxes()
        rospy.Timer(rospy.Duration(0.02), self.step)
        rospy.Timer(rospy.Duration(0.1), self.scan)

    # ---- world
    def rebuild(self):
        """Recompute the collision / ray-cast grid: map walls plus every box drawn in as occupied cells."""
        g = self.walls.copy()
        for bx, by, size in self.boxes:
            x0, x1 = int((bx - size / 2 - self.ox) / self.res), int((bx + size / 2 - self.ox) / self.res)
            y0, y1 = int((by - size / 2 - self.oy) / self.res), int((by + size / 2 - self.oy) / self.res)
            g[max(0, y0) : min(self.h, y1 + 1), max(0, x0) : min(self.w, x1 + 1)] = True
        self.grid = g

    def on_click(self, m):
        """RViz "Publish Point": drop a 0.4 m box at the clicked spot (manual obstacle tests)."""
        with self.lock:
            self.boxes.append((m.point.x, m.point.y, 0.4))
            self.rebuild()
        rospy.loginfo('tron_sim: box at %.2f %.2f', m.point.x, m.point.y)
        self.pub_ev.publish(String('BOX %.2f %.2f' % (m.point.x, m.point.y)))
        self.publish_boxes()

    def on_add_box(self, m):
        """/tron_sim/add_box from test scripts: box at (x, y), size = point.z (default 0.4 m)."""
        size = m.point.z if m.point.z > 0 else 0.4
        with self.lock:
            self.boxes.append((m.point.x, m.point.y, size))
            self.rebuild()
        self.pub_ev.publish(String('BOX %.2f %.2f %.2f' % (m.point.x, m.point.y, size)))
        self.publish_boxes()

    def clearance(self, pose):
        """Gap between the real body box and the nearest occupied cell (cell half size subtracted)."""
        bx, by = self.body
        x, y, th = pose
        r = int(1.0 / self.res)
        cx, cy = int((x - self.ox) / self.res), int((y - self.oy) / self.res)
        y0, y1, x0, x1 = max(0, cy - r), min(self.h, cy + r + 1), max(0, cx - r), min(self.w, cx + r + 1)
        iy, ix = np.nonzero(self.grid[y0:y1, x0:x1])
        if not len(ix):
            return 1.0
        px = self.ox + (ix + x0 + 0.5) * self.res - x
        py = self.oy + (iy + y0 + 0.5) * self.res - y
        c, s = math.cos(th), math.sin(th)
        lx, ly = c * px + s * py, -s * px + c * py
        d = np.hypot(np.maximum(np.abs(lx) - bx, 0.0), np.maximum(np.abs(ly) - by, 0.0)) - self.res / 2
        return float(max(0.0, d.min()))

    def on_clear(self, _):
        """/tron_sim/clear_boxes: remove all boxes."""
        with self.lock:
            self.boxes = []
            self.rebuild()
        self.publish_boxes()

    def publish_boxes(self):
        """Show the boxes in RViz as orange cubes (DELETEALL first so removed boxes disappear)."""
        arr = MarkerArray()
        d = Marker()
        d.action = Marker.DELETEALL
        arr.markers.append(d)
        for i, (x, y, s) in enumerate(self.boxes):
            mk = Marker()
            mk.header.frame_id = 'map'
            mk.ns, mk.id, mk.type = 'boxes', i, Marker.CUBE
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, 0.25
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = max(s, 0.05)
            mk.scale.z = 0.5
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.9, 0.5, 0.1, 0.9
            arr.markers.append(mk)
        self.pub_boxes.publish(arr)

    # ---- robot
    def on_cmd(self, m):
        """Store the newest /cmd_vel and its time (for the watchdog in shaped())."""
        self.cmd = (m.linear.x, m.angular.z)
        self.cmd_time = rospy.get_time()

    def shaped(self):
        """The command as the real robot would execute it, after the bridge: watchdog, dead band,
        start threshold (min_x) and clamps.
        """
        x, z = self.cmd
        if rospy.get_time() - self.cmd_time > 0.3:  # bridge watchdog
            return 0.0, 0.0
        x = 0.0 if abs(x) < self.deadband_x else math.copysign(min(max(abs(x), self.min_x), self.max_x), x)
        z = 0.0 if abs(z) < 0.02 else math.copysign(min(max(abs(z), self.min_z), self.max_z), z)
        return x, z  # 1.6.3: backwards too (only tron_guard backs out; the planner has min_vel_x 0)

    def colliding(self, pose):
        """Does the planning footprint at `pose` overlap any wall/box cell? (9x7 sample points)"""
        fx, fy = self.footprint
        xs, ys = np.meshgrid(np.linspace(-fx, fx, 9), np.linspace(-fy, fy, 7))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        px = pose[0] + c * xs - s * ys
        py = pose[1] + s * xs + c * ys
        ix = ((px - self.ox) / self.res).astype(int)
        iy = ((py - self.oy) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        return bool(self.grid[iy[ok], ix[ok]].any())

    def step(self, ev):
        """20 ms physics step: first-order lag towards the shaped command (inertia, time constant tau),
        unicycle motion, stop on collision, then publish clearance events, odom->body TF, /tron/odom
        and (every 5th step) the ground truth pose.
        """
        dt = 0.02
        tx, tz = self.shaped()
        a = dt / (self.tau + dt)
        vx = self.vel[0] + a * (tx - self.vel[0])
        wz = self.vel[1] + a * (tz - self.vel[1])
        x, y, th = self.truth
        nxt = (
            x + vx * math.cos(th) * dt,
            y + vx * math.sin(th) * dt,
            math.atan2(math.sin(th + wz * dt), math.cos(th + wz * dt)),
        )
        with self.lock:
            hit = self.colliding(nxt)
        if hit:
            if not self.collided:
                rospy.logwarn('tron_sim: COLLISION at %.2f %.2f', nxt[0], nxt[1])
                self.pub_ev.publish(String('COLLISION %.2f %.2f' % (nxt[0], nxt[1])))
            self.collided = True
            vx = wz = 0.0
        else:
            self.collided = False
            self.truth = nxt
        self.vel = (vx, wz)
        now = rospy.Time.now()
        with self.lock:
            gap = self.clearance(self.truth)
        if gap < self.min_clear:
            self.min_clear = gap
        if now.to_sec() - self.last_clear_pub > 0.5:
            self.last_clear_pub = now.to_sec()
            self.pub_ev.publish(String('MINCLEAR %.3f' % self.min_clear))
        ob = compose(inverse(self.odom_origin), self.truth)
        ts = TransformStamped()
        ts.header.stamp = now
        ts.header.frame_id, ts.child_frame_id = 'odom', 'body'
        ts.transform.translation.x, ts.transform.translation.y = ob[0], ob[1]
        ts.transform.rotation.z, ts.transform.rotation.w = math.sin(ob[2] / 2), math.cos(ob[2] / 2)
        self.tfb.sendTransform(ts)
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id, o.child_frame_id = 'odom', 'body'
        o.pose.pose.position.x, o.pose.pose.position.y = ob[0], ob[1]
        o.pose.pose.orientation = ts.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = vx, wz
        self.pub_odom.publish(o)
        if int(now.to_sec() * 50) % 5 == 0:
            p = PoseStamped()
            p.header.stamp, p.header.frame_id = now, 'map'
            p.pose.position.x, p.pose.position.y = self.truth[0], self.truth[1]
            p.pose.orientation.z, p.pose.orientation.w = math.sin(self.truth[2] / 2), math.cos(
                self.truth[2] / 2
            )
            self.pub_truth.publish(p)

    def scan(self, ev):
        """Ray-cast 720 beams from the true pose through the grid (half-cell steps, up to 8 m), add noise,
        hide everything closer than range_min (like the real LiDAR), publish /tron/scan and /tron/scan_obs.
        """
        x, y, th = self.truth
        ang = -math.pi + 2 * math.pi / self.beams * np.arange(self.beams)
        steps = np.arange(0.05, 8.0, self.res / 2)
        dx = np.cos(th + ang)[:, None] * steps[None, :]
        dy = np.sin(th + ang)[:, None] * steps[None, :]
        ix = ((x + dx - self.ox) / self.res).astype(int)
        iy = ((y + dy - self.oy) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        hit = np.zeros(ix.shape, dtype=bool)
        with self.lock:
            hit[ok] = self.grid[iy[ok], ix[ok]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        r = np.where(first >= 0, steps[np.maximum(first, 0)], np.inf)
        r = r + np.random.normal(0, self.noise, r.shape) * np.isfinite(r)
        # Blind zone: a close obstacle is NOT seen (and does not hide what is behind)
        r[r < self.range_min] = np.inf
        s = LaserScan()
        s.header.stamp = rospy.Time.now()
        s.header.frame_id = 'body'
        s.angle_min = -math.pi
        s.angle_increment = 2 * math.pi / self.beams
        s.angle_max = s.angle_min + s.angle_increment * (self.beams - 1)
        s.scan_time, s.range_min, s.range_max = 0.1, self.range_min, 8.0
        s.ranges = r.astype(np.float32).tolist()
        self.pub_scan.publish(s)
        self.pub_scan_obs.publish(s)


if __name__ == '__main__':
    rospy.init_node('tron_sim')
    Sim()
    rospy.spin()
