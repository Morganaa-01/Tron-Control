#!/usr/bin/env python3
"""TRON1 navigation front end (ROS Noetic, Python 3, numpy).

* FAST-LIO /Odometry (camera_init -> body1)  ->  2D TF odom -> body  +  /tron/odom
* Livox /livox/lidar (CustomMsg)             ->  levelled obstacle LaserScan /tron/scan
                                                 (+ /tron/obstacles PointCloud2 for RViz)

The MID-360 on TRON1 is mounted upside down. This is the LimX design: their
localization code applies a fixed 180 deg roll (transform_base_pose =
diag(1,-1,-1)). FAST-LIO runs in the sensor frame, so its world is z-down.
We apply the same flip F here, so `odom` and `body` are z-up.

`body` is a yaw-only (2D) frame at the LiDAR position. Every scan is levelled
with the odometry roll/pitch, then the floor plane is fitted per scan. Only
points between --min-h and --max-h above that floor become obstacles. That
way the floor never turns into a wall, even when the robot leans a few degrees.

Two scans (1.6.2):
* /tron/scan      min_h 0.12 m - for the localizer (the maps are built from 0.15 m up)
* /tron/scan_obs  obs_min_h 0.06 m - obstacles for the guard and the costmap, so chair legs,
  chair bases and low boxes are seen. Floor noise measured 2026-12-15: residual within
  -0.02..+0.01 m (0.06 m = 3x margin).
"""

import math
import struct
import threading

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Header

# Fixed 180-degree roll: upside-down sensor frame <-> z-up robot frame (same as LimX).
F = np.diag([1.0, -1.0, -1.0])

# livox_ros_driver2/CustomPoint: uint32 offset_time, float32 x y z, uint8 reflectivity tag line (19 bytes)
LIVOX_POINT = np.dtype(
    [('t', '<u4'), ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('tag', 'u1'), ('line', 'u1')]
)


def parse_livox_custom(buf):
    """Decode a serialized livox_ros_driver2/CustomMsg without the livox package.

    Returns (stamp_secs, stamp_nsecs, Nx3 float array). Layout: Header (seq, stamp,
    frame_id), uint64 timebase, uint32 point_num, uint8 lidar_id, uint8[3] rsvd,
    CustomPoint[] points."""
    _seq, secs, nsecs, flen = struct.unpack_from('<IIII', buf, 0)
    # Skip header (16 bytes + frame_id text), timebase, point_num, lidar_id and rsvd[3].
    off = 16 + flen + 8 + 4 + 1 + 3
    n = struct.unpack_from('<I', buf, off)[0]
    pts = np.frombuffer(buf, dtype=LIVOX_POINT, count=n, offset=off + 4)
    return secs, nsecs, np.c_[pts['x'], pts['y'], pts['z']].astype(np.float64)


def quat_to_rot(x, y, z, w):
    """Unit quaternion (x, y, z, w) -> 3x3 rotation matrix."""
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def rot_z(a):
    """3x3 rotation about z by angle a (radians)."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def fit_floor(pts, prev, min_pts=150):
    """Least squares plane z = a*x + b*y + c on likely floor points.

    Returns (a, b, c, ok). Falls back to the previous plane if the fit is
    implausible (tilt over ~6 deg or height outside the expected band)."""
    r = np.hypot(pts[:, 0], pts[:, 1])
    # Floor candidates: 0.6-5 m away (outside the robot's own legs) and near the previous floor height.
    cand = pts[(r > 0.6) & (r < 5.0) & (pts[:, 2] > prev[2] - 0.35) & (pts[:, 2] < prev[2] + 0.35)]
    if len(cand) < min_pts:
        return prev[0], prev[1], prev[2], False
    a, b, c = prev
    # Two passes: a loose fit, then a tight one on the inliers of the first (rejects box tops etc.).
    for tol in (0.15, 0.06):
        res = cand[:, 2] - (a * cand[:, 0] + b * cand[:, 1] + c)
        inl = cand[np.abs(res) < tol]
        if len(inl) < min_pts:
            return prev[0], prev[1], prev[2], False
        A = np.c_[inl[:, 0], inl[:, 1], np.ones(len(inl))]
        a, b, c = np.linalg.lstsq(A, inl[:, 2], rcond=None)[0]
    # Plausibility: slope < ~6 deg, sensor 0.3-1.6 m above the floor.
    if abs(a) > 0.1 or abs(b) > 0.1 or not (-1.6 < c < -0.3):
        return prev[0], prev[1], prev[2], False
    return a, b, c, True


def beam_ranges(obs, ro, n_beams):
    """Nearest obstacle per beam (inf = nothing). obs: Nx2+ points in the body frame, ro: their ranges."""
    ranges = np.full(n_beams, np.inf, dtype=np.float32)
    if len(obs):
        inc = 2 * math.pi / n_beams
        idx = ((np.arctan2(obs[:, 1], obs[:, 0]) + math.pi) / inc).astype(int) % n_beams
        np.minimum.at(ranges, idx, np.asarray(ro, dtype=np.float32))
    return ranges


class ScanOdom:
    """ROS node: FAST-LIO odometry + raw Livox points -> 2D odometry/TF and levelled obstacle scans.

    Publishes: TF odom->body, /tron/odom, /tron/scan (localizer), /tron/scan_obs (obstacles),
    /tron/obstacles (RViz, only when someone listens), /tron/floor_height (diagnostics:
    z = sensor height above floor, orientation.w = 1 if the floor fit of this scan was good).
    """

    def __init__(self):
        """Read parameters, create publishers, subscribe to /Odometry and /livox/lidar."""
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.base_frame = rospy.get_param('~base_frame', 'body')
        self.min_h = rospy.get_param('~min_h', 0.12)  # m above floor (localization scan)
        self.obs_min_h = rospy.get_param('~obs_min_h', 0.06)  # m above floor (obstacle scan)
        self.max_h = rospy.get_param('~max_h', 1.40)  # m above floor
        self.range_min = rospy.get_param('~range_min', 0.45)  # robot body / legs
        self.range_max = rospy.get_param('~range_max', 8.0)
        self.n_beams = int(rospy.get_param('~beams', 720))
        self.floor_init = rospy.get_param('~floor_init', -0.95)  # m, sensor above floor (standing)
        self.lock = threading.Lock()
        self.tilt = np.eye(3)  # levelling rotation (roll/pitch only)
        self.plane = (0.0, 0.0, self.floor_init)
        self.prev = None  # (t, x, y, yaw) for velocity
        self.vel = (0.0, 0.0)
        self.tfb = tf2_ros.TransformBroadcaster()
        self.pub_odom = rospy.Publisher('/tron/odom', Odometry, queue_size=10)
        self.pub_scan = rospy.Publisher('/tron/scan', LaserScan, queue_size=5)
        self.pub_scan_obs = rospy.Publisher('/tron/scan_obs', LaserScan, queue_size=5)
        self.pub_obs = rospy.Publisher('/tron/obstacles', PointCloud2, queue_size=2)
        self.pub_floor = rospy.Publisher('/tron/floor_height', Odometry, queue_size=2)
        rospy.Subscriber('/Odometry', Odometry, self.on_odom, queue_size=20)
        # AnyMsg + own decoder: no livox package needed (works on the Dell for bag replays) and much
        # faster than iterating CustomPoint objects in Python.
        rospy.Subscriber('/livox/lidar', rospy.AnyMsg, self.on_lidar, queue_size=2, buff_size=2**24)
        rospy.loginfo(
            'tron_scan_odom: h %.2f..%.2f m above floor (obstacles from %.2f m), range %.2f..%.1f m',
            self.min_h,
            self.max_h,
            self.obs_min_h,
            self.range_min,
            self.range_max,
        )

    def on_odom(self, m):
        """FAST-LIO pose -> flattened 2D pose (x, y, yaw) for TF and /tron/odom.

        Roll and pitch are not thrown away: they are stored in self.tilt and used by on_lidar to
        level each scan. Velocity is estimated from successive poses (see the comment below).
        """
        q = m.pose.pose.orientation
        p = m.pose.pose.position
        # Convert the z-down FAST-LIO pose into the z-up odom frame.
        R = F @ quat_to_rot(q.x, q.y, q.z, q.w) @ F
        t = F @ np.array([p.x, p.y, p.z])
        yaw = math.atan2(R[1, 0], R[0, 0])
        with self.lock:
            # tilt = roll/pitch part only (yaw removed): rotates sensor points into the level body frame.
            self.tilt = rot_z(-yaw) @ R
        stamp = m.header.stamp
        ts = TransformStamped()
        ts.header.stamp = stamp
        ts.header.frame_id = self.odom_frame
        ts.child_frame_id = self.base_frame
        ts.transform.translation.x = t[0]
        ts.transform.translation.y = t[1]
        ts.transform.rotation.z = math.sin(yaw / 2)
        ts.transform.rotation.w = math.cos(yaw / 2)
        self.tfb.sendTransform(ts)
        # body-frame velocity by finite difference + EMA (FAST-LIO twist is not reliable here)
        now = stamp.to_sec()
        if self.prev is not None and 0.0 < now - self.prev[0] < 0.5:
            dt = now - self.prev[0]
            dx, dy = t[0] - self.prev[1], t[1] - self.prev[2]
            c, s = math.cos(yaw), math.sin(yaw)
            vx = (c * dx + s * dy) / dt
            dyaw = math.atan2(math.sin(yaw - self.prev[3]), math.cos(yaw - self.prev[3]))
            wz = dyaw / dt
            self.vel = (0.6 * self.vel[0] + 0.4 * vx, 0.6 * self.vel[1] + 0.4 * wz)
        self.prev = (now, t[0], t[1], yaw)
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = t[0]
        o.pose.pose.position.y = t[1]
        o.pose.pose.orientation = ts.transform.rotation
        o.twist.twist.linear.x = self.vel[0]
        o.twist.twist.angular.z = self.vel[1]
        self.pub_odom.publish(o)

    def on_lidar(self, msg):
        """One LiDAR frame -> two levelled LaserScans (+ optional obstacle cloud and floor height).

        Steps: drop points at the sensor itself, rotate into the levelled body frame (flip F + tilt),
        fit the floor plane, take each point's height above that floor, keep points in the height
        and range band, and squeeze them into 720 beams (nearest point per beam).
        """
        secs, nsecs, raw = parse_livox_custom(msg._buff)
        stamp = rospy.Time(secs, nsecs)
        # Drop points closer than 0.1 m (invalid / zero returns).
        raw = raw[np.einsum('ij,ij->i', raw, raw) > 0.01]
        if len(raw) == 0:
            return
        with self.lock:
            M = self.tilt @ F
        pts = raw @ M.T
        a, b, c, ok = fit_floor(pts, self.plane)
        self.plane = (a, b, c)
        # Height of every point above the fitted floor; r = horizontal distance.
        h = pts[:, 2] - (a * pts[:, 0] + b * pts[:, 1] + c)
        r = np.hypot(pts[:, 0], pts[:, 1])
        inside = (h < self.max_h) & (r > self.range_min) & (r < self.range_max)
        sel = inside & (h > self.min_h)
        obs = pts[sel]
        scan = self.make_scan(stamp, obs, r[sel])
        self.pub_scan.publish(scan)
        # Obstacle scan: same band but from obs_min_h (0.06 m) up, for the guard and costmaps.
        low = inside & (h > self.obs_min_h)
        self.pub_scan_obs.publish(self.make_scan(stamp, pts[low], r[low]))
        fl = Odometry()
        fl.header = scan.header
        fl.pose.pose.position.z = -c
        fl.pose.pose.orientation.w = 1.0 if ok else 0.0
        self.pub_floor.publish(fl)
        if self.pub_obs.get_num_connections() and len(obs):
            pc = PointCloud2()
            pc.header = scan.header
            pc.height, pc.width = 1, len(obs)
            pc.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate('xyz')]
            pc.is_bigendian = False
            pc.point_step, pc.row_step = 12, 12 * len(obs)
            pc.is_dense = True
            pc.data = obs.astype(np.float32).tobytes()
            self.pub_obs.publish(pc)

    def make_scan(self, stamp, obs, ro):
        """Build a 360-degree LaserScan in the body frame from obstacle points and their ranges."""
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.base_frame
        scan.angle_min = -math.pi
        scan.angle_increment = 2 * math.pi / self.n_beams
        scan.angle_max = scan.angle_min + scan.angle_increment * (self.n_beams - 1)
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = beam_ranges(obs, ro, self.n_beams).tolist()
        return scan


if __name__ == '__main__':
    rospy.init_node('tron_scan_odom')
    ScanOdom()
    rospy.spin()
