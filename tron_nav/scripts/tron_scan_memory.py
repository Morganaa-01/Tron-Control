#!/usr/bin/env python3
"""Obstacle scan for the costmap with a memory of the LiDAR blind zone (1.6.2).

The MID-360 reports nothing closer than ~0.45 m. When the robot drives up to a chair leg or
passes it, the leg VANISHES from the scan - and the costmap even clears it (an empty beam is
ray-traced as free). On 2026-12-15 the robot avoided a chair slowly and touched a chair leg with
its wheel exactly like that.

This node subscribes to an obstacle scan (~in, default /tron/scan_obs), keeps obstacle points
seen near the robot in the odom frame and publishes /tron/scan_nav: the live scan plus every
remembered point that is now inside the blind zone, at its real (short) range. The costmap
uses /tron/scan_nav, so a leg next to the wheel stays an obstacle.

Memory rules (pure functions, tested without ROS):
* points closer than ~near~ (1.2 m) are remembered with their time;
* a remembered point outside the blind zone expires after ~memory_s~ (the live scan shows it);
* a remembered point inside the blind zone is kept up to ~blind_keep_s~ (it cannot be checked;
  1.7.0: 5 s instead of 30 s, Morgana 2026-12-18: the robot stood too long after people left);
* a remembered point inside the robot's own footprint is dropped: the robot stands there, so it
  is gone (a person who stepped away, odometry slip). Otherwise the planner would be stuck;
* 1.7.0: a remembered point that the LiDAR can still see (range >= ~lidar_min~ + 2 cm), but whose
  live beam now reaches clearly past it, is dropped: it has gone away. On the real campus run of
  2026-12-18 people stepped close to the robot and walked off; their points stayed "in the blind
  zone" for 30 s and the robot stood still or could not turn.
"""

import math

import numpy as np

try:
    import rospy
    import tf2_ros
    from sensor_msgs.msg import LaserScan
except ImportError:  # unit tests without ROS
    rospy = None


def to_body(mem_xy, pose):
    """Odom-frame points -> body frame of pose (x, y, yaw)."""
    x, y, th = pose
    dx, dy = mem_xy[:, 0] - x, mem_xy[:, 1] - y
    c, s = math.cos(th), math.sin(th)
    return np.c_[c * dx + s * dy, -s * dx + c * dy]


def to_odom(pts, pose):
    """Body-frame points -> odom frame, using the robot pose (x, y, yaw) in odom."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]]


def inside_footprint(b, footprint):
    """Mask of body-frame points inside the box |x| < fx, |y| < fy (half sizes, m)."""
    fx, fy = footprint
    return (np.abs(b[:, 0]) < fx) & (np.abs(b[:, 1]) < fy)


def seen_free(b, scan, lidar_min=0.45, slack=0.15):
    """Mask of body-frame points that the live scan shows as gone (1.7.0).

    scan = (ranges, angle_min, angle_increment) of the live obstacle scan, or None (then nothing is
    cleared). A point counts as gone when it is far enough for the LiDAR to see it (>= lidar_min +
    2 cm) and the live beam in its direction has no return (inf / NaN) or a return more than `slack`
    behind the point. Points closer than that cannot be checked and are never cleared here.
    """
    if scan is None or not len(b):
        return np.zeros(len(b), dtype=bool)
    ranges, angle_min, inc = scan
    beams = np.asarray(ranges, dtype=np.float64)
    if not len(beams):
        return np.zeros(len(b), dtype=bool)
    r = np.hypot(b[:, 0], b[:, 1])
    idx = np.round((np.arctan2(b[:, 1], b[:, 0]) - angle_min) / inc).astype(int) % len(beams)
    live = beams[idx]
    # A beam shorter than lidar_min is "no reading", like inf.
    no_return = ~np.isfinite(live) | (live < lidar_min)
    return (r >= lidar_min + 0.02) & (no_return | (live > r + slack))


def update_memory(
    mem,
    scan_pts,
    pose,
    now,
    blind,
    near=1.2,
    memory_s=10.0,
    blind_keep_s=30.0,
    cap=4000,
    footprint=(0.20, 0.15),
    scan=None,
    lidar_min=0.45,
):
    """mem: Nx3 (x, y odom, time). scan_pts: Mx2 live obstacle points (body). Returns the new memory.

    scan (optional) = (ranges, angle_min, angle_increment) of the same live scan, used to drop
    remembered points that the LiDAR now sees as gone (see seen_free).
    """
    if len(mem):
        b = to_body(mem[:, :2], pose)
        in_blind = np.hypot(b[:, 0], b[:, 1]) < blind
        age = now - mem[:, 2]
        # Apply the memory rules from the module docstring.
        keep = np.where(in_blind, age < blind_keep_s, age < memory_s) & ~inside_footprint(b, footprint)
        mem = mem[keep & ~seen_free(b, scan, lidar_min)]
    if len(scan_pts):
        # Remember the near live points, stamped with the current time.
        close = scan_pts[np.hypot(scan_pts[:, 0], scan_pts[:, 1]) < near]
        if len(close):
            mem = (
                np.vstack([mem, np.c_[to_odom(close, pose), np.full(len(close), now)]])
                if len(mem)
                else np.c_[to_odom(close, pose), np.full(len(close), now)]
            )
    # Bound the memory size; the newest points are at the end, so the oldest are dropped.
    if len(mem) > cap:
        mem = mem[-cap:]
    return mem if len(mem) else np.zeros((0, 3))


def blind_points(mem, pose, blind):
    """Remembered points now inside the blind zone, in the body frame."""
    if not len(mem):
        return np.zeros((0, 2))
    b = to_body(mem[:, :2], pose)
    return b[np.hypot(b[:, 0], b[:, 1]) < blind]


def merge_ranges(ranges, angle_min, inc, pts):
    """Put points (body frame) into a copy of the beam ranges (nearest wins)."""
    out = np.array(ranges, dtype=np.float32)
    if len(pts):
        n = len(out)
        # Beam index of each point; np.minimum.at handles several points in the same beam.
        idx = np.round((np.arctan2(pts[:, 1], pts[:, 0]) - angle_min) / inc).astype(int) % n
        np.minimum.at(out, idx, np.hypot(pts[:, 0], pts[:, 1]).astype(np.float32))
    return out


class ScanMemory:
    """ROS node: /tron/scan_obs in -> /tron/scan_nav out (live scan + remembered blind-zone points)."""

    def __init__(self):
        """Read parameters, set up TF and the scan subscriber / publisher."""
        self.blind = rospy.get_param('~blind_range', 0.50)
        self.memory_s = rospy.get_param('~memory_s', 10.0)
        self.blind_keep_s = rospy.get_param('~blind_keep_s', 5.0)  # 1.7.0: was 30 s (Morgana: 5 s)
        # Surely inside the body, half sizes
        self.footprint = tuple(rospy.get_param('~footprint', [0.20, 0.15]))
        # Closest range the LiDAR reports (scan_odom range_min); closer points cannot be re-checked.
        self.lidar_min = rospy.get_param('~lidar_min', 0.45)
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.mem = np.zeros((0, 3))
        self.tf_buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buf)
        self.pub = rospy.Publisher('/tron/scan_nav', LaserScan, queue_size=2)
        rospy.Subscriber(rospy.get_param('~in', '/tron/scan_obs'), LaserScan, self.on_scan, queue_size=1)

    def pose(self, stamp):
        """Robot pose (x, y, yaw) in odom at the scan time; falls back to the latest pose; None if TF has none."""
        for st in (stamp, rospy.Time(0)):
            try:
                t = self.tf_buf.lookup_transform(self.odom_frame, 'body', st, rospy.Duration(0.05))
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                continue
            q = t.transform.rotation
            return (
                t.transform.translation.x,
                t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
            )
        return None

    def on_scan(self, m):
        """For every incoming scan publish one outgoing scan with the same beams.

        Without a pose the scan is passed through unchanged (no memory possible). With a pose the
        memory is updated and every remembered blind-zone point is written into its beam, if it is
        closer than what the live beam reports.
        """
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r)
        pts = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]
        pose = self.pose(m.header.stamp)
        out = LaserScan()
        out.header = m.header
        out.angle_min, out.angle_max, out.angle_increment = m.angle_min, m.angle_max, m.angle_increment
        out.time_increment, out.scan_time = m.time_increment, m.scan_time
        out.range_min, out.range_max = 0.0, m.range_max  # short remembered ranges must pass
        if pose is None:
            out.ranges = list(m.ranges)
        else:
            self.mem = update_memory(
                self.mem,
                pts,
                pose,
                rospy.get_time(),
                self.blind,
                memory_s=self.memory_s,
                blind_keep_s=self.blind_keep_s,
                footprint=self.footprint,
                scan=(m.ranges, m.angle_min, m.angle_increment),
                lidar_min=self.lidar_min,
            )
            out.ranges = merge_ranges(
                m.ranges, m.angle_min, m.angle_increment, blind_points(self.mem, pose, self.blind)
            ).tolist()
        self.pub.publish(out)


if __name__ == '__main__':
    rospy.init_node('tron_scan_memory')
    ScanMemory()
    rospy.spin()
