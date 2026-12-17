#!/usr/bin/env python3
"""Live LiDAR view without mapping: Livox CustomMsg (/livox/lidar) -> PointCloud2 (/tron_live/points).

RViz cannot draw livox_ros_driver2/CustomMsg, so this node republishes it as a plain PointCloud2
(x, y, z, intensity) in the sensor's own frame (livox_frame). It only reads the LiDAR; it records
nothing and sends nothing to the robot's motion controller.

Run on the robot:
  source ~/catkin_ws/devel_isolated/setup.bash
  python3 livox_live_view.py            # 5 Hz, merges 2 scans per message for a denser picture
RViz (on the Dell): Fixed Frame = livox_frame, add PointCloud2 topic /tron_live/points.
"""

import argparse

import numpy as np
import rospy
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import PointCloud2, PointField

FIELDS = [
    PointField('x', 0, PointField.FLOAT32, 1),
    PointField('y', 4, PointField.FLOAT32, 1),
    PointField('z', 8, PointField.FLOAT32, 1),
    PointField('intensity', 12, PointField.FLOAT32, 1),
]


def main():
    """Republish /livox/lidar as PointCloud2, merging --merge scans, only while someone subscribes."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--merge', type=int, default=2, help='scans merged into one cloud')
    parser.add_argument('--max-range', type=float, default=40.0)
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('tron_live_view')
    pub = rospy.Publisher('/tron_live/points', PointCloud2, queue_size=1)
    buffer = []

    def callback(msg):
        """One Livox frame: drop invalid / far points, buffer, publish when enough scans are merged."""
        if pub.get_num_connections() == 0:
            buffer.clear()
            return
        pts = np.array([(p.x, p.y, p.z, p.reflectivity) for p in msg.points], dtype=np.float32).reshape(-1, 4)
        if len(pts):
            r2 = (pts[:, :3] ** 2).sum(axis=1)
            pts = pts[(r2 > 0.01) & (r2 < args.max_range**2)]
        buffer.append(pts)
        if len(buffer) < args.merge:
            return
        cloud = np.concatenate(buffer) if buffer else np.zeros((0, 4), np.float32)
        buffer.clear()
        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id or 'livox_frame'
        out.height, out.width = 1, len(cloud)
        out.fields, out.is_bigendian, out.point_step = FIELDS, False, 16
        out.row_step, out.is_dense = 16 * len(cloud), True
        out.data = cloud.astype(np.float32).tobytes()
        pub.publish(out)

    rospy.Subscriber('/livox/lidar', CustomMsg, callback, queue_size=2, buff_size=2**24)
    rospy.loginfo('live view: /livox/lidar -> /tron_live/points')
    rospy.spin()


if __name__ == '__main__':
    main()
