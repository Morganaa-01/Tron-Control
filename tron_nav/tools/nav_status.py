#!/usr/bin/env python3
"""Status + command helper for the TRON Control navigation tab (runs on the Dell).

Connects to the ROS master given by ROS_MASTER_URI (robot or local simulator).
stdout: one JSON object per line, e.g. {"type": "loc", "localized": true, "score": 0.7, ...}
stdin commands (one per line):
  cancel              cancel every move_base goal (robot stops planning; the bridge then sends zero)
  global              whole-map localization (/tron/global_localize)
  init X Y YAW_DEG    initial pose (same as RViz 2D Pose Estimate)
"""
import json
import math
import sys
import threading

import rospy
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Empty, String

STATUS = {0: 'PENDING', 1: 'ACTIVE', 2: 'PREEMPTED', 3: 'SUCCEEDED', 4: 'ABORTED',
          5: 'REJECTED', 6: 'PREEMPTING', 7: 'RECALLING', 8: 'RECALLED', 9: 'LOST'}
lock = threading.Lock()


def out(d):
    with lock:
        sys.stdout.write(json.dumps(d) + '\n')
        sys.stdout.flush()


def send(pub, msg, wait=3.0):
    """Publish once the subscriber is connected: a message sent before that is silently lost."""
    end = rospy.get_time() + wait
    while pub.get_num_connections() == 0 and rospy.get_time() < end:
        rospy.sleep(0.05)
    if pub.get_num_connections() == 0:
        out({'type': 'info', 'text': 'no subscriber on ' + pub.resolved_name + ' (is navigation running?)'})
        return False
    pub.publish(msg)
    return True


def main():
    rospy.init_node('tron_control_nav_status', anonymous=True, disable_signals=True)
    last = {'goal': None}

    def on_loc(m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        d['type'] = 'loc'
        out(d)

    def on_status(m):
        s = m.status_list[-1] if m.status_list else None
        key = (s.goal_id.id, s.status) if s else None
        if key != last['goal']:
            last['goal'] = key
            out({'type': 'goal', 'status': STATUS.get(s.status, str(s.status)) if s else 'IDLE',
                 'text': s.text if s else ''})

    rospy.Subscriber('/tron/loc_status', String, on_loc, queue_size=5)
    rospy.Subscriber('/tron/guard', String, lambda m: out({'type': 'guard', 'text': m.data}), queue_size=5)
    rospy.Subscriber('/tron_sim/events', String, lambda m: out({'type': 'sim', 'text': m.data}), queue_size=5)
    rospy.Subscriber('/move_base/status', GoalStatusArray, on_status, queue_size=2)
    cancel = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
    glob = rospy.Publisher('/tron/global_localize', Empty, queue_size=1)
    init = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
    out({'type': 'ready'})
    for line in sys.stdin:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'cancel':
            if send(cancel, GoalID()):
                out({'type': 'info', 'text': 'cancel sent'})
        elif parts[0] == 'global':
            if send(glob, Empty()):
                out({'type': 'info', 'text': 'global localization requested'})
        elif parts[0] == 'init' and len(parts) == 4:
            x, y, yaw = float(parts[1]), float(parts[2]), math.radians(float(parts[3]))
            p = PoseWithCovarianceStamped()
            p.header.frame_id, p.header.stamp = 'map', rospy.Time.now()
            p.pose.pose.position.x, p.pose.pose.position.y = x, y
            p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            if send(init, p):
                out({'type': 'info', 'text': 'initial pose sent'})


if __name__ == '__main__':
    main()
