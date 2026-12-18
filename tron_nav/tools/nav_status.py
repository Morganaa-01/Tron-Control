#!/usr/bin/env python3
"""Status + command helper for the TRON Control navigation tab (runs on the Dell).

Connects to the ROS master given by ROS_MASTER_URI (robot or local simulator).
stdout: one JSON object per line, e.g. {"type": "loc", "localized": true, "score": 0.7, ...}
        and once a second {"type": "live", ...}: what every stage of the pipeline is doing now
        (TRON Control 1.6.1 "Mi történik most?" panel).
stdin commands (one per line):
  cancel              cancel every move_base goal (robot stops planning; the bridge then sends zero)
  global              whole-map localization (/tron/global_localize)
  init X Y YAW_DEG [SIGMA_XY SIGMA_YAW_DEG]
                      initial pose (same as RViz 2D Pose Estimate); with sigmas the localizer
                      searches only +-2 sigma (TRON Control "Kezdopont": 0.15 m, 7.5 deg)
  mode normal|tight   navigation mode (1.6.3, /tron/nav_mode, latched); the answer comes as
                      {"type": "mode", "mode": ..., "ok": ..., "msg": ...}
"""

import json
import math
import sys
import threading
import time

import rosgraph
import rospy
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import Empty, String

# actionlib goal status numbers -> names (actionlib_msgs/GoalStatus).
STATUS = {
    0: 'PENDING',
    1: 'ACTIVE',
    2: 'PREEMPTED',
    3: 'SUCCEEDED',
    4: 'ABORTED',
    5: 'REJECTED',
    6: 'PREEMPTING',
    7: 'RECALLING',
    8: 'RECALLED',
    9: 'LOST',
}
lock = threading.Lock()


def out(d):
    """Write one JSON line to stdout (TRON Control reads it). The lock keeps lines from different threads whole."""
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


# ROS node name prefix -> pipeline stage key shown in the GUI live panel.
NODES = {
    'laserMapping': 'fastlio',
    'tron_scan_odom': 'scan',
    'tron_localizer': 'loc',
    'move_base': 'planner',
    'tron_guard': 'guard',
    'tron_cmd_bridge': 'bridge',
}


def path_length(points):
    """Length (m) of a polyline given as [(x, y), ...]."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


class Live:
    """Collects the newest value of every stage; summary() is the "live" JSON (no ROS needed)."""

    def __init__(self, clock=time.time):
        """All values start as "never seen" (time 0 / None)."""
        self.clock = clock
        self.pose = None  # (x, y) map, from /tron/pose
        self.pose_t = 0.0
        self.goal = None  # (x, y)
        self.goal_status = 'IDLE'
        self.plan_len = None
        self.plan_t = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.odom_t = 0.0
        self.scan_t = 0.0
        self.guard = None
        self.nodes = None  # set of running node keys, None = unknown

    def summary(self):
        """The "live" JSON: ages of odometry / scan, plan length, command, distance left, pose, nodes."""
        now = self.clock()
        d = {'type': 'live', 'goal_status': self.goal_status, 'guard': self.guard}
        d['odom_age'] = round(now - self.odom_t, 1) if self.odom_t else None
        d['scan_age'] = round(now - self.scan_t, 1) if self.scan_t else None
        d['plan_len'] = (
            round(self.plan_len, 2) if self.plan_len is not None and now - self.plan_t < 5 else None
        )
        moving = now - self.cmd_t < 1.0
        d['v'] = round(self.cmd[0], 2) if moving else 0.0
        d['w'] = round(self.cmd[1], 2) if moving else 0.0
        d['remaining'] = None
        if self.pose is not None and self.goal is not None and self.goal_status in ('ACTIVE', 'PENDING'):
            d['remaining'] = round(math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1]), 2)
        d['pose'] = [round(v, 2) for v in self.pose] if self.pose is not None else None
        d['nodes'] = sorted(self.nodes) if self.nodes is not None else None
        return d


def running_nodes(names):
    """Map ROS node names to pipeline stage keys (fastlio, scan, loc, planner, guard, bridge)."""
    found = set()
    for name in names:
        base = name.rsplit('/', 1)[-1]
        for prefix, key in NODES.items():
            if base == prefix or base.startswith(prefix + '_'):
                found.add(key)
        if base == 'tron_sim':  # simulation: odometry and scan come from tron_sim
            found.update(('fastlio', 'scan'))
    return found


def init_message(x, y, yaw_deg, sigma_xy=0.0, sigma_yaw_deg=0.0):
    """/initialpose message. Sigmas > 0 go into the covariance (the localizer narrows its search)."""
    for v in (x, y, yaw_deg, sigma_xy, sigma_yaw_deg):
        if not math.isfinite(v):
            raise ValueError('not a finite number')
    if sigma_xy < 0 or sigma_yaw_deg < 0:
        raise ValueError('negative sigma')
    yaw = math.radians(yaw_deg)
    p = PoseWithCovarianceStamped()
    p.header.frame_id = 'map'
    p.pose.pose.position.x, p.pose.pose.position.y = x, y
    p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    cov = [0.0] * 36
    # Covariance is a 6x6 matrix in row order: [0] = xx, [7] = yy, [35] = yaw-yaw.
    cov[0] = cov[7] = sigma_xy**2
    cov[35] = math.radians(sigma_yaw_deg) ** 2
    p.pose.covariance = cov
    return p


def main():
    """Subscribe to everything the GUI shows, start the 1 Hz "live" report thread, then read
    commands from stdin until TRON Control closes the pipe.

    Two kinds of output: events (loc, goal, guard, sim, mode, info) are written as soon as they
    arrive; the "live" summary is written once a second by report().
    """
    rospy.init_node('tron_control_nav_status', anonymous=True, disable_signals=True)
    last = {'goal': None}

    def on_loc(m):
        """Forward the localizer status JSON as {"type": "loc", ...}."""
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        d['type'] = 'loc'
        out(d)

    def on_status(m):
        """move_base goal status: report only when the newest goal or its status changes."""
        s = m.status_list[-1] if m.status_list else None
        key = (s.goal_id.id, s.status) if s else None
        if key != last['goal']:
            last['goal'] = key
            out(
                {
                    'type': 'goal',
                    'status': STATUS.get(s.status, str(s.status)) if s else 'IDLE',
                    'text': s.text if s else '',
                }
            )

    rospy.Subscriber('/tron/loc_status', String, on_loc, queue_size=5)
    rospy.Subscriber('/tron/guard', String, lambda m: out({'type': 'guard', 'text': m.data}), queue_size=5)
    rospy.Subscriber('/tron_sim/events', String, lambda m: out({'type': 'sim', 'text': m.data}), queue_size=5)

    def on_mode_state(m):
        """Forward tron_mode's result as {"type": "mode", ...}."""
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        d['type'] = 'mode'
        out(d)

    rospy.Subscriber('/tron/nav_mode_state', String, on_mode_state, queue_size=2)
    rospy.Subscriber('/move_base/status', GoalStatusArray, on_status, queue_size=2)
    live = Live()

    def on_goal_status(m):
        """Live panel: the newest goal status word."""
        s = m.status_list[-1] if m.status_list else None
        live.goal_status = STATUS.get(s.status, str(s.status)) if s else 'IDLE'

    def on_plan(m):
        """Live panel: global plan length."""
        live.plan_len = path_length([(p.pose.position.x, p.pose.position.y) for p in m.poses])
        live.plan_t = time.time()

    def on_cmd(m):
        """Live panel: the command that really goes to the bridge (/cmd_vel, after the guard)."""
        live.cmd = (m.linear.x, m.angular.z)
        live.cmd_t = time.time()

    def on_pose(m):
        """Live panel: localized pose."""
        live.pose = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_goal(m):
        """Live panel: current goal position."""
        live.goal = (m.pose.position.x, m.pose.position.y)

    def on_guard(m):
        """Live panel: last guard event."""
        live.guard = m.data

    def on_odom(_):
        """Live panel: odometry is alive."""
        live.odom_t = time.time()

    def on_scan(_):
        """Live panel: scan is alive (AnyMsg: no need to decode it)."""
        live.scan_t = time.time()

    rospy.Subscriber('/move_base/status', GoalStatusArray, on_goal_status, queue_size=2)
    rospy.Subscriber('/move_base/GlobalPlanner/plan', NavPath, on_plan, queue_size=1)
    rospy.Subscriber('/cmd_vel', Twist, on_cmd, queue_size=1)
    rospy.Subscriber('/tron/pose', PoseWithCovarianceStamped, on_pose, queue_size=1)
    rospy.Subscriber('/move_base/current_goal', PoseStamped, on_goal, queue_size=1)
    rospy.Subscriber('/tron/guard', String, on_guard, queue_size=5)
    rospy.Subscriber('/tron/odom', Odometry, on_odom, queue_size=1)
    rospy.Subscriber('/tron/scan', rospy.AnyMsg, on_scan, queue_size=1)

    def report():
        """Once a second: write the live summary; every 3 s also ask the ROS master which nodes run."""
        master = rosgraph.Master(rospy.get_name())
        tick = 0
        while not rospy.is_shutdown():
            if tick % 3 == 0:
                try:
                    state = master.getSystemState()
                    live.nodes = running_nodes(set(n for group in state for _, names in group for n in names))
                except Exception:
                    live.nodes = None
            out(live.summary())
            tick += 1
            time.sleep(1.0)

    threading.Thread(target=report, daemon=True).start()
    cancel = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
    glob = rospy.Publisher('/tron/global_localize', Empty, queue_size=1)
    init = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
    mode_pub = rospy.Publisher('/tron/nav_mode', String, queue_size=1, latch=True)
    out({'type': 'ready'})
    # Command loop (see the module docstring). Unknown lines are ignored.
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
        elif parts[0] == 'mode' and len(parts) == 2 and parts[1] in ('normal', 'tight'):
            if send(mode_pub, String(parts[1])):
                out({'type': 'info', 'text': 'mode %s requested' % parts[1]})
        elif parts[0] == 'init' and len(parts) in (4, 6):
            try:
                p = init_message(*[float(v) for v in parts[1:]])
            except ValueError:
                out({'type': 'info', 'text': 'bad init command: ' + line.strip()})
                continue
            p.header.stamp = rospy.Time.now()
            if send(init, p):
                out({'type': 'info', 'text': 'initial pose sent (%s)' % ' '.join(parts[1:])})


if __name__ == '__main__':
    main()
