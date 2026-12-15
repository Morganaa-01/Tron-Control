#!/usr/bin/env python3
"""One automatic A->B test in tron_sim (run while tron_sim.launch is up).

usage: sim_scenario.py --start X Y YAW_DEG --goal X Y [--box X Y DELAY_S] [--timeout 120]

1. sends a slightly wrong /initialpose (+0.15 m, +0.10 m, +5 deg) like a human click,
2. waits for the localizer and checks its pose against the simulator truth,
3. sends the goal to move_base; optionally drops a box on the way after DELAY_S,
4. prints a JSON report (result, time, path length, collisions, localization error).
"""
import argparse
import json
import math
import sys
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String

state = {'truth': None, 'loc': None, 'events': [], 'path': 0.0, 'last': None, 'loc_err_max': 0.0}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_truth(m):
    p = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
    if state['last'] is not None:
        state['path'] += math.hypot(p[0] - state['last'][0], p[1] - state['last'][1])
    state['last'] = state['truth'] = p


def on_loc(m):
    d = json.loads(m.data)
    state['loc'] = d
    if d.get('localized') and d.get('pose') and state['truth']:
        e = math.hypot(d['pose'][0] - state['truth'][0], d['pose'][1] - state['truth'][1])
        state['loc_err_max'] = max(state['loc_err_max'], e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--start', type=float, nargs=3, required=True)
    ap.add_argument('--goal', type=float, nargs=2, required=True)
    ap.add_argument('--box', type=float, nargs=3, default=None)
    ap.add_argument('--box-ahead', type=float, nargs=2, default=None, metavar=('DIST', 'DELAY_S'),
                    help='drop a box DIST m in front of the robot after DELAY_S (a chair pushed in)')
    ap.add_argument('--timeout', type=float, default=120)
    ap.add_argument('--name', default='case')
    a = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('sim_scenario')
    rospy.Subscriber('/tron_sim/truth', PoseStamped, on_truth)
    rospy.Subscriber('/tron/loc_status', String, on_loc)
    rospy.Subscriber('/tron_sim/events', String, lambda m: state['events'].append(m.data))
    pub_init = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
    pub_box = rospy.Publisher('/tron_sim/add_box', PointStamped, queue_size=1, latch=True)
    report = {'name': a.name, 'start': a.start, 'goal': a.goal, 'box': a.box}
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    if not client.wait_for_server(rospy.Duration(30)):
        report['result'] = 'move_base not up'
        print(json.dumps(report))
        return 2
    time.sleep(2.0)
    ip = PoseWithCovarianceStamped()
    ip.header.frame_id, ip.header.stamp = 'map', rospy.Time.now()
    yaw = math.radians(a.start[2] + 5)
    ip.pose.pose.position.x, ip.pose.pose.position.y = a.start[0] + 0.15, a.start[1] + 0.10
    ip.pose.pose.orientation.z, ip.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    pub_init.publish(ip)
    t0 = time.time()
    while time.time() - t0 < 20 and not (state['loc'] and state['loc'].get('localized')):
        time.sleep(0.2)
    if not (state['loc'] and state['loc'].get('localized')):
        report['result'] = 'not localized: %s' % (state['loc'] or {}).get('msg')
        print(json.dumps(report))
        return 1
    time.sleep(1.0)
    lp, tr = state['loc'].get('pose'), state['truth']
    report['init_error_m'] = round(math.hypot(lp[0] - tr[0], lp[1] - tr[1]), 3)
    report['init_error_deg'] = round(abs((lp[2] - math.degrees(tr[2]) + 180) % 360 - 180), 1)
    state['loc_err_max'] = 0.0
    g = MoveBaseGoal()
    g.target_pose.header.frame_id, g.target_pose.header.stamp = 'map', rospy.Time.now()
    g.target_pose.pose.position.x, g.target_pose.pose.position.y = a.goal
    g.target_pose.pose.orientation.w = 1.0
    state['path'] = 0.0
    t_start = time.time()
    client.send_goal(g)
    box_sent = a.box is None
    ahead_sent = a.box_ahead is None
    while not rospy.is_shutdown():
        st = client.get_state()
        if st not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
            break
        if not box_sent and time.time() - t_start > a.box[2]:
            b = PointStamped()
            b.header.frame_id = 'map'
            b.point.x, b.point.y = a.box[0], a.box[1]
            pub_box.publish(b)
            box_sent = True
        if not ahead_sent and time.time() - t_start > a.box_ahead[1] and state['truth']:
            x, y, th = state['truth']
            b = PointStamped()
            b.header.frame_id = 'map'
            b.point.x, b.point.y = x + a.box_ahead[0] * math.cos(th), y + a.box_ahead[0] * math.sin(th)
            pub_box.publish(b)
            ahead_sent = True
            report['box_ahead_at'] = [round(b.point.x, 2), round(b.point.y, 2)]
        if time.time() - t_start > a.timeout:
            client.cancel_goal()
            report['timeout'] = True
            break
        time.sleep(0.1)
    st = client.get_state()
    tr = state['truth']
    report.update({
        'result': {GoalStatus.SUCCEEDED: 'SUCCEEDED', GoalStatus.ABORTED: 'ABORTED',
                   GoalStatus.PREEMPTED: 'CANCELLED'}.get(st, str(st)),
        'time_s': round(time.time() - t_start, 1),
        'path_m': round(state['path'], 2),
        'final_dist_to_goal_m': round(math.hypot(tr[0] - a.goal[0], tr[1] - a.goal[1]), 2),
        'collisions': [e for e in state['events'] if e.startswith('COLLISION')],
        'loc_error_max_m': round(state['loc_err_max'], 3),
    })
    print(json.dumps(report))
    return 0 if report['result'] == 'SUCCEEDED' and not report['collisions'] else 1


if __name__ == '__main__':
    sys.exit(main())
