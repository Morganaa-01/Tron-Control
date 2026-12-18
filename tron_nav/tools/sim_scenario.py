#!/usr/bin/env python3
"""One automatic A->B test in tron_sim (run while tron_sim.launch is up).

usage: sim_scenario.py --start X Y YAW_DEG --goal X Y [--box X Y DELAY_S] [--timeout 120]
       [--mode normal|tight] [--boxes X Y SIZE [X Y SIZE ...]]   (1.6.3: mode switch, fixed obstacles)

1. sends a slightly wrong /initialpose (+0.15 m, +0.10 m, +5 deg) like a human click,
2. waits for the localizer and checks its pose against the simulator truth,
3. sends the goal to move_base; optionally drops a box / a chair (4 legs, 3 cm) / a person on
   the way after DELAY_S,
4. prints a JSON report (result, time, path length, collisions, localization error,
   min_clearance_m = smallest gap between the real body and any obstacle, 1.6.2).

Pass: no collision, min clearance >= --min-clear (0.10 m), and SUCCEEDED unless --may-stop
(cases where stopping in front of the obstacle is the right answer).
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
from std_msgs.msg import Empty, String

# Shared state, filled by the ROS callbacks below and read by main().
state = {
    'truth': None,
    'loc': None,
    'events': [],
    'path': 0.0,
    'last': None,
    'loc_err_max': 0.0,
    'minclear': None,
    'mode': None,
    'backouts': 0,
    'guard_stops': 0,
}


def on_guard(m):
    """Count guard back-outs and STOP events for the report."""
    if m.data.startswith('BACK OUT') and not m.data.startswith('BACK OUT stopped'):
        state['backouts'] += 1
    elif m.data.startswith('STOP'):
        state['guard_stops'] += 1


def on_mode(m):
    """Remember the latest tron_mode result (used to confirm --mode)."""
    try:
        state['mode'] = json.loads(m.data)
    except ValueError:
        pass


def on_event(m):
    """Simulator events: keep the latest MINCLEAR value, collect everything else (COLLISION, BOX)."""
    if m.data.startswith('MINCLEAR'):
        state['minclear'] = float(m.data.split()[1])
    else:
        state['events'].append(m.data)


def chair_legs(x, y, yaw, size=0.45, leg=0.03):
    """Four thin legs of a chair centred at x, y."""
    c, s, h = math.cos(yaw), math.sin(yaw), size / 2 - leg / 2
    return [
        (x + c * dx - s * dy, y + s * dx + c * dy, leg) for dx, dy in ((h, h), (h, -h), (-h, h), (-h, -h))
    ]


def yaw_of(q):
    """Yaw angle (rad) of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_truth(m):
    """Simulator ground truth: add up the driven path length."""
    p = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
    if state['last'] is not None:
        state['path'] += math.hypot(p[0] - state['last'][0], p[1] - state['last'][1])
    state['last'] = state['truth'] = p


def on_loc(m):
    """Localizer status: track the largest error between the localized pose and the truth."""
    d = json.loads(m.data)
    state['loc'] = d
    if d.get('localized') and d.get('pose') and state['truth']:
        e = math.hypot(d['pose'][0] - state['truth'][0], d['pose'][1] - state['truth'][1])
        state['loc_err_max'] = max(state['loc_err_max'], e)


def main():
    """Run one test case (steps 1-4 of the module docstring) and print the JSON report.
    Exit code: 0 = pass, 1 = fail, 2 = setup problem.
    """
    ap = argparse.ArgumentParser()
    ap.add_argument('--start', type=float, nargs=3, required=True)
    ap.add_argument('--goal', type=float, nargs=2, required=True)
    ap.add_argument('--box', type=float, nargs=3, default=None)
    ap.add_argument(
        '--box-ahead',
        type=float,
        nargs=2,
        default=None,
        metavar=('DIST', 'DELAY_S'),
        help='drop a box DIST m in front of the robot after DELAY_S (a chair pushed in)',
    )
    ap.add_argument('--box-size', type=float, default=0.4)
    ap.add_argument('--chair', type=float, nargs=3, default=None, metavar=('X', 'Y', 'DELAY_S'))
    ap.add_argument('--chair-ahead', type=float, nargs=2, default=None, metavar=('DIST', 'DELAY_S'))
    ap.add_argument(
        '--mode', choices=('normal', 'tight'), default=None, help='switch the navigation mode first'
    )
    ap.add_argument(
        '--boxes',
        type=float,
        nargs='+',
        default=None,
        metavar='X Y SIZE',
        help='fixed obstacles placed before the goal: triples x y size (map frame)',
    )
    ap.add_argument(
        '--then-goal',
        type=float,
        nargs=2,
        default=None,
        metavar=('X', 'Y'),
        help='after the first goal ends, send this one; the report is about it (niche: drive in, then out)',
    )
    ap.add_argument(
        '--person-visit',
        type=float,
        nargs=3,
        default=None,
        metavar=('DIST', 'DELAY_S', 'HOLD_S'),
        help='1.7.0: a "person" (box) steps DIST m in front of the robot after DELAY_S and walks away '
        'HOLD_S later (all boxes are cleared); the report gives restart_s = time until the robot drove '
        '0.3 m after that',
    )
    ap.add_argument(
        '--max-restart', type=float, default=None, help='fail if restart_s (see --person-visit) is longer'
    )
    ap.add_argument('--min-clear', type=float, default=0.10)
    ap.add_argument('--may-stop', action='store_true', help='ABORTED is fine (no way past)')
    ap.add_argument('--timeout', type=float, default=120)
    ap.add_argument('--name', default='case')
    a = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('sim_scenario')
    rospy.Subscriber('/tron_sim/truth', PoseStamped, on_truth)
    rospy.Subscriber('/tron/loc_status', String, on_loc)
    rospy.Subscriber('/tron_sim/events', String, on_event)
    rospy.Subscriber('/tron/guard', String, on_guard)
    rospy.Subscriber('/tron/nav_mode_state', String, on_mode)
    pub_mode = rospy.Publisher('/tron/nav_mode', String, queue_size=1, latch=True)
    pub_init = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
    pub_box = rospy.Publisher('/tron_sim/add_box', PointStamped, queue_size=10)

    def drop(x, y, size):
        """Ask tron_sim to add a box (x, y, size) in the map frame."""
        b = PointStamped()
        b.header.frame_id = 'map'
        b.point.x, b.point.y, b.point.z = x, y, size
        pub_box.publish(b)
        time.sleep(0.05)

    report = {
        'name': a.name,
        'start': a.start,
        'goal': a.goal,
        'box': a.box,
        'mode': a.mode or 'normal',
        'boxes': a.boxes,
    }
    if a.boxes is not None and len(a.boxes) % 3:
        report['result'] = 'bad --boxes (need x y size triples)'
        print(json.dumps(report))
        return 2
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    if not client.wait_for_server(rospy.Duration(30)):
        report['result'] = 'move_base not up'
        print(json.dumps(report))
        return 2
    time.sleep(2.0)
    # Step 1: a slightly wrong initial pose, like a human click in RViz.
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
    # Step 2: how far is the localizer from the truth after the start?
    lp, tr = state['loc'].get('pose'), state['truth']
    report['init_error_m'] = round(math.hypot(lp[0] - tr[0], lp[1] - tr[1]), 3)
    report['init_error_deg'] = round(abs((lp[2] - math.degrees(tr[2]) + 180) % 360 - 180), 1)
    state['loc_err_max'] = 0.0
    if a.mode:
        pub_mode.publish(String(a.mode))
        t0 = time.time()
        while time.time() - t0 < 20 and not (
            state['mode'] and state['mode'].get('mode') == a.mode and state['mode'].get('ok')
        ):
            time.sleep(0.2)
        if not (state['mode'] and state['mode'].get('mode') == a.mode and state['mode'].get('ok')):
            report['result'] = 'mode %s not confirmed: %s' % (a.mode, state['mode'])
            print(json.dumps(report))
            return 1
    # Fixed obstacles (--boxes) go in before the goal.
    for i in range(0, len(a.boxes or []), 3):
        drop(*a.boxes[i : i + 3])
    if a.boxes:
        time.sleep(1.5)  # let the costmaps see them

    def goal_msg(xy):
        """move_base goal at map (x, y), heading 0 (the goal heading is not checked)."""
        g = MoveBaseGoal()
        g.target_pose.header.frame_id, g.target_pose.header.stamp = 'map', rospy.Time.now()
        g.target_pose.pose.position.x, g.target_pose.pose.position.y = xy
        g.target_pose.pose.orientation.w = 1.0
        return g

    # --then-goal: drive the first goal (into a niche), then report only on the second one (out).
    if a.then_goal:
        client.send_goal(goal_msg(a.goal))
        client.wait_for_result(rospy.Duration(a.timeout))
        report['first_goal'] = {GoalStatus.SUCCEEDED: 'SUCCEEDED', GoalStatus.ABORTED: 'ABORTED'}.get(
            client.get_state(), str(client.get_state())
        )
        if client.get_state() == GoalStatus.ACTIVE:
            client.cancel_goal()
        time.sleep(2.0)
        a.goal = a.then_goal
        report['goal'] = a.goal
    state['path'] = 0.0
    t_start = time.time()
    client.send_goal(goal_msg(a.goal))
    # Step 3: drive, and drop the timed obstacles (box / chair / "ahead" variants) once each.
    box_sent = a.box is None
    ahead_sent = a.box_ahead is None
    chair_sent = a.chair is None
    chair_ahead_sent = a.chair_ahead is None
    visit_state = None if a.person_visit is None else 'wait'  # wait -> standing -> gone -> moved
    visit_t = visit_xy = None
    pub_clear = rospy.Publisher('/tron_sim/clear_boxes', Empty, queue_size=1)
    while not rospy.is_shutdown():
        st = client.get_state()
        if st not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
            break
        if not box_sent and time.time() - t_start > a.box[2]:
            drop(a.box[0], a.box[1], a.box_size)
            box_sent = True
        if not chair_sent and time.time() - t_start > a.chair[2]:
            for leg in chair_legs(a.chair[0], a.chair[1], 0.0):
                drop(*leg)
            chair_sent = True
        if not ahead_sent and time.time() - t_start > a.box_ahead[1] and state['truth']:
            x, y, th = state['truth']
            bx, by = x + a.box_ahead[0] * math.cos(th), y + a.box_ahead[0] * math.sin(th)
            drop(bx, by, a.box_size)
            ahead_sent = True
            report['box_ahead_at'] = [round(bx, 2), round(by, 2)]
        if not chair_ahead_sent and time.time() - t_start > a.chair_ahead[1] and state['truth']:
            x, y, th = state['truth']
            cx, cy = x + a.chair_ahead[0] * math.cos(th), y + a.chair_ahead[0] * math.sin(th)
            for leg in chair_legs(cx, cy, th):
                drop(*leg)
            chair_ahead_sent = True
            report['chair_ahead_at'] = [round(cx, 2), round(cy, 2)]
        if visit_state == 'wait' and time.time() - t_start > a.person_visit[1] and state['truth']:
            x, y, th = state['truth']
            px, py = x + a.person_visit[0] * math.cos(th), y + a.person_visit[0] * math.sin(th)
            drop(px, py, 0.35)
            report['person_at'] = [round(px, 2), round(py, 2)]
            visit_state, visit_t = 'standing', time.time()
        elif visit_state == 'standing' and time.time() - visit_t > a.person_visit[2]:
            pub_clear.publish(Empty())
            visit_state, visit_t, visit_xy = 'gone', time.time(), state['truth'][:2]
        elif visit_state == 'gone' and math.hypot(
            state['truth'][0] - visit_xy[0], state['truth'][1] - visit_xy[1]
        ) > 0.3:
            report['restart_s'] = round(time.time() - visit_t, 1)
            visit_state = 'moved'
        if time.time() - t_start > a.timeout:
            client.cancel_goal()
            report['timeout'] = True
            break
        time.sleep(0.1)
    st = client.get_state()
    tr = state['truth']
    report.update(
        {
            'result': {
                GoalStatus.SUCCEEDED: 'SUCCEEDED',
                GoalStatus.ABORTED: 'ABORTED',
                GoalStatus.PREEMPTED: 'CANCELLED',
            }.get(st, str(st)),
            'time_s': round(time.time() - t_start, 1),
            'path_m': round(state['path'], 2),
            'final_dist_to_goal_m': round(math.hypot(tr[0] - a.goal[0], tr[1] - a.goal[1]), 2),
            'collisions': [e for e in state['events'] if e.startswith('COLLISION')],
            'loc_error_max_m': round(state['loc_err_max'], 3),
            'min_clearance_m': state['minclear'],
            'backouts': state['backouts'],
            'guard_stops': state['guard_stops'],
        }
    )
    # Step 4: pass/fail rule (see the module docstring).
    ok_result = report['result'] == 'SUCCEEDED' or (
        a.may_stop and report['result'] in ('ABORTED', 'CANCELLED')
    )
    report['pass'] = bool(
        ok_result
        and not report['collisions']
        and state['minclear'] is not None
        and state['minclear'] >= a.min_clear
        and (a.max_restart is None or report.get('restart_s', 1e9) <= a.max_restart)
    )
    print(json.dumps(report))
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
