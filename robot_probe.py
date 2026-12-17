#!/usr/bin/env python3
"""Read-only survey of the real TRON1 before porting the Campus navigation.

It never publishes, never calls a ROS service, never sets a parameter and never starts or
stops anything on the robot. It only reads: system facts over SSH, the ROS graph through the
master's read API, and a few seconds of the topics it finds (a subscriber registers itself with
the master, which is the only trace it leaves).

usage (on the Dell):
  python3 robot_probe.py                 # robot IP from TRON Control's settings, else 10.192.1.3
  python3 robot_probe.py --ip 10.192.1.3
  python3 robot_probe.py --local http://127.0.0.1:11321   # dry run against the Gazebo simulation
The report is printed and saved next to this file as robot_probe_<date>.txt.
"""

import argparse
import datetime
import json
import os
import shlex
import subprocess
import sys
from pathlib import Path

KEY = Path.home() / '.ssh/tron_control_ed25519'
SETUP = '/home/guest/catkin_ws/devel_isolated/setup.bash'

# Runs on the robot (or locally for the dry run). Python 3.8, standard library + rospy.
CORE = r'''
import os, re, sys, time, json, socket, subprocess, xmlrpc.client
SAMPLE = float(os.environ.get('PROBE_SECONDS', '5'))
out = []
def say(*a): out.append(' '.join(str(x) for x in a))
def sh(cmd):
    try:
        return subprocess.run(['bash', '-c', cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, timeout=20).stdout.strip()
    except Exception as e:
        return 'n/a (%s)' % e

if os.environ.get('PROBE_SYSTEM') == '1':
    say('== System ==')
    for label, cmd in [
        ('host', 'hostname; uname -srm; uptime -p'),
        ('os', '. /etc/os-release 2>/dev/null; echo $PRETTY_NAME'),
        ('ros', 'echo ROS_DISTRO=$ROS_DISTRO; ls /opt/ros 2>/dev/null'),
        ('disk', 'df -h / ~ 2>/dev/null | tail -n +2'),
        ('memory', 'free -m | head -2'),
        ('addresses', 'hostname -I'),
        ('listening ports (ROS masters, robot SDK)', 'ss -ltnp 2>/dev/null | awk \'NR>1{print $4, $6}\' | sort -u | head -40'),
        ('robot and ROS processes', 'ps -eo pid,etime,args --sort=start_time | grep -iE "ros|limx|tron|livox|lio|robot|motion|control|loco" | grep -vE "grep|PROBE" | cut -c1-200 | head -60'),
        ('services', 'systemctl list-units --type=service --no-pager --no-legend 2>/dev/null | grep -iE "ros|limx|tron|robot|lidar|motion" | cut -c1-150'),
        ('workspaces', 'ls -d ~/*_ws ~/catkin_ws/src/* /opt/limx* ~/limx* 2>/dev/null'),
        ('LimX / TRON software', 'ls -d /opt/*limx* /opt/*tron* ~/*limx* ~/*tron* 2>/dev/null; pip3 list 2>/dev/null | grep -iE "limx|tron"'),
        ('localization launch files', 'find ~/catkin_ws/src -maxdepth 6 -name "*.launch" 2>/dev/null | grep -iE "local|loc|map|nav|lio" | head -40'),
        ('saved maps on the robot', 'find ~ -maxdepth 6 \\( -name "*.pcd" -o -name "*.pgm" -o -name "*.yaml" \\) -path "*map*" -size +1k 2>/dev/null | head -40'),
    ]:
        say('--', label); say(sh(cmd) or '(none)')

master_uri = os.environ['ROS_MASTER_URI']
say('== ROS graph at', master_uri, '==')
master = xmlrpc.client.ServerProxy(master_uri)
try:
    code, msg, state = master.getSystemState('/tron_probe')
    code, msg, types = master.getTopicTypes('/tron_probe')
except Exception as e:
    say('master unreachable:', e); print('\n'.join(out)); sys.exit(0)
types = dict(types)
pubs, subs, srvs = state
pub = {t: n for t, n in pubs}
sub = {t: n for t, n in subs}
nodes = sorted({n for group in (pubs, subs, srvs) for _, ns in group for n in ns})
say('-- nodes (%d)' % len(nodes)); [say('  ', n) for n in nodes]
say('-- topics (%d): type | publishers | subscribers' % len(types))
for t in sorted(types):
    say('  %s  %s  pub=%s  sub=%s' % (t, types[t], ','.join(pub.get(t, [])) or '-', ','.join(sub.get(t, [])) or '-'))
say('-- services (%d)' % len(srvs))
for s, ns in sorted(srvs):
    if not re.search(r'/(get_loggers|set_logger_level)$', s):
        say('  %s  by %s' % (s, ','.join(ns)))
try:
    code, msg, names = master.getParamNames('/tron_probe')
    hit = [n for n in names if re.search(r'vel|speed|limit|frame|cmd|odom|map|robot_type|controller|mode', n, re.I)]
    say('-- parameter names of interest (%d of %d, values not read)' % (len(hit), len(names)))
    [say('  ', n) for n in sorted(hit)[:120]]
except Exception as e:
    say('parameters: n/a', e)

say('-- what the navigation needs, found by message type')
def kind(pattern): return sorted(t for t, ty in types.items() if re.search(pattern, ty))
needs = [('velocity command (Twist)', r'geometry_msgs/Twist'),
         ('odometry', r'nav_msgs/Odometry'),
         ('pose', r'PoseStamped|PoseWithCovariance'),
         ('2D scans', r'sensor_msgs/LaserScan'),
         ('3D clouds', r'PointCloud2|livox_ros_driver2/CustomMsg'),
         ('IMU', r'sensor_msgs/Imu'),
         ('maps', r'nav_msgs/OccupancyGrid'),
         ('joint / robot state', r'JointState|RobotState|limx|robot_msgs')]
for label, pattern in needs:
    found = kind(pattern)
    say('  %-26s %s' % (label + ':', ', '.join(found) if found else 'NONE'))
for t in kind(r'geometry_msgs/Twist'):
    say('  velocity topic %s is read by: %s' % (t, ','.join(sub.get(t, [])) or 'nobody'))

# Sampling: subscribe only; rates, header frames and a few fields. Nothing is published.
import rospy, rostopic
from rospy.msg import AnyMsg
rospy.init_node('tron_probe', anonymous=True, disable_signals=True)
watch = [t for t in sorted(types) if t in pub and not t.startswith(('/rosout', '/parameter', '/clock'))
         and not re.search(r'Image|CompressedImage', types[t])][:60]
stats = {t: {'n': 0, 'first': None, 'last': None, 'bytes': 0} for t in watch}
def count(msg, t):
    s = stats[t]; now = time.monotonic()
    s['n'] += 1; s['bytes'] += len(getattr(msg, '_buff', b'') or b''); s['last'] = now
    if s['first'] is None: s['first'] = now
handles = [rospy.Subscriber(t, AnyMsg, count, t, queue_size=50, buff_size=2 ** 24) for t in watch]
time.sleep(SAMPLE)
for h in handles: h.unregister()
say('-- message rates over %.0f s (topics with a publisher)' % SAMPLE)
for t in watch:
    s = stats[t]
    rate = (s['n'] - 1) / (s['last'] - s['first']) if s['n'] > 1 and s['last'] > s['first'] else 0
    say('  %-45s %6.1f Hz  %4d msgs  %7.1f kB/msg' % (t, rate, s['n'], s['bytes'] / max(1, s['n']) / 1000))

say('-- one message of each key topic (header and frame names)')
key = kind(r'Odometry|LaserScan|PointCloud2|CustomMsg|Imu|OccupancyGrid|PoseStamped|PoseWithCovariance')
for t in [t for t in key if t in pub][:20]:
    try:
        cls, _, _ = rostopic.get_topic_class(t)
        m = rospy.wait_for_message(t, cls, timeout=3)
        h = getattr(m, 'header', None)
        line = 'frame=%s' % (h.frame_id if h else '-')
        if h:
            line += ' stamp_age=%.2fs' % (rospy.Time.now() - h.stamp).to_sec()
        for f in ('child_frame_id', 'height', 'width', 'point_num', 'lidar_id', 'range_min', 'range_max',
                  'angle_min', 'angle_max'):
            if hasattr(m, f): line += ' %s=%s' % (f, getattr(m, f))
        if hasattr(m, 'info') and hasattr(m.info, 'resolution'):
            line += ' map=%dx%d res=%.3f' % (m.info.width, m.info.height, m.info.resolution)
        if hasattr(m, 'fields'):
            line += ' fields=%s' % ','.join(f.name for f in m.fields)
        say('  %s: %s' % (t, line))
    except Exception as e:
        say('  %s: no message within 3 s (%s)' % (t, type(e).__name__))

say('-- TF tree (3 s of /tf and /tf_static)')
try:
    from tf2_msgs.msg import TFMessage
    edges = {}
    def tf_cb(msg, static):
        for tr in msg.transforms:
            edges[(tr.header.frame_id, tr.child_frame_id)] = 'static' if static else 'dynamic'
    a = rospy.Subscriber('/tf', TFMessage, tf_cb, False, queue_size=100)
    b = rospy.Subscriber('/tf_static', TFMessage, tf_cb, True, queue_size=100)
    time.sleep(3); a.unregister(); b.unregister()
    for (p, c), k in sorted(edges.items()):
        say('  %s -> %s (%s)' % (p, c, k))
    if not edges: say('  (no transforms)')
except Exception as e:
    say('  n/a', e)
print('\n'.join(out))
'''


SUMMARY_ITEMS = [  # (key, label in the report's "what the navigation needs" block)
    ('odometry', 'odometry'),
    ('cloud', '3D clouds'),
    ('imu', 'IMU'),
    ('velocity', 'velocity command (Twist)'),
]


def summarize(report):
    """Short survey summary from a probe report: list of (key, found, detail).

    keys: master, odometry, tf, cloud, imu, velocity. detail names topics with their rates.
    """
    lines = report.splitlines()
    if any(line.startswith('master unreachable') for line in lines):
        return [('master', False, 'ROS master unreachable')]
    rates = {}
    needs = {}
    edges = []
    section = None
    for line in lines:
        if line.startswith('-- '):
            section = line
            continue
        if line.startswith('=='):
            section = None
            continue
        text = line.strip()
        if section and section.startswith('-- message rates'):
            parts = text.split()
            if len(parts) >= 3 and parts[2] == 'Hz':
                try:
                    rates[parts[0]] = float(parts[1])
                except ValueError:
                    pass
        elif section and section.startswith('-- what the navigation needs'):
            for key, label in SUMMARY_ITEMS:
                if text.startswith(label + ':'):
                    value = text[len(label) + 1 :].strip()
                    needs[key] = [] if value == 'NONE' else [t.strip() for t in value.split(',') if t.strip()]
        elif section and section.startswith('-- TF tree'):
            if '->' in text:
                edges.append(text)
    result = [('master', True, 'ROS master reachable')]
    for key, _ in SUMMARY_ITEMS:
        topics = needs.get(key, [])
        live = [t for t in topics if rates.get(t, 0) > 0]
        detail = (
            ', '.join('%s %.0f Hz' % (t, rates[t]) if t in rates else t + ' (no messages)' for t in topics)
            or 'NONE'
        )
        result.append((key, bool(live), detail))
    result.insert(2, ('tf', bool(edges), '; '.join(edges[:6]) + (' …' if len(edges) > 6 else '') or 'NONE'))
    return result


def robot_ip():
    """Robot IP from the TRON Control settings, default 10.192.1.3."""
    try:
        return (
            json.loads((Path.home() / '.config/tron-control/settings.json').read_text()).get('ip')
            or '10.192.1.3'
        )
    except (OSError, ValueError):
        return '10.192.1.3'


def main():
    """Parse options, sample the ROS graph, save the report, optionally print a JSON summary line."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--ip', default=None, help='robot IP (default: TRON Control setting)')
    parser.add_argument('--port', type=int, default=11311, help='robot ROS master port')
    parser.add_argument(
        '--local', metavar='MASTER_URI', help='dry run on this machine against a local master'
    )
    parser.add_argument('--seconds', type=float, default=5, help='sampling time per run')
    parser.add_argument('--outdir', help='folder for the saved report (default: next to this file)')
    parser.add_argument('--summary-json', action='store_true', help='print a JSON summary as the last line')
    args = parser.parse_args()

    if args.local:
        env = dict(
            os.environ,
            ROS_MASTER_URI=args.local,
            ROS_IP='127.0.0.1',
            PROBE_SYSTEM='1',
            PROBE_SECONDS=str(args.seconds),
        )
        command = ['bash', '-c', 'source /opt/ros/noetic/setup.bash && exec python3 -']
        title = 'dry run against ' + args.local
    else:
        ip = args.ip or robot_ip()
        if not KEY.is_file():
            sys.exit('SSH key %s not found: use "Set up SSH" in TRON Control first.' % KEY)
        remote = (
            'source %s 2>/dev/null || source /opt/ros/noetic/setup.bash; '
            'export ROS_MASTER_URI=http://%s:%d ROS_IP=%s PROBE_SYSTEM=1 PROBE_SECONDS=%g; '
            'unset ROS_HOSTNAME; exec python3 -'
        ) % (shlex.quote(SETUP), ip, args.port, ip, args.seconds)
        command = [
            'ssh',
            '-i',
            str(KEY),
            '-T',
            '-o',
            'BatchMode=yes',
            '-o',
            'ConnectTimeout=7',
            'guest@' + ip,
            'bash -lc ' + shlex.quote(remote),
        ]
        env = None
        title = 'robot %s, ROS master port %d' % (ip, args.port)
    print('TRON1 read-only probe: ' + title + ' ...', flush=True)
    result = subprocess.run(
        command, input=CORE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, timeout=180
    )
    errors = [
        line
        for line in result.stderr.splitlines()
        if line.strip()
        and 'post-quantum' not in line
        and 'store now' not in line
        and 'openssh.com' not in line
    ]
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    report = 'TRON1 read-only probe, %s, %s\n\n%s\n' % (stamp, title, result.stdout)
    folder = Path(args.outdir).expanduser() if args.outdir else Path(__file__).resolve().parent
    target = folder / ('robot_probe_%s.txt' % stamp)
    try:
        folder.mkdir(parents=True, exist_ok=True)
        target.write_text(report)
    except OSError:
        target = Path.home() / target.name
        target.write_text(report)
    print(report)
    print('Saved: %s' % target)
    if args.summary_json:
        print(
            json.dumps(
                {
                    'report': str(target),
                    'items': summarize(result.stdout),
                    'stderr': errors[-5:],
                    'returncode': result.returncode,
                }
            )
        )
    if result.returncode:
        sys.exit(result.returncode)


if __name__ == '__main__':
    main()
