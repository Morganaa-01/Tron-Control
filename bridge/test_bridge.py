#!/usr/bin/env python3
"""Offline test of tron_cmd_bridge.py against a fake motion-host WebSocket server (stdlib only)."""

import base64
import hashlib
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tron_cmd_bridge as tb  # noqa: E402

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


class FakeServer:
    def __init__(self, greet=True, status='WALK', odom_speed=None):
        self.received = []  # (monotonic time, dict)
        self.greet = greet
        self.status = status
        self.odom_speed = odom_speed  # m/s of fake odometry along x, None = no odometry
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        conn, _ = self.srv.accept()
        data = b''
        while b'\r\n\r\n' not in data:
            data += conn.recv(1024)
        key = [
            l.split(b':', 1)[1].strip()
            for l in data.split(b'\r\n')
            if l.lower().startswith(b'sec-websocket-key')
        ][0]
        accept = base64.b64encode(hashlib.sha1(key + GUID.encode()).digest())
        conn.sendall(
            b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
            b'Sec-WebSocket-Accept: ' + accept + b'\r\n\r\n'
        )
        if self.greet:  # a ping, an unrelated text frame
            msg = json.dumps({'title': 'notify_hello', 'data': {}}).encode()
            conn.sendall(bytes([0x81, len(msg)]) + msg + bytes([0x89, 0]))

        def notifier():  # like the real motion host: status about 3 times a second
            try:
                while self.status:
                    m = json.dumps(
                        {
                            'title': 'notify_robot_info',
                            'timestamp': time.time() * 1000 + 234000.5,
                            'data': {'status': self.status, 'battery': '65'},
                        }
                    ).encode()
                    conn.sendall(bytes([0x81, len(m)]) + m)
                    time.sleep(0.3)
            except OSError:
                pass

        threading.Thread(target=notifier, daemon=True).start()

        def odometer():
            x, t0 = 5.0, time.time()
            try:
                while self.odom_speed is not None:
                    pos = [5.0 + self.odom_speed * (time.time() - t0), 1.0, 0.8]
                    m = json.dumps(
                        {
                            'title': 'notify_odom',
                            'data': {
                                'pose_position': pos,
                                'twist_linear': [self.odom_speed, 0, 0],
                                'twist_angular': [0, 0, 0],
                            },
                        }
                    ).encode()
                    conn.sendall(
                        bytes([0x81, 126]) + struct.pack('!H', len(m)) + m
                        if len(m) > 125
                        else bytes([0x81, len(m)]) + m
                    )
                    time.sleep(0.1)
            except OSError:
                pass

        threading.Thread(target=odometer, daemon=True).start()
        buf = b''

        def need(n):
            nonlocal buf
            while len(buf) < n:
                c = conn.recv(65536)
                if not c:
                    raise EOFError
                buf += c
            out, buf = buf[:n], buf[n:]
            return out

        try:
            while True:
                b1, b2 = need(2)
                op, n = b1 & 0xF, b2 & 0x7F
                assert b2 & 0x80, 'client frames must be masked'
                if n == 126:
                    n = struct.unpack('!H', need(2))[0]
                mask = need(4)
                payload = bytes(b ^ mask[i % 4] for i, b in enumerate(need(n)))
                if op == 0x1:
                    self.received.append((time.monotonic(), json.loads(payload)))
                elif op == 0xA:
                    self.received.append((time.monotonic(), {'title': '_pong'}))
                elif op == 0x8:
                    break
        except EOFError:
            pass
        conn.close()


def twists(server):
    return [m for _, m in server.received if m.get('title') == 'request_twist']


def check(cond, text):
    print(('PASS ' if cond else 'FAIL ') + text)
    if not cond:
        check.failed = True


check.failed = False


def test_pulse_subprocess():
    server = FakeServer()
    log = os.path.join(tempfile.mkdtemp(), 'b.log')
    t0 = time.monotonic()
    r = subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.8',
            '2.0',
            '1.0',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            log,
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    tw = twists(server)
    titles = {m['title'] for _, m in server.received}
    check(r.returncode == 0, 'pulse exits cleanly (%s)' % r.stderr.strip()[-200:])
    check(titles <= {'request_twist', '_pong'}, 'only request_twist is sent: %s' % titles)
    check(any(m['title'] == '_pong' for _, m in server.received), 'answers ping with pong')
    check(all(m['accid'] == 'WF_TRON1A_441' and m['data']['y'] == 0.0 for m in tw), 'accid set, y always 0')
    xs = [m['data']['x'] for m in tw]
    zs = [m['data']['z'] for m in tw]
    check(
        max(xs) == 0.2 and max(zs) == 0.5,
        'clamped to 0.2 m/s and 0.5 rad/s (max x=%s z=%s)' % (max(xs), max(zs)),
    )
    check(tw[0]['data']['x'] == 0.0, 'starts with zero')
    check(all(m['data']['x'] == 0.0 for m in tw[-5:]), 'ends with zeros')
    moving = [t for t, m in server.received if m.get('title') == 'request_twist' and m['data']['x'] != 0]
    span = moving[-1] - moving[0] if moving else 0
    check(0.7 <= span <= 1.2, 'moving commands last ~1 s (%.2f s)' % span)
    check(len(moving) >= 27, 'streams at ~30 Hz (%d moving messages in 1 s)' % len(moving))
    text = open(log).read()
    check(
        'robot status: WALK' in text and 'notify_hello' in text, 'robot status and other messages are logged'
    )


def test_watchdog_and_stop():
    server = FakeServer(greet=False)
    args = tb.main.__defaults__  # noqa: F841 (just to touch main)
    import argparse

    a = argparse.Namespace(
        host='127.0.0.1',
        port=server.port,
        accid='WF_TRON1A_441',
        max_x=0.2,
        max_z=0.5,
        timeout=0.3,
        rate=30.0,
        dry_run=False,
        verbose=False,
        log=None,
        min_x=0.0,
        deadband_x=0.03,
        deadband_z=0.02,
        fence=0.0,
        min_z=0.0,
        require_localized=False,
    )
    b = tb.Bridge(a)
    b.connect()
    th = threading.Thread(target=b.loop, daemon=True)
    th.start()
    time.sleep(0.2)
    t_cmd = time.monotonic()
    b.set_target(0.15, -0.3)  # a single /cmd_vel message, then silence
    time.sleep(1.0)
    b.shutdown()
    th.join(2)
    b.zero(3)
    b.ws.close()
    time.sleep(0.3)
    moving = [t for t, m in server.received if m['title'] == 'request_twist' and m['data']['x'] != 0]
    check(bool(moving), 'fresh command is forwarded')
    last = moving[-1] - t_cmd if moving else 99
    check(
        last <= 0.4,
        'watchdog stops sending motion %.2f s after the last /cmd_vel (limit 0.3 s + 1 period)' % last,
    )
    tw = twists(server)
    check(
        all(m['data']['x'] == 0.0 and m['data']['z'] == 0.0 for m in tw[-3:]),
        'zeros after watchdog and on stop',
    )
    check(not th.is_alive(), 'loop stops on shutdown')


def run_pulse_against(status):
    server = FakeServer(status=status)
    subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.1',
            '0',
            '1.0',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            '',
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    return twists(server)


def test_blocked_when_sitting_or_silent():
    tw = run_pulse_against('DAMPING')
    check(
        tw and all(m['data']['x'] == 0.0 for m in tw),
        'DAMPING (sitting) status blocks motion, only zeros sent',
    )
    tw = run_pulse_against('')
    check(tw and all(m['data']['x'] == 0.0 for m in tw), 'no robot status at all blocks motion')


def test_walk_mode_and_odom():
    server = FakeServer(status='WALK')
    subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.1',
            '0',
            '0.5',
            '--odom',
            '--walk-mode-first',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            '',
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    titles = [m['title'] for _, m in server.received if m['title'] != '_pong']
    first_twist = titles.index('request_twist') if 'request_twist' in titles else -1
    check(
        titles[:2] == ['request_enable_odom', 'request_walk_mode'] and first_twist == 2,
        'odom + walk mode are sent once, before any twist: %s' % titles[:3],
    )
    skew = [m['timestamp'] - t * 0 for t, m in server.received if m['title'] == 'request_twist']
    now = time.time() * 1000
    check(
        all(
            abs(m['timestamp'] - (now + 234000)) < 5000
            for _, m in server.received
            if m['title'] == 'request_twist'
        ),
        'twist timestamps follow the motion host clock (+234 s)',
    )
    check(
        all(len(m['guid']) == 32 for _, m in server.received if 'guid' in m), 'guid is 32 hex chars like LimX'
    )
    server = FakeServer(status='DAMPING')
    r = subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.1',
            '0',
            '0.5',
            '--walk-mode-first',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            '',
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    titles = {m['title'] for _, m in server.received}
    check(
        'request_walk_mode' not in titles and r.returncode == 1,
        'walk mode is never sent while sitting (DAMPING)',
    )


def test_speed_shaping():
    import argparse

    a = argparse.Namespace(max_x=0.3, min_x=0.2, deadband_x=0.03)
    b = tb.Bridge.__new__(tb.Bridge)
    b.args = a
    vals = [b.shape_speed(v) for v in (0.0, 0.02, -0.02, 0.05, -0.12, 0.25, 0.3)]
    check(vals == [0.0, 0.0, 0.0, 0.2, -0.2, 0.25, 0.3], 'start threshold: %s' % vals)


def test_turn_shaping_and_localization_gate():
    import argparse

    a = argparse.Namespace(max_z=0.5, min_z=0.3, deadband_z=0.02, fence=0.0, require_localized=True)
    b = tb.Bridge.__new__(tb.Bridge)
    b.args = a
    vals = [b.shape_turn(v) for v in (0.0, 0.01, 0.1, -0.2, 0.4)]
    check(vals == [0.0, 0.0, 0.3, -0.3, 0.4], 'turn threshold: %s' % vals)
    b.state_lock = threading.Lock()
    b.robot_status, b.status_time = 'WALK', time.monotonic()
    b.localized, b.loc_time = False, -1e9
    check(b.motion_allowed()[0] is False, 'no localization status -> no motion')
    check(
        b.motion_allowed(check_localization=False)[0] is True,
        'start-up walk-mode gate does not need the (not yet subscribed) localization topic',
    )
    b.robot_status = 'DAMPING'
    check(
        b.motion_allowed(check_localization=False)[0] is False, 'walk-mode gate still refuses a sitting robot'
    )
    b.robot_status = 'WALK'
    b.localized, b.loc_time = False, time.monotonic()
    check(b.motion_allowed()[0] is False, 'localized=false -> no motion')
    b.localized, b.loc_time = True, time.monotonic()
    check(b.motion_allowed()[0] is True, 'fresh localized=true + WALK -> motion allowed')
    b.loc_time = time.monotonic() - 3
    check(b.motion_allowed()[0] is False, 'stale localization (>2 s) -> no motion')


def test_fence():
    # Fake robot drifts away at 0.35 m/s (below the 0.4 m/s foreign-motion lock of 1.6.2, which would
    # stop it first at 2 m/s).
    server = FakeServer(status='WALK', odom_speed=0.35)
    log = os.path.join(tempfile.mkdtemp(), 'f.log')
    subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.2',
            '0',
            '2.5',
            '--fence',
            '0.4',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            log,
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    msgs = [(t, m) for t, m in server.received if m['title'] in ('request_twist', 'request_enable_odom')]
    check(msgs and msgs[0][1]['title'] == 'request_enable_odom', '--fence turns on odometry first')
    moving = [t for t, m in msgs if m['title'] == 'request_twist' and m['data']['x'] != 0]
    tw = [m for _, m in msgs if m['title'] == 'request_twist']
    text = open(log).read()
    check('FENCE' in text, 'fence trips when the robot is farther than 0.4 m')
    check(
        moving and moving[-1] - moving[0] < 1.6,
        'motion stops at the fence (%.2f s of motion at 0.35 m/s fake drift)'
        % ((moving[-1] - moving[0]) if moving else 0),
    )
    check(all(m['data']['x'] == 0 for m in tw[-20:]), 'after the fence only zeros are sent')
    server = FakeServer(status='WALK', odom_speed=None)  # no odometry at all
    subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.2',
            '0',
            '0.5',
            '--fence',
            '3',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            '',
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    check(all(m['data']['x'] == 0 for m in twists(server)), 'with --fence but no odometry nothing moves')


def test_fence_per_goal():
    import argparse

    b = tb.Bridge.__new__(tb.Bridge)
    b.args = argparse.Namespace(fence=3.0, fence_max=8.0, fence_margin=1.5, require_localized=False, log='')
    b.log_file = None
    b.state_lock = threading.Lock()
    b.robot_status, b.status_time = 'WALK', time.monotonic()
    b.odom_xy, b.odom_time = (5.0, 0.0), time.monotonic()
    b.fence_origin, b.fence_radius, b.fence_tripped = (0.0, 0.0), 3.0, True
    check(b.motion_allowed()[0] is False, 'tripped fence blocks motion')
    r = b.new_goal(4.0)
    check(
        abs(r - 5.5) < 1e-9 and b.fence_origin == (5.0, 0.0) and not b.fence_tripped,
        'new goal 4 m away: fence moves to the robot, radius 5.5 m, trip cleared',
    )
    check(b.motion_allowed()[0] is True, 'motion allowed again after the new goal')
    check(b.new_goal(20.0) == 8.0, 'radius capped at --fence-max')
    check(b.new_goal(0.5) == 3.0, 'radius at least --fence')
    check(b.new_goal(None) == 3.0, 'unknown goal distance -> --fence')
    b.odom_xy = (14.0, 0.0)  # drifted 9 m from the centre at radius 3 m
    check(b.motion_allowed()[0] is False and b.fence_tripped, 'leaving the new fence still trips it')
    b.odom_time = -1e9
    b.new_goal(2.0)
    check(b.fence_origin is None, 'stale odometry: centre waits for the next odometry message')
    check(b.motion_allowed()[0] is False, 'no fence centre -> no motion')


def test_drift_warning():
    import argparse

    b = tb.Bridge.__new__(tb.Bridge)
    b.args = argparse.Namespace(timeout=0.3)
    b.log_file = None
    b.state_lock = threading.Lock()
    b.robot_status = 'WALK'
    b.target, b.last_cmd = (0.0, 0.0), 0.0
    b.drift_since, b.drift_warned = None, False
    lines = []
    b.log = lines.append
    for k in range(10):
        b.check_drift([0.08, 0.0, 0.0], 100.0 + 0.5 * k)
    check(
        any('DRIFT' in l for l in lines) and len(lines) == 1, 'drift while commanding zero is reported once'
    )
    lines.clear()
    b.drift_since, b.drift_warned = None, False
    b.target, b.last_cmd = (0.3, 0.0), 200.0
    for k in range(10):
        b.check_drift([0.3, 0.0, 0.0], 200.0 + 0.05 * k)
    check(not lines, 'moving on command is not drift')


def test_battery_low():
    b = tb.Bridge.__new__(tb.Bridge)
    lines = []
    b.log = lines.append
    for v in ('80', 60, '26', '25', 24, '22', '20', 19, None, 'x'):
        b.check_battery(v)
    check(
        len(lines) == 2 and '25%' in lines[0] and '20%' in lines[1],
        'battery warned once at 25 % and once at 20 %',
    )
    b.check_battery(95)
    b.check_battery(25)
    check(len(lines) == 3, 'a new battery re-arms the warning')


def test_foreign_motion():
    import argparse

    b = tb.Bridge.__new__(tb.Bridge)
    b.args = argparse.Namespace(timeout=0.3, fence=0, require_localized=False)
    b.log_file = None
    b.state_lock = threading.Lock()
    b.robot_status, b.status_time = 'WALK', time.monotonic()
    b.target, b.last_cmd = (0.3, 0.0), 0.0
    b.drift_since, b.drift_warned = None, False
    lines = []
    b.log = lines.append
    for k in range(6):
        b.check_drift([0.3, 0.0, 0.0], 100.0 + 0.1 * k)
    check(not lines and b.motion_allowed()[0], 'navigation speed (0.3 m/s) is not foreign motion')
    for k in range(10):
        b.check_drift([0.9, 0.0, 0.0], 101.0 + 0.1 * k)
    check(
        sum('FOREIGN MOTION' in l for l in lines) == 1 and b.target == (0.0, 0.0),
        'remote-control speed (0.9 m/s) is reported once and the target is zeroed',
    )
    check(b.motion_allowed()[0] is False, 'foreign motion locks motion')
    b.odom_time, b.odom_xy = time.monotonic(), (0.0, 0.0)
    b.fence, b.fence_radius = 3.0, 3.0
    b.args.fence, b.args.fence_max, b.args.fence_margin = 3.0, 8.0, 1.5
    b.fence_tripped, b.fence_origin = False, None
    b.new_goal(2.0)
    b.fence_origin = (0.0, 0.0)
    check(b.motion_allowed()[0] is True, 'a new goal unlocks it')


def test_foreign_motion_live():
    server = FakeServer(status='WALK', odom_speed=2.0)  # pushed / driven by the remote at 2 m/s
    log = os.path.join(tempfile.mkdtemp(), 'g.log')
    subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.2',
            '0',
            '2.5',
            '--fence',
            '0',
            '--host',
            '127.0.0.1',
            '--port',
            str(server.port),
            '--log',
            log,
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    time.sleep(0.3)
    tw = twists(server)
    moving = [t for t, m in server.received if m['title'] == 'request_twist' and m['data']['x'] != 0]
    check('FOREIGN MOTION' in open(log).read(), 'live: 2 m/s odometry is reported as foreign motion')
    check(
        moving and moving[-1] - moving[0] < 1.5 and all(m['data']['x'] == 0 for m in tw[-10:]),
        'live: motion stops and only zeros follow',
    )


def test_dry_run():
    r = subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.1',
            '0',
            '0.5',
            '--dry-run',
            '--host',
            '127.0.0.1',
            '--port',
            '9',
            '--log',
            '',
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    check(
        r.returncode == 0 and 'DRY RUN' in r.stdout and 'would send' in r.stdout,
        'dry run connects nowhere and prints',
    )


def test_refused_pulse_length():
    r = subprocess.run(
        [
            sys.executable,
            os.path.join(HERE, 'tron_cmd_bridge.py'),
            'pulse',
            '--pulse',
            '0.1',
            '0',
            '5',
            '--dry-run',
            '--log',
            '',
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    check(r.returncode != 0, 'pulse longer than 3 s is refused')


if __name__ == '__main__':
    test_pulse_subprocess()
    test_watchdog_and_stop()
    test_turn_shaping_and_localization_gate()
    test_blocked_when_sitting_or_silent()
    test_walk_mode_and_odom()
    test_speed_shaping()
    test_fence()
    test_fence_per_goal()
    test_drift_warning()
    test_foreign_motion()
    test_battery_low()
    test_foreign_motion_live()
    test_dry_run()
    test_refused_pulse_length()
    print('RESULT', 'FAILED' if check.failed else 'ALL PASSED')
    sys.exit(1 if check.failed else 0)
