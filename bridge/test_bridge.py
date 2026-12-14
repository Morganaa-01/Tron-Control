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
    def __init__(self, greet=True, status='WALK'):
        self.received = []  # (monotonic time, dict)
        self.greet = greet
        self.status = status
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
        key = [l.split(b':', 1)[1].strip() for l in data.split(b'\r\n') if l.lower().startswith(b'sec-websocket-key')][0]
        accept = base64.b64encode(hashlib.sha1(key + GUID.encode()).digest())
        conn.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                     b'Sec-WebSocket-Accept: ' + accept + b'\r\n\r\n')
        if self.greet:  # a ping, an unrelated text frame
            msg = json.dumps({'title': 'notify_hello', 'data': {}}).encode()
            conn.sendall(bytes([0x81, len(msg)]) + msg + bytes([0x89, 0]))

        def notifier():  # like the real motion host: status about 3 times a second
            try:
                while self.status:
                    m = json.dumps({'title': 'notify_robot_info', 'data': {'status': self.status, 'battery': '65'}}).encode()
                    conn.sendall(bytes([0x81, len(m)]) + m)
                    time.sleep(0.3)
            except OSError:
                pass
        threading.Thread(target=notifier, daemon=True).start()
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
    r = subprocess.run([sys.executable, os.path.join(HERE, 'tron_cmd_bridge.py'), 'pulse', '--pulse', '0.8', '2.0', '1.0',
                        '--host', '127.0.0.1', '--port', str(server.port), '--log', log],
                       capture_output=True, text=True, timeout=20)
    time.sleep(0.3)
    tw = twists(server)
    titles = {m['title'] for _, m in server.received}
    check(r.returncode == 0, 'pulse exits cleanly (%s)' % r.stderr.strip()[-200:])
    check(titles <= {'request_twist', '_pong'}, 'only request_twist is sent: %s' % titles)
    check(any(m['title'] == '_pong' for _, m in server.received), 'answers ping with pong')
    check(all(m['accid'] == 'WF_TRON1A_441' and m['data']['y'] == 0.0 for m in tw), 'accid set, y always 0')
    xs = [m['data']['x'] for m in tw]
    zs = [m['data']['z'] for m in tw]
    check(max(xs) == 0.2 and max(zs) == 0.5, 'clamped to 0.2 m/s and 0.5 rad/s (max x=%s z=%s)' % (max(xs), max(zs)))
    check(tw[0]['data']['x'] == 0.0, 'starts with zero')
    check(all(m['data']['x'] == 0.0 for m in tw[-5:]), 'ends with zeros')
    moving = [t for t, m in server.received if m.get('title') == 'request_twist' and m['data']['x'] != 0]
    span = moving[-1] - moving[0] if moving else 0
    check(0.7 <= span <= 1.2, 'moving commands last ~1 s (%.2f s)' % span)
    text = open(log).read()
    check('robot status: WALK' in text and 'notify_hello' in text, 'robot status and other messages are logged')


def test_watchdog_and_stop():
    server = FakeServer(greet=False)
    args = tb.main.__defaults__  # noqa: F841 (just to touch main)
    import argparse
    a = argparse.Namespace(host='127.0.0.1', port=server.port, accid='WF_TRON1A_441', max_x=0.2, max_z=0.5,
                           timeout=0.3, rate=20.0, dry_run=False, verbose=False, log=None)
    b = tb.Bridge(a)
    b.connect()
    th = threading.Thread(target=b.loop, daemon=True)
    th.start()
    time.sleep(0.2)
    t_cmd = time.monotonic()
    b.set_target(0.15, -0.3)        # a single /cmd_vel message, then silence
    time.sleep(1.0)
    b.shutdown()
    th.join(2)
    b.zero(3)
    b.ws.close()
    time.sleep(0.3)
    moving = [t for t, m in server.received if m['title'] == 'request_twist' and m['data']['x'] != 0]
    check(bool(moving), 'fresh command is forwarded')
    last = moving[-1] - t_cmd if moving else 99
    check(last <= 0.4, 'watchdog stops sending motion %.2f s after the last /cmd_vel (limit 0.3 s + 1 period)' % last)
    tw = twists(server)
    check(all(m['data']['x'] == 0.0 and m['data']['z'] == 0.0 for m in tw[-3:]), 'zeros after watchdog and on stop')
    check(not th.is_alive(), 'loop stops on shutdown')


def run_pulse_against(status):
    server = FakeServer(status=status)
    subprocess.run([sys.executable, os.path.join(HERE, 'tron_cmd_bridge.py'), 'pulse', '--pulse', '0.1', '0', '1.0',
                    '--host', '127.0.0.1', '--port', str(server.port), '--log', ''], capture_output=True, text=True, timeout=20)
    time.sleep(0.3)
    return twists(server)


def test_blocked_when_sitting_or_silent():
    tw = run_pulse_against('DAMPING')
    check(tw and all(m['data']['x'] == 0.0 for m in tw), 'DAMPING (sitting) status blocks motion, only zeros sent')
    tw = run_pulse_against('')
    check(tw and all(m['data']['x'] == 0.0 for m in tw), 'no robot status at all blocks motion')


def test_dry_run():
    r = subprocess.run([sys.executable, os.path.join(HERE, 'tron_cmd_bridge.py'), 'pulse', '--pulse', '0.1', '0', '0.5',
                        '--dry-run', '--host', '127.0.0.1', '--port', '9', '--log', ''],
                       capture_output=True, text=True, timeout=20)
    check(r.returncode == 0 and 'DRY RUN' in r.stdout and 'would send' in r.stdout, 'dry run connects nowhere and prints')


def test_refused_pulse_length():
    r = subprocess.run([sys.executable, os.path.join(HERE, 'tron_cmd_bridge.py'), 'pulse', '--pulse', '0.1', '0', '5',
                        '--dry-run', '--log', ''], capture_output=True, text=True, timeout=20)
    check(r.returncode != 0, 'pulse longer than 3 s is refused')


if __name__ == '__main__':
    test_pulse_subprocess()
    test_watchdog_and_stop()
    test_blocked_when_sitting_or_silent()
    test_dry_run()
    test_refused_pulse_length()
    print('RESULT', 'FAILED' if check.failed else 'ALL PASSED')
    sys.exit(1 if check.failed else 0)
