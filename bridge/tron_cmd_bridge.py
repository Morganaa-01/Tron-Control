#!/usr/bin/env python3
"""Safe /cmd_vel -> TRON1 motion host bridge (WebSocket ws://10.192.1.2:5000).

Runs ON THE ROBOT (10.192.1.3), next to the ROS master, so a Wi-Fi drop between the Dell and the
robot makes the watchdog stop the robot instead of leaving the last speed active.

Safety rules built in:
  * only `request_twist` is ever sent (no stand / walk / sit / stair / e-stop requests),
  * speeds are clamped (default 0.2 m/s forward/back, 0.5 rad/s turn); sideways y is always 0,
  * motion only while the robot reports a fresh (<1 s) status that is not DAMPING / sitting / error,
  * watchdog: if no fresh /cmd_vel for --timeout seconds (default 0.3 s) it sends 0,
  * zero is sent on start, on Ctrl+C / SIGTERM and before exit,
  * --dry-run never opens the WebSocket; it prints what it would send.

Modes:
  ros    subscribe /cmd_vel (default)
  pulse  no ROS: send one short constant command, e.g. --pulse 0.1 0 1.0  (x m/s, z rad/s, seconds)
  listen connect and print what the motion host sends; sends nothing at all

Python 3.8, standard library (+ rospy for the ros mode). Every sent/received message is logged.
"""
import argparse
import base64
import json
import os
import signal
import socket
import struct
import sys
import threading
import time
import uuid

ACCID = 'WF_TRON1A_441'
URI_HOST, URI_PORT = '10.192.1.2', 5000
# The motion host sends notify_robot_info about 3 times a second. Seen on 2026-12-14 while sitting:
# {"status": "DAMPING", "imu": "OK", "motor": "OK", "battery": "65", "sw_version": "robot-tron1-r-3.5.10..."}
STATUS_MAX_AGE = 1.0
BLOCKED_STATUS = {'DAMPING'}
BLOCKED_WORDS = ('EMG', 'ERR', 'FALL', 'SIT', 'DAMP', 'ZERO', 'CALIB', 'PREPAR')


class MiniWebSocket:
    """Tiny RFC 6455 text-frame client (masking, ping/pong, close). Enough for the LimX JSON API."""

    def __init__(self, host, port, on_text, log, timeout=3.0):
        self.host, self.port, self.on_text, self.log = host, port, on_text, log
        self.sock = socket.create_connection((host, port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        request = ('GET / HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                   'Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n') % (host, port, key)
        self.sock.sendall(request.encode())
        head = b''
        while b'\r\n\r\n' not in head:
            chunk = self.sock.recv(1024)
            if not chunk:
                raise ConnectionError('handshake: connection closed')
            head += chunk
            if len(head) > 16384:
                raise ConnectionError('handshake: response too long')
        head, self.buffer = head.split(b'\r\n\r\n', 1)
        status = head.split(b'\r\n', 1)[0]
        if b' 101 ' not in status + b' ':
            raise ConnectionError('handshake refused: %r' % status)
        self.sock.settimeout(None)
        self.lock = threading.Lock()
        self.open = True
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _send_frame(self, opcode, payload):
        header = bytes([0x80 | opcode])
        n = len(payload)
        if n < 126:
            header += bytes([0x80 | n])
        elif n < 65536:
            header += bytes([0x80 | 126]) + struct.pack('!H', n)
        else:
            header += bytes([0x80 | 127]) + struct.pack('!Q', n)
        mask = os.urandom(4)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        with self.lock:
            self.sock.sendall(header + mask + masked)

    def send_text(self, text):
        if not self.open:
            raise ConnectionError('websocket is closed')
        self._send_frame(0x1, text.encode())

    def _recv_exact(self, n):
        while len(self.buffer) < n:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError('connection closed')
            self.buffer += chunk
        data, self.buffer = self.buffer[:n], self.buffer[n:]
        return data

    def _read_loop(self):
        fragments = b''
        try:
            while self.open:
                b1, b2 = self._recv_exact(2)
                opcode, masked, n = b1 & 0x0F, b2 & 0x80, b2 & 0x7F
                if n == 126:
                    n = struct.unpack('!H', self._recv_exact(2))[0]
                elif n == 127:
                    n = struct.unpack('!Q', self._recv_exact(8))[0]
                mask = self._recv_exact(4) if masked else None
                payload = self._recv_exact(n)
                if mask:
                    payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
                if opcode == 0x9:
                    self._send_frame(0xA, payload)
                elif opcode == 0x8:
                    self.log('motion host closed the websocket')
                    break
                elif opcode in (0x0, 0x1, 0x2):
                    fragments += payload
                    if b1 & 0x80:
                        self.on_text(fragments.decode('utf-8', 'replace'))
                        fragments = b''
        except (OSError, ConnectionError, ValueError) as error:
            if self.open:
                self.log('websocket read stopped: %s' % error)
        self.open = False

    def close(self):
        if self.open:
            self.open = False
            try:
                self._send_frame(0x8, struct.pack('!H', 1000))
            except OSError:
                pass
        try:
            self.sock.close()
        except OSError:
            pass


def clamp(value, limit):
    if value != value:  # NaN
        return 0.0
    return max(-limit, min(limit, float(value)))


class Bridge:
    def __init__(self, args):
        self.args = args
        self.log_file = open(args.log, 'a', buffering=1) if args.log else None
        self.ws = None
        self.target = (0.0, 0.0)
        self.last_cmd = 0.0          # monotonic time of the last fresh command
        self.state_lock = threading.Lock()
        self.stop = threading.Event()
        self.sent_zero_after_timeout = False
        self.robot_status, self.status_time = '', -1e9
        self.blocked_reason = ''

    def log(self, text):
        line = '%s %s' % (time.strftime('%H:%M:%S'), text)
        print(line, flush=True)
        if self.log_file:
            self.log_file.write(line + '\n')

    def received(self, text):
        try:
            message = json.loads(text)
        except ValueError:
            message = {}
        if message.get('title') == 'notify_robot_info':
            data = message.get('data') or {}
            status = str(data.get('status', ''))
            with self.state_lock:
                changed = status != self.robot_status
                self.robot_status, self.status_time = status, time.monotonic()
            if changed:
                self.log('robot status: %s (battery %s%%, sw %s)'
                         % (status, data.get('battery'), data.get('sw_version')))
            return
        self.log('<< ' + text[:500])

    def motion_allowed(self):
        """Motion only while the motion host reports a fresh, non-blocking status."""
        with self.state_lock:
            status, age = self.robot_status, time.monotonic() - self.status_time
        if age > STATUS_MAX_AGE:
            return False, 'no fresh robot status'
        if not status or status in BLOCKED_STATUS or any(w in status for w in BLOCKED_WORDS):
            return False, 'robot status %s' % (status or 'unknown')
        return True, ''

    def connect(self):
        if self.args.dry_run:
            self.log('DRY RUN: no websocket connection, nothing is sent to the robot')
            return
        self.ws = MiniWebSocket(self.args.host, self.args.port, self.received, self.log)
        self.log('connected to ws://%s:%d' % (self.args.host, self.args.port))

    def send_twist(self, x, z):
        x, z = clamp(x, self.args.max_x), clamp(z, self.args.max_z)
        if (x or z) and self.ws is not None:
            allowed, why = self.motion_allowed()
            if not allowed:
                if why != self.blocked_reason:
                    self.log('motion blocked (%s): sending zero instead' % why)
                self.blocked_reason = why
                x = z = 0.0
            else:
                self.blocked_reason = ''
        message ={'accid': self.args.accid, 'title': 'request_twist',
                   'timestamp': int(time.time() * 1000), 'guid': str(uuid.uuid4()),
                   'data': {'x': round(x, 3), 'y': 0.0, 'z': round(z, 3)}}
        text = json.dumps(message)
        if self.ws is None:
            if self.args.verbose or x or z:
                self.log('would send >> ' + text)
            return
        self.ws.send_text(text)
        if self.args.verbose or x or z:
            self.log('>> twist x=%.3f z=%.3f' % (x, z))

    def zero(self, times=3):
        for _ in range(times):
            try:
                self.send_twist(0.0, 0.0)
            except (OSError, ConnectionError) as error:
                self.log('could not send zero: %s' % error)
                return
            time.sleep(0.05)

    def set_target(self, x, z):
        with self.state_lock:
            self.target = (float(x), float(z))
            self.last_cmd = time.monotonic()

    def loop(self):
        """Send at --rate Hz: the latest command while fresh, otherwise zero."""
        period = 1.0 / self.args.rate
        while not self.stop.is_set():
            with self.state_lock:
                age = time.monotonic() - self.last_cmd
                x, z = self.target
            if age > self.args.timeout:
                if not self.sent_zero_after_timeout and (x or z):
                    self.log('watchdog: no fresh /cmd_vel for %.2f s -> zero' % age)
                self.sent_zero_after_timeout = True
                x = z = 0.0
            else:
                self.sent_zero_after_timeout = False
            try:
                self.send_twist(x, z)
            except (OSError, ConnectionError) as error:
                self.log('send failed (%s); stopping bridge' % error)
                self.stop.set()
                break
            if self.ws is not None and not self.ws.open:
                self.log('websocket closed; stopping bridge')
                self.stop.set()
                break
            self.stop.wait(period)

    def shutdown(self, *_):
        if not self.stop.is_set():
            self.log('stopping: sending zero')
        self.stop.set()


def run_ros(bridge):
    import rospy
    from geometry_msgs.msg import Twist
    rospy.init_node('tron_cmd_bridge', disable_signals=True)

    def callback(msg):
        bridge.set_target(msg.linear.x, msg.angular.z)
    rospy.Subscriber(bridge.args.topic, Twist, callback, queue_size=1)
    bridge.log('listening on %s; limits x<=%.2f m/s z<=%.2f rad/s, timeout %.2f s'
               % (bridge.args.topic, bridge.args.max_x, bridge.args.max_z, bridge.args.timeout))
    bridge.loop()
    rospy.signal_shutdown('bridge stopped')


def run_pulse(bridge):
    x, z, seconds = bridge.args.pulse
    if seconds <= 0 or seconds > 3.0:
        raise SystemExit('pulse length must be between 0 and 3 s')
    bridge.log('pulse: x=%.3f m/s z=%.3f rad/s for %.2f s (after clamping)' %
               (clamp(x, bridge.args.max_x), clamp(z, bridge.args.max_z), seconds))
    end = time.monotonic() + seconds

    def feeder():
        while time.monotonic() < end and not bridge.stop.is_set():
            bridge.set_target(x, z)
            time.sleep(0.05)
        bridge.set_target(0.0, 0.0)
        time.sleep(0.5)
        bridge.stop.set()
    threading.Thread(target=feeder, daemon=True).start()
    bridge.loop()


def run_listen(bridge, seconds):
    bridge.log('listen only for %.0f s: nothing is sent' % seconds)
    bridge.stop.wait(seconds)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['ros', 'pulse', 'listen'], nargs='?', default='ros')
    p.add_argument('--pulse', type=float, nargs=3, metavar=('X', 'Z', 'SECONDS'), default=(0.0, 0.0, 1.0))
    p.add_argument('--listen-seconds', type=float, default=10.0)
    p.add_argument('--topic', default='/cmd_vel')
    p.add_argument('--host', default=URI_HOST)
    p.add_argument('--port', type=int, default=URI_PORT)
    p.add_argument('--accid', default=ACCID)
    p.add_argument('--max-x', type=float, default=0.2, help='m/s, hard ceiling 0.5')
    p.add_argument('--max-z', type=float, default=0.5, help='rad/s, hard ceiling 1.0')
    p.add_argument('--timeout', type=float, default=0.3, help='watchdog seconds')
    p.add_argument('--rate', type=float, default=10.0, help='send rate Hz')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--verbose', action='store_true', help='also log zero commands')
    p.add_argument('--log', default=os.path.expanduser('~/tron_bridge/bridge.log'))
    args = p.parse_args(argv)
    args.max_x = min(abs(args.max_x), 0.5)
    args.max_z = min(abs(args.max_z), 1.0)
    args.timeout = min(max(args.timeout, 0.1), 1.0)
    args.rate = min(max(args.rate, 2.0), 50.0)
    if args.log:
        os.makedirs(os.path.dirname(args.log), exist_ok=True)

    bridge = Bridge(args)
    signal.signal(signal.SIGINT, bridge.shutdown)
    signal.signal(signal.SIGTERM, bridge.shutdown)
    bridge.connect()
    try:
        if args.mode == 'listen':
            run_listen(bridge, args.listen_seconds)
            return 0
        bridge.zero()
        if args.mode == 'pulse':
            run_pulse(bridge)
        else:
            run_ros(bridge)
    finally:
        if args.mode != 'listen':
            bridge.zero(5)
        if bridge.ws:
            bridge.ws.close()
        bridge.log('bridge exited')
    return 0


if __name__ == '__main__':
    sys.exit(main())
