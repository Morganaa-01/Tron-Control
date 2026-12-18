#!/usr/bin/env python3
"""Safe /cmd_vel -> TRON1 motion host bridge (WebSocket ws://10.192.1.2:5000).

This is the ONLY program in the project that sends motion commands to the robot. Everything else
(move_base, the guard, the GUI) only publishes /cmd_vel; this bridge decides what really reaches
the LimX motion controller, and it is written so that every failure ends in "send zero".

Where it runs and why:
  It runs ON THE ROBOT (Jetson, 10.192.1.3), next to the ROS master. If the Wi-Fi between the Dell
  and the robot drops, /cmd_vel stops arriving here, the watchdog fires and the robot stops. (If it
  ran on the Dell, a Wi-Fi drop would leave the last speed active on the robot.)

Safety rules built in:
  * only `request_twist` is sent, plus two opt-in requests (enable odometry; walk mode while already
    walking); never stand / sit / stair / e-stop / recover,
  * speeds are clamped (default 0.2 m/s forward/back, 0.5 rad/s turn); sideways y is always 0,
  * motion only while the robot reports a fresh (<1 s) status that is not DAMPING / sitting / error,
  * watchdog: if no fresh /cmd_vel for --timeout seconds (default 0.3 s) it sends 0,
  * zero is sent on start, on Ctrl+C / SIGTERM and before exit,
  * request_twist is streamed at 30 Hz (LimX SDK guide: 30 Hz or more; wheel-foot x is m/s),
  * optional --odom (request_enable_odom) and --walk-mode-first (request_walk_mode, only while WALK),
  * optional start threshold (--min-x), dead bands, and a fence (--fence 3: motion locked for good
    if the robot's own odometry gets more than 3 m from where the bridge started),
  * --dry-run never opens the WebSocket; it prints what it would send.

Modes:
  ros    subscribe /cmd_vel (default)
  pulse  no ROS: send one short constant command, e.g. --pulse 0.1 0 1.0  (x m/s, z rad/s, seconds)
  listen connect and print what the motion host sends; sends nothing at all

File layout:
  1. constants (robot id, address, status words that block motion)
  2. MiniWebSocket - a tiny WebSocket client (the robot has no extra Python packages)
  3. Bridge - all safety state and decisions (status gate, fence, drift / foreign motion, watchdog)
  4. run_ros / run_pulse / run_listen - the three modes
  5. main() - command line options and their hard ceilings

Python 3.8, standard library (+ rospy for the ros mode). Every sent/received message is logged.
"""

import argparse
import base64
import json
import math
import os
import signal
import socket
import struct
import sys
import threading
import time
import uuid

# ---------------------------------------------------------------------------------------------------
# 1. Constants
# ---------------------------------------------------------------------------------------------------
# Robot serial number: the LimX API wants it in every request ("accid").
ACCID = 'WF_TRON1A_441'
# Motion host = the LimX controller computer inside the robot (not the Jetson).
URI_HOST, URI_PORT = '10.192.1.2', 5000
# The motion host sends notify_robot_info about 3 times a second. Seen on 2026-12-14 while sitting:
# {"status": "DAMPING", "imu": "OK", "motor": "OK", "battery": "65", "sw_version": "robot-tron1-r-3.5.10..."}
STATUS_MAX_AGE = 1.0
# Statuses in which the robot must not be driven (DAMPING = motors limp / sitting).
BLOCKED_STATUS = {'DAMPING'}
# The only non-twist requests the bridge may send (see send_request). Anything else raises.
ALLOWED_REQUESTS = {'request_enable_odom', 'request_walk_mode'}
# Status words that also block motion: e-stop, error, fall, sit, damping, calibration, preparing.
BLOCKED_WORDS = ('EMG', 'ERR', 'FALL', 'SIT', 'DAMP', 'ZERO', 'CALIB', 'PREPAR')


# ---------------------------------------------------------------------------------------------------
# 2. Minimal WebSocket client
# ---------------------------------------------------------------------------------------------------
# The robot's Python has no websocket package and we do not install anything on it, so this is
# a small hand-written client with only what the LimX JSON API needs.
class MiniWebSocket:
    """Tiny RFC 6455 text-frame client (masking, ping/pong, close). Enough for the LimX JSON API."""

    def __init__(self, host, port, on_text, log, timeout=3.0):
        """Open the TCP connection and do the HTTP "Upgrade: websocket" handshake.

        Raises ConnectionError if the motion host does not answer "101 Switching Protocols".
        After the handshake a background thread (_read_loop) receives the robot's messages.
        """
        self.host, self.port, self.on_text, self.log = host, port, on_text, log
        self.sock = socket.create_connection((host, port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        request = (
            'GET / HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
            'Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n'
        ) % (host, port, key)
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
        """Send one complete (FIN) frame. Client frames must be masked (RFC 6455 section 5.3).

        The lock keeps frames from the 30 Hz send loop and pong replies from the reader thread
        from interleaving on the socket.
        """
        # First byte: FIN bit + opcode. Second byte: MASK bit + payload length (7, 16 or 64 bit).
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
        """Send one JSON text message; fails loudly if the socket is already closed."""
        if not self.open:
            raise ConnectionError('websocket is closed')
        self._send_frame(0x1, text.encode())

    def _recv_exact(self, n):
        """Return exactly n bytes, reading more from the socket when the buffer is short."""
        while len(self.buffer) < n:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError('connection closed')
            self.buffer += chunk
        data, self.buffer = self.buffer[:n], self.buffer[n:]
        return data

    def _read_loop(self):
        """Background thread: decode incoming frames and pass complete text messages to on_text.

        Handles ping (answers pong), close, and fragmented messages. Any socket error ends the loop
        and marks the connection closed; the send loop then notices `open == False` and stops the bridge.
        """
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
                # Opcodes: 0x9 ping -> answer pong (0xA); 0x8 close; 0x0/0x1/0x2 continuation/text/binary.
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
        """Send a normal close frame (code 1000) if still open, then close the socket. Never raises."""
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


# ---------------------------------------------------------------------------------------------------
# 3. Bridge: safety state and decisions
# ---------------------------------------------------------------------------------------------------
# Drift warning: the robot rolls faster than DRIFT_SPEED for DRIFT_SECONDS while we command zero.
DRIFT_SPEED = 0.05  # m/s while the command is zero
DRIFT_SECONDS = 2.0
# 1.6.2: faster than navigation ever commands (max 0.3 m/s) -> someone drives with the remote, or the
# robot moves by itself. Either way navigation must not go on: lock motion until a new goal.
FOREIGN_SPEED = 0.40
FOREIGN_SECONDS = 0.5


def clamp(value, limit):
    """Limit value to [-limit, +limit]. NaN becomes 0.0, so a broken command can never become motion."""
    if value != value:  # NaN
        return 0.0
    return max(-limit, min(limit, float(value)))


class Bridge:
    """All safety state of the bridge and every decision about what is sent to the robot.

    Threads that touch this object:
      * the send loop (loop) - 30 Hz, the only place that sends request_twist,
      * the WebSocket reader (received) - robot status, odometry, clock offset,
      * ROS callbacks (set_target, localization, new goals).
    Shared values are read and written under state_lock.
    """

    foreign_since = None  # class defaults: tests build a Bridge without __init__
    foreign_locked = False

    def __init__(self, args):
        """Start in the safest state: target zero, no status, no odometry, not localized."""
        self.args = args
        self.log_file = open(args.log, 'a', buffering=1) if args.log else None
        self.ws = None
        self.target = (0.0, 0.0)
        self.last_cmd = 0.0  # monotonic time of the last fresh command
        self.state_lock = threading.Lock()
        self.stop = threading.Event()
        self.sent_zero_after_timeout = False
        self.robot_status, self.status_time = '', -1e9
        self.blocked_reason = ''
        self.moving_sent = 0
        self.last_odom_log = -1e9
        self.clock_offset = None  # motion host clock minus ours, in ms
        self.fence_origin = None  # odom x, y where the bridge started
        self.odom_xy, self.odom_time = (0.0, 0.0), -1e9
        self.fence_tripped = False
        self.fence_radius = args.fence  # --fence-per-goal changes it for every new goal
        self.localized, self.loc_time = False, -1e9
        self.drift_since = None  # monotonic time the robot started moving while we command zero
        self.drift_warned = False
        self.foreign_since = None
        self.foreign_locked = False

    def stamp(self):
        """Millisecond timestamp in the motion host's clock (it may differ from this computer)."""
        with self.state_lock:
            offset = self.clock_offset or 0.0
        return int(time.time() * 1000.0 + offset)

    def log(self, text):
        """Print one time-stamped line and append it to the log file (TRON Control shows this log)."""
        line = '%s %s' % (time.strftime('%H:%M:%S'), text)
        print(line, flush=True)
        if self.log_file:
            self.log_file.write(line + '\n')

    def received(self, text):
        """Handle one message from the motion host (called from the WebSocket reader thread).

        * every message: learn the motion host's clock offset from its timestamp,
        * notify_odom: update the robot position (fence) and check drift / foreign motion,
        * notify_robot_info: update the robot status (WALK, DAMPING, ...) and the battery warning,
        * anything else: just log it (answers to our requests, errors).
        """
        try:
            message = json.loads(text)
        except ValueError:
            message = {}
        stamp = message.get('timestamp') if isinstance(message, dict) else None
        # The motion host's clock is not synchronised with the Jetson (seen: +234 s). Requests with a
        # "wrong" timestamp are ignored by LimX, so we send timestamps in the motion host's clock.
        if isinstance(stamp, (int, float)) and stamp > 1e12:
            offset = stamp - time.time() * 1000.0
            with self.state_lock:
                first = self.clock_offset is None
                # keep the smallest offset seen: transport delay only ever adds to it
                self.clock_offset = offset if first else min(self.clock_offset, offset)
            if first:
                self.log(
                    'motion host clock differs from this computer by %+.0f ms; '
                    'request timestamps follow the motion host clock' % offset
                )
        if message.get('title') == 'notify_odom':
            now = time.monotonic()
            data = message.get('data') or {}
            position = data.get('pose_position')
            if isinstance(position, (list, tuple)) and len(position) >= 2:
                with self.state_lock:
                    if self.fence_origin is None:
                        self.fence_origin = (float(position[0]), float(position[1]))
                        self.log(
                            'fence centre set at odom x=%.2f y=%.2f (radius %.1f m)'
                            % (self.fence_origin + (self.fence_radius,))
                        )
                    self.odom_xy = (float(position[0]), float(position[1]))
                    self.odom_time = now
            # Robot-reported speed: used for the drift warning and the foreign-motion lock.
            self.check_drift(data.get('twist_linear'), now)
            # Odometry arrives often; log it only twice a second to keep the log readable.
            if now - self.last_odom_log >= 0.5:
                self.last_odom_log = now
                self.log(
                    'odom: twist_linear=%s twist_angular=%s position=%s'
                    % (data.get('twist_linear'), data.get('twist_angular'), data.get('pose_position'))
                )
            return
        if message.get('title') == 'notify_robot_info':
            data = message.get('data') or {}
            status = str(data.get('status', ''))
            with self.state_lock:
                changed = status != self.robot_status
                self.robot_status, self.status_time = status, time.monotonic()
            if changed:
                self.log(
                    'robot status: %s (battery %s%%, sw %s)'
                    % (status, data.get('battery'), data.get('sw_version'))
                )
            self.check_battery(data.get('battery'))
            return
        self.log('<< ' + text[:500])

    def check_battery(self, value):
        """BATTERY LOW once at <= 25 % and once more at <= 20 % (TRON1 sits down by itself at ~19 %
        and its wifi drops). TRON Control shows it as a pop-up."""
        try:
            pct = float(value)
        except (TypeError, ValueError):
            return
        level = 20 if pct <= 20 else (25 if pct <= 25 else None)
        warned = getattr(self, 'battery_warned', None)
        if level is not None and (warned is None or level < warned):
            self.battery_warned = level
            self.log(
                'BATTERY LOW: %.0f%% -> finish the goal, sit the robot down and change the battery' % pct
            )
        elif level is None and pct >= 30:
            self.battery_warned = None  # new battery

    def motion_allowed(self, check_localization=True):
        """Motion only while the motion host reports a fresh, non-blocking status.

        check_localization=False is only for the walk-mode request at start-up: the
        localization topic is subscribed later (run_ros), and every twist is still gated on it."""
        with self.state_lock:
            status, age = self.robot_status, time.monotonic() - self.status_time
        # Gates, in order. The first "no" wins and its reason is logged once:
        #   1. fresh robot status, and not a blocking one (sitting, damping, error, ...)
        #   2. not locked by foreign motion (remote control / robot moving by itself)
        #   3. inside the fence (if --fence is on)
        #   4. localized on the map (if --require-localized)
        if age > STATUS_MAX_AGE:
            return False, 'no fresh robot status'
        if not status or status in BLOCKED_STATUS or any(w in status for w in BLOCKED_WORDS):
            return False, 'robot status %s' % (status or 'unknown')
        with self.state_lock:
            foreign = self.foreign_locked
        if foreign:
            return False, 'robot was moved by the remote / by itself; send a new goal to go on'
        if self.args.fence > 0:
            with self.state_lock:
                origin, xy, odom_age = self.fence_origin, self.odom_xy, time.monotonic() - self.odom_time
                tripped = self.fence_tripped
            if tripped:
                return False, 'fence tripped earlier; restart the bridge after checking the robot'
            if origin is None or odom_age > STATUS_MAX_AGE:
                return False, 'no fresh odometry for the fence'
            distance = math.hypot(xy[0] - origin[0], xy[1] - origin[1])
            with self.state_lock:
                radius = self.fence_radius
            if distance > radius:
                with self.state_lock:
                    self.fence_tripped = True
                self.log(
                    'FENCE: robot is %.2f m from the start (limit %.1f m) -> zero, motion locked'
                    % (distance, radius)
                )
                return False, 'outside the fence'
        if self.args.require_localized and check_localization:
            with self.state_lock:
                loc, loc_age = self.localized, time.monotonic() - self.loc_time
            if loc_age > 2.0:
                return False, 'no fresh localization status'
            if not loc:
                return False, 'robot is not localized on the map'
        return True, ''

    def check_drift(self, twist_linear, now):
        """Warn when the robot rolls although we command zero: the LimX balance controller has lost
        its zero calibration (fix: sit down, zero calibration, stand up). Only a warning; the
        robot's own controller is in charge of standing still."""
        if not isinstance(twist_linear, (list, tuple)) or len(twist_linear) < 2:
            return
        speed = math.hypot(float(twist_linear[0]), float(twist_linear[1]))
        self.check_foreign(speed, now)
        with self.state_lock:
            # "Commanding zero" = target is zero, or the watchdog has already zeroed a stale target.
            commanding_zero = self.target == (0.0, 0.0) or now - self.last_cmd > self.args.timeout
        if commanding_zero and speed > DRIFT_SPEED and self.robot_status == 'WALK':
            if self.drift_since is None:
                self.drift_since = now
            elif now - self.drift_since > DRIFT_SECONDS and not self.drift_warned:
                self.drift_warned = True
                self.log(
                    'DRIFT: robot rolls at %.2f m/s although the command is zero -> sit it down, '
                    'zero calibration, stand up again' % speed
                )
        else:
            self.drift_since = None
            if speed < DRIFT_SPEED / 2:
                self.drift_warned = False

    def check_foreign(self, speed, now):
        """Faster than FOREIGN_SPEED for FOREIGN_SECONDS: lock motion (the GUI cancels the goal)."""
        if speed > FOREIGN_SPEED:
            if self.foreign_since is None:
                self.foreign_since = now
            elif now - self.foreign_since > FOREIGN_SECONDS:
                with self.state_lock:
                    first = not self.foreign_locked
                    self.foreign_locked = True
                    self.target = (0.0, 0.0)
                if first:
                    self.log(
                        'FOREIGN MOTION: robot moves at %.2f m/s, faster than navigation commands '
                        '(remote control or the robot itself) -> zero, motion locked until a new goal' % speed
                    )
        else:
            self.foreign_since = None

    def new_goal(self, goal_distance=None):
        """--fence-per-goal: a new goal from the operator moves the fence to where the robot is now.

        Radius = goal distance + --fence-margin, at least --fence, at most --fence-max (unknown
        distance: --fence). A new goal is a deliberate human action, so it also clears a tripped fence."""
        a = self.args
        radius = (
            a.fence
            if goal_distance is None
            else min(a.fence_max, max(a.fence, goal_distance + a.fence_margin))
        )
        with self.state_lock:
            fresh = time.monotonic() - self.odom_time <= STATUS_MAX_AGE
            self.fence_origin = self.odom_xy if fresh else None  # None: set by the next odometry message
            self.fence_radius = radius
            was_tripped, self.fence_tripped = self.fence_tripped, False
            # The new goal is also the operator saying "go on" after a foreign-motion lock.
            self.foreign_locked, self.foreign_since = False, None
        self.log(
            'new goal%s: fence centre moved to the robot, radius %.1f m%s'
            % (
                '' if goal_distance is None else ' %.2f m away' % goal_distance,
                radius,
                ' (fence was tripped; cleared by the new goal)' if was_tripped else '',
            )
        )
        return radius

    def shape_speed(self, x):
        """The robot does not start below about 0.1-0.2 m/s: tiny commands become 0,
        small ones are raised to --min-x so the planner's slow commands still move it."""
        if abs(x) < self.args.deadband_x:
            return 0.0
        if abs(x) < self.args.min_x:
            return math.copysign(self.args.min_x, x)
        return x

    def connect(self):
        """Open the WebSocket to the motion host (skipped in --dry-run)."""
        if self.args.dry_run:
            self.log('DRY RUN: no websocket connection, nothing is sent to the robot')
            return
        self.ws = MiniWebSocket(self.args.host, self.args.port, self.received, self.log)
        self.log('connected to ws://%s:%d' % (self.args.host, self.args.port))

    def shape_turn(self, z):
        """Same idea for turning: tiny turn commands become 0, small ones are raised to --min-z."""
        if abs(z) < self.args.deadband_z:
            return 0.0
        if abs(z) < self.args.min_z:
            return math.copysign(self.args.min_z, z)
        return z

    def send_twist(self, x, z):
        """Shape, clamp and gate one command, then send it as request_twist.

        Order matters: first the dead band / start threshold, then the hard speed clamp, then the
        safety gate (motion_allowed). If the gate says no, zero is sent instead, so the motion host
        keeps receiving a steady 30 Hz stream either way.
        """
        x, z = clamp(self.shape_speed(x), self.args.max_x), clamp(self.shape_turn(z), self.args.max_z)
        # Zero is always allowed; only non-zero commands go through the safety gate.
        if (x or z) and self.ws is not None:
            allowed, why = self.motion_allowed()
            if not allowed:
                if why != self.blocked_reason:
                    self.log('motion blocked (%s): sending zero instead' % why)
                self.blocked_reason = why
                x = z = 0.0
            else:
                self.blocked_reason = ''
        message = {
            'accid': self.args.accid,
            'title': 'request_twist',
            'timestamp': self.stamp(),
            'guid': uuid.uuid4().hex,
            # x = forward m/s, z = turn rad/s, y (sideways) is always 0 for the wheel-legged TRON1.
            'data': {'x': round(x, 3), 'y': 0.0, 'z': round(z, 3)},
        }
        text = json.dumps(message)
        if self.ws is None:
            if self.args.verbose or x or z:
                self.log('would send >> ' + text)
            return
        self.ws.send_text(text)
        if x or z:
            self.moving_sent += 1
        # Log every 15th motion message (about twice a second at 30 Hz), not all of them.
        if self.args.verbose or ((x or z) and self.moving_sent % 15 == 1):
            self.log('>> twist x=%.3f z=%.3f (motion message #%d)' % (x, z, self.moving_sent))

    def send_request(self, title, data=None):
        """Only these non-twist requests exist in this bridge; none of them moves the robot by itself
        (walk mode is what the remote's L1+triangle does; we only use it when the robot already walks)."""
        if title not in ALLOWED_REQUESTS:
            raise ValueError('request not allowed: ' + title)
        message = {
            'accid': self.args.accid,
            'title': title,
            'timestamp': self.stamp(),
            'guid': uuid.uuid4().hex,
            'data': data or {},
        }
        text = json.dumps(message)
        if self.ws is None:
            self.log('would send >> ' + text)
            return
        self.ws.send_text(text)
        self.log('>> ' + text)

    def zero(self, times=3):
        """Send a zero twist a few times (start-up and exit). Stops quietly if the socket is gone."""
        for _ in range(times):
            try:
                self.send_twist(0.0, 0.0)
            except (OSError, ConnectionError) as error:
                self.log('could not send zero: %s' % error)
                return
            time.sleep(0.05)

    def set_target(self, x, z):
        """Store the newest command and its time; the send loop picks it up (watchdog uses the time)."""
        with self.state_lock:
            self.target = (float(x), float(z))
            self.last_cmd = time.monotonic()

    def loop(self):
        """Send at --rate Hz: the latest command while fresh, otherwise zero."""
        period = 1.0 / self.args.rate
        next_time = time.monotonic()
        while not self.stop.is_set():
            with self.state_lock:
                age = time.monotonic() - self.last_cmd
                x, z = self.target
            # Watchdog: a command older than --timeout is treated as zero. Log only the first time.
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
            # Fixed-rate scheduling: aim at absolute times so the rate does not slowly drift.
            next_time += period
            delay = next_time - time.monotonic()
            if delay < -period:  # fell behind (slow host): resynchronise
                next_time, delay = time.monotonic(), 0.0
            self.stop.wait(max(delay, 0.0))

    def shutdown(self, *_):
        """Signal handler (Ctrl+C / SIGTERM): end the send loop; main() then sends zero."""
        if not self.stop.is_set():
            self.log('stopping: sending zero')
        self.stop.set()


# ---------------------------------------------------------------------------------------------------
# 4. Modes
# ---------------------------------------------------------------------------------------------------
def run_ros(bridge):
    """Default mode: follow /cmd_vel from ROS.

    Subscribes to:
      * --topic (/cmd_vel)            -> the command to send,
      * --loc-topic (/tron/loc_status) -> with --require-localized: motion only while localized,
      * /tron/pose + /move_base/goal   -> with --fence-per-goal: move the fence for every new goal.
    Then runs the send loop in this thread until stopped.
    """
    import rospy
    from geometry_msgs.msg import Twist

    # disable_signals: our own SIGINT/SIGTERM handler (Bridge.shutdown) must run, not rospy's.
    rospy.init_node('tron_cmd_bridge', disable_signals=True)

    def callback(msg):
        """New /cmd_vel: keep only forward speed (x) and turn rate (z); sideways is never used."""
        bridge.set_target(msg.linear.x, msg.angular.z)

    rospy.Subscriber(bridge.args.topic, Twist, callback, queue_size=1)
    if bridge.args.require_localized:
        from std_msgs.msg import String

        def on_loc(msg):
            """Localizer status (JSON in a String): remember localized yes/no and when it arrived."""
            try:
                ok = bool(json.loads(msg.data).get('localized'))
            except ValueError:
                ok = False
            with bridge.state_lock:
                if ok != bridge.localized:
                    bridge.log('localization: %s' % ('OK' if ok else 'LOST -> motion blocked'))
                bridge.localized, bridge.loc_time = ok, time.monotonic()

        rospy.Subscriber(bridge.args.loc_topic, String, on_loc, queue_size=5)
    if bridge.args.fence > 0 and bridge.args.fence_per_goal:
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from move_base_msgs.msg import MoveBaseActionGoal

        pose = {'xy': None, 't': -1e9}

        def on_pose(msg):
            """Remember the latest localized pose; used to measure how far a new goal is."""
            pose['xy'] = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            pose['t'] = time.monotonic()

        def on_goal(msg):
            """A new move_base goal: re-centre the fence on the robot (radius from the goal distance)."""
            g = msg.goal.target_pose.pose.position
            dist = None
            if pose['xy'] is not None and time.monotonic() - pose['t'] < 5.0:
                dist = math.hypot(g.x - pose['xy'][0], g.y - pose['xy'][1])
            bridge.new_goal(dist)

        rospy.Subscriber(bridge.args.pose_topic, PoseWithCovarianceStamped, on_pose, queue_size=2)
        rospy.Subscriber('/move_base/goal', MoveBaseActionGoal, on_goal, queue_size=2)
    bridge.log(
        'listening on %s; limits x<=%.2f m/s z<=%.2f rad/s, timeout %.2f s'
        % (bridge.args.topic, bridge.args.max_x, bridge.args.max_z, bridge.args.timeout)
    )
    bridge.loop()
    rospy.signal_shutdown('bridge stopped')


def run_pulse(bridge):
    """Test mode without ROS: send one constant command for a few seconds (max 3 s), then zero.

    A feeder thread plays the role of /cmd_vel; all the normal gates and clamps still apply.
    """
    x, z, seconds = bridge.args.pulse
    if seconds <= 0 or seconds > 3.0:
        raise SystemExit('pulse length must be between 0 and 3 s')
    bridge.log(
        'pulse: x=%.3f m/s z=%.3f rad/s for %.2f s (after clamping)'
        % (clamp(x, bridge.args.max_x), clamp(z, bridge.args.max_z), seconds)
    )
    end = time.monotonic() + seconds

    def feeder():
        """Refresh the target every 50 ms (keeps the watchdog happy), then zero and stop."""
        while time.monotonic() < end and not bridge.stop.is_set():
            bridge.set_target(x, z)
            time.sleep(0.05)
        bridge.set_target(0.0, 0.0)
        time.sleep(0.5)
        bridge.stop.set()

    threading.Thread(target=feeder, daemon=True).start()
    bridge.loop()


def run_listen(bridge, seconds):
    """Listen-only mode: connect, log what the robot reports for a while, send nothing."""
    bridge.log('listen only for %.0f s: nothing is sent' % seconds)
    bridge.stop.wait(seconds)


# ---------------------------------------------------------------------------------------------------
# 5. Command line
# ---------------------------------------------------------------------------------------------------
def main(argv=None):
    """Parse options, apply hard ceilings, run the chosen mode, and always send zero at the end.

    The hard ceilings below protect against a typo on the command line: whatever is passed,
    the bridge never goes above 0.5 m/s, 1.0 rad/s, a 1 s watchdog or a 40 m fence.
    """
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
    p.add_argument('--rate', type=float, default=30.0, help='send rate Hz (LimX: 30 Hz or more)')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--odom', action='store_true', help='ask the robot to stream its odometry (no motion)')
    p.add_argument(
        '--min-x',
        type=float,
        default=0.0,
        help='m/s: forward commands between --deadband-x and this are raised to this (robot start threshold)',
    )
    p.add_argument('--deadband-x', type=float, default=0.03, help='m/s: smaller forward commands become 0')
    p.add_argument('--deadband-z', type=float, default=0.02, help='rad/s: smaller turn commands become 0')
    p.add_argument(
        '--min-z',
        type=float,
        default=0.0,
        help='rad/s: turn commands between --deadband-z and this are raised to this',
    )
    p.add_argument(
        '--require-localized',
        action='store_true',
        help='ros mode: move only while --loc-topic reports localized=true (fresh within 2 s)',
    )
    p.add_argument('--loc-topic', default='/tron/loc_status')
    p.add_argument(
        '--fence',
        type=float,
        default=0.0,
        help='m: lock motion if the robot odometry gets farther than this from where the bridge '
        'started (0 = off; turns on --odom)',
    )
    p.add_argument(
        '--fence-per-goal',
        action='store_true',
        help='ros mode: every new /move_base/goal moves the fence centre to the robot and sets the '
        'radius to goal distance + --fence-margin (between --fence and --fence-max)',
    )
    p.add_argument('--fence-margin', type=float, default=1.5)
    p.add_argument('--fence-max', type=float, default=8.0)
    p.add_argument('--pose-topic', default='/tron/pose')
    p.add_argument(
        '--walk-mode-first',
        action='store_true',
        help='send request_walk_mode once before moving, only if the robot already reports WALK',
    )
    p.add_argument('--verbose', action='store_true', help='also log zero commands')
    p.add_argument('--log', default=os.path.expanduser('~/tron_bridge/bridge.log'))
    args = p.parse_args(argv)
    # Hard ceilings: no command line value can go above these.
    args.max_x = min(abs(args.max_x), 0.5)
    args.max_z = min(abs(args.max_z), 1.0)
    args.timeout = min(max(args.timeout, 0.1), 1.0)
    args.min_x = min(abs(args.min_x), args.max_x)
    args.deadband_x = min(abs(args.deadband_x), 0.2)
    args.deadband_z = min(abs(args.deadband_z), 0.1)
    args.min_z = min(abs(args.min_z), args.max_z)
    args.fence = max(0.0, args.fence)
    # 1.6.9 (Morgana, 2026-12-18): one goal across the whole Campus Heart, with detours around a
    # blocked way -> ceilings 40 m / margin 8 m. The place decides (place.yaml fence_max/fence_margin);
    # the lab keeps 8 m / 1.5 m. Virtual walls, localization gate, guard and speed limits are unchanged.
    args.fence_max = min(max(args.fence_max, args.fence), 40.0)
    args.fence_margin = min(max(args.fence_margin, 0.5), 8.0)
    if args.fence > 0:
        args.odom = True
    args.rate = min(max(args.rate, 30.0), 50.0)  # LimX SDK guide 5.5.3.1: request_twist at >= 30 Hz
    if args.log:
        os.makedirs(os.path.dirname(args.log), exist_ok=True)

    bridge = Bridge(args)
    signal.signal(signal.SIGINT, bridge.shutdown)
    signal.signal(signal.SIGTERM, bridge.shutdown)
    bridge.connect()
    try:
        if args.odom:
            bridge.send_request('request_enable_odom', {'enable': True})
        # Optional walk-mode request: only if the robot ALREADY walks (stands up by remote). The bridge
        # never makes the robot stand up by itself; if it is not walking we stop here and move nothing.
        if args.walk_mode_first and args.mode != 'listen':
            time.sleep(1.0)  # get a fresh status first
            allowed, why = bridge.motion_allowed(check_localization=False)
            if bridge.ws is not None and (not allowed or bridge.robot_status != 'WALK'):
                bridge.log(
                    'walk mode request skipped: robot is not walking (%s); nothing will move'
                    % (why or bridge.robot_status)
                )
                return 1
            bridge.send_request('request_walk_mode')
            time.sleep(1.0)
        if args.mode == 'listen':
            run_listen(bridge, args.listen_seconds)
            return 0
        bridge.zero()
        if args.mode == 'pulse':
            run_pulse(bridge)
        else:
            run_ros(bridge)
    finally:
        # Whatever happened (normal end, Ctrl+C, exception): stop the robot before exiting.
        if args.mode != 'listen':
            bridge.zero(5)
        if bridge.ws:
            bridge.ws.close()
        bridge.log('bridge exited')
    return 0


if __name__ == '__main__':
    sys.exit(main())
