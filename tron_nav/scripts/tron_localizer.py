#!/usr/bin/env python3
"""TRON1 2D localizer: scan-to-map matching on top of FAST-LIO odometry.

Why: the LimX localization (FAST-LIO-Localization-QN) relies on ScanContext,
which ignores the newest 30 keys (NUM_EXCLUDE_RECENT). A small room map has
fewer keyframes than that (our lab map: 20), so it can never match. AMCL is
not installed on the robot. This node needs only numpy + scipy.

How:
* Map: map_server yaml/pgm -> likelihood field (Gaussian of the distance to
  the nearest occupied cell).
* Start: RViz "2D Pose Estimate" (/initialpose) = where the robot really is
  (point A). A correlative search (+-0.7 m, +-25 deg) snaps it onto the map.
  /tron/global_localize (std_msgs/Empty) searches the whole map instead.
* Tracking: FAST-LIO odometry is very accurate over metres. Every 0.5 s a
  small search (+-0.15 m, +-4 deg) corrects the drift if the match is good.
* Output: TF map -> odom (20 Hz) and /tron/loc_status (JSON string).
  Until a pose is accepted, map -> odom is identity and localized=false.
"""

import json
import math
import os
import threading
import time
from collections import deque

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry

try:
    from scipy.ndimage import distance_transform_edt
except ImportError:  # e.g. the Dell has no scipy: exact enough up to max_m
    distance_transform_edt = None
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Empty, String
from visualization_msgs.msg import Marker, MarkerArray


# ---------------------------------------------------------------------------------------------------
# Map loading and 2D pose math (pure functions)
# ---------------------------------------------------------------------------------------------------
def read_pgm(path):
    """Read a binary (P5) PGM map image -> float array 0..1 (0 = black, 1 = white).
    Small hand-written reader so the robot needs no image library.
    """
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos : pos + 1].isspace():
            pos += 1
        if data[pos : pos + 1] == b'#':
            while data[pos : pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while not data[pos : pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    pos += 1
    if tokens[0] != b'P5':
        raise ValueError('only binary PGM (P5) maps are supported')
    w, h, maxv = int(tokens[1]), int(tokens[2]), int(tokens[3])
    img = np.frombuffer(data[pos : pos + w * h], dtype=np.uint8).reshape(h, w)
    return img.astype(np.float64) / maxv


def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """2D pose composition a (+) b; poses are (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    """Inverse of a 2D pose: inverse(a) (+) a = identity."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def distance_to_occupied(occ, res, max_m=0.6):
    """Metres from every cell to the nearest occupied cell (capped at max_m)."""
    if distance_transform_edt is not None:
        return distance_transform_edt(~occ) * res
    # Fallback without scipy: shift the occupancy grid by every offset within max_m.
    r = int(math.ceil(max_m / res))
    h, w = occ.shape
    pad = np.pad(occ, r)
    dist = np.full(occ.shape, max_m)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            d = math.hypot(dx, dy) * res
            if d < max_m:
                hit = pad[r + dy : r + dy + h, r + dx : r + dx + w]
                np.minimum(dist, np.where(hit, d, max_m), out=dist)
    return dist


class LikelihoodMap:
    """The map as a "likelihood field": every cell holds how close it is to a wall (1 on a wall,
    falling off with a Gaussian of width sigma). A pose is good if the scan points land on high values.
    """

    def __init__(self, yaml_path, sigma):
        """Load map_server yaml + pgm, mark occupied / free cells and build the field."""
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(yaml_path), img_path)
        img = read_pgm(img_path)
        occ_p = img if meta.get('negate', 0) else 1.0 - img
        # Image row 0 is the top (max y); flip so array row 0 = map min y.
        self.occ = np.flipud(occ_p > meta.get('occupied_thresh', 0.65))  # row 0 = min y
        self.free = np.flipud(occ_p < meta.get('free_thresh', 0.196))
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        dist = distance_to_occupied(self.occ, self.res)
        self.field = np.exp(-(dist**2) / (2 * sigma**2)).astype(np.float32)
        self.h, self.w = self.field.shape

    def score(self, pts, poses):
        """pts: Nx2 endpoints in body frame. poses: Kx3. Returns K mean scores."""
        out = np.empty(len(poses), dtype=np.float64)
        # Process poses in blocks of 4096 to bound memory (poses x points matrix).
        for i0 in range(0, len(poses), 4096):
            P = poses[i0 : i0 + 4096]
            c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
            x = P[:, 0:1] + c * pts[None, :, 0] - s * pts[None, :, 1]
            y = P[:, 1:2] + s * pts[None, :, 0] + c * pts[None, :, 1]
            ix = ((x - self.ox) / self.res).astype(np.int32)
            iy = ((y - self.oy) / self.res).astype(np.int32)
            ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
            v = np.zeros(ix.shape, dtype=np.float32)
            v[ok] = self.field[iy[ok], ix[ok]]
            # Points outside the map count as 0. Score = mean field value (0..1).
            out[i0 : i0 + 4096] = v.mean(axis=1)
        return out

    def search(self, pts, center, xy_half, xy_step, yaw_half, yaw_step):
        """Brute-force grid search around `center`: +-xy_half in x and y, +-yaw_half in yaw.
        Returns (best pose, its score). Small windows are fast (tracking); large ones for start-up.
        """
        d = np.arange(-xy_half, xy_half + 1e-9, xy_step)
        a = np.arange(-yaw_half, yaw_half + 1e-9, yaw_step)
        X, Y, A = np.meshgrid(center[0] + d, center[1] + d, center[2] + a, indexing='ij')
        poses = np.c_[X.ravel(), Y.ravel(), A.ravel()]
        sc = self.score(pts, poses)
        k = int(np.argmax(sc))
        return tuple(poses[k]), float(sc[k])

    def free_cells(self, step_m):
        """Centres of free map cells on a step_m grid (candidate positions for the global search)."""
        k = max(1, int(round(step_m / self.res)))
        iy, ix = np.nonzero(self.free[::k, ::k])
        return np.c_[self.ox + (ix * k + 0.5) * self.res, self.oy + (iy * k + 0.5) * self.res]


def angle_diff(a, b):
    """Absolute angle difference, wrapped (0..pi)."""
    return abs(wrap(a - b))


# ---------------------------------------------------------------------------------------------------
# Decisions (pure functions, unit-tested without ROS)
# ---------------------------------------------------------------------------------------------------
def decide_global(
    places, current, localized, min_score, track_score, margin, near_xy=0.5, near_yaw=math.radians(20)
):
    """What to do with a whole-map search (④). Pure function (tested without ROS).

    places:  [(score, (x, y, yaw)), ...] best distinct candidates, any order.
    current: (score, (x, y, yaw)) of the current estimate refined on the same scan, or None.
    Returns (action, score, pose, text); action is 'accept', 'keep', 'ambiguous' or 'failed'.

    A good current pose is never thrown away: the lab has look-alike places, so a search that
    cannot decide (or that finds the place where the robot already is) keeps the current pose.
    """
    places = sorted(places, key=lambda c: -c[0])
    if localized and current is not None and current[0] >= track_score:
        csc, cpose = current
        if places:
            bsc, bpose = places[0]
            near = (
                math.hypot(bpose[0] - cpose[0], bpose[1] - cpose[1]) < near_xy
                and angle_diff(bpose[2], cpose[2]) < near_yaw
            )
            if near or csc >= bsc - margin:
                return (
                    'keep',
                    csc,
                    cpose,
                    'KEPT: the global search agrees with the current pose (score %.2f)' % csc,
                )
        else:
            return (
                'keep',
                csc,
                cpose,
                'KEPT: global search found nothing, current pose kept (score %.2f)' % csc,
            )
    if not places:
        return 'failed', 0.0, None, 'global search failed (no candidates)'
    bsc, bpose = places[0]
    cand_text = '; '.join(
        'x %.1f y %.1f %.0f deg (%.2f)' % (q[0], q[1], math.degrees(q[2]), c) for c, q in places
    )
    # No good current pose. Best place too weak -> fail (or keep a weak current pose).
    if bsc < min_score:
        if localized and current is not None:
            return (
                'keep',
                current[0],
                current[1],
                'KEPT: global search failed (best %.2f), current pose kept' % bsc,
            )
        return 'failed', bsc, None, 'global search failed (score %.2f)' % bsc
    # Two places almost equally good -> do not guess.
    if len(places) > 1 and places[1][0] > bsc - margin:
        if localized and current is not None:
            return (
                'keep',
                current[0],
                current[1],
                'KEPT: global search ambiguous, current pose kept. Candidates: ' + cand_text,
            )
        return (
            'ambiguous',
            bsc,
            None,
            (
                'AMBIGUOUS: several places look alike - use Kezdopont or a 2D Pose Estimate. '
                'Candidates: ' + cand_text
            ),
        )
    return 'accept', bsc, bpose, 'localized by global search - CHECK in RViz that it is right'


def merge_scans(scans, max_move=0.10, max_turn=math.radians(5)):
    """Merge scans [(pts Nx2 body, odom pose of body), ...] into the frame of the LAST one.

    The MID-360 scans a non-repeating pattern, so a few scans taken while the robot stands give a
    much denser outline than one (1.6.2: more reliable 2D Pose Estimate and global search).
    Scans taken more than max_move / max_turn away from the last one are skipped."""
    last_pts, last_ob = scans[-1]
    out = [last_pts]
    inv_last = inverse(last_ob)
    for pts, ob in scans[:-1]:
        rel = compose(inv_last, ob)  # earlier body pose in the last body frame
        if math.hypot(rel[0], rel[1]) > max_move or abs(rel[2]) > max_turn:
            continue
        c, s_ = math.cos(rel[2]), math.sin(rel[2])
        out.append(np.c_[rel[0] + c * pts[:, 0] - s_ * pts[:, 1], rel[1] + s_ * pts[:, 0] + c * pts[:, 1]])
    return np.vstack(out)


def init_window(cov_xx, cov_yawyaw):
    """Search half-window (xy metres, yaw radians) for an initial pose, from its covariance.

    RViz's 2D Pose Estimate sends a large covariance (0.25 m^2) or none: the wide default window
    (+-0.7 m, +-25 deg). A confident start pose (TRON Control "Kezdopont", sigma 0.15 m / 7.5 deg)
    gets a narrow window (2 sigma), so it cannot snap onto a look-alike place nearby."""
    if 0.0 < cov_xx < 0.05:
        xy = min(0.7, max(0.1, 2.0 * math.sqrt(cov_xx)))
        yaw = math.radians(25)
        if 0.0 < cov_yawyaw:
            yaw = min(math.radians(25), max(math.radians(5), 2.0 * math.sqrt(cov_yawyaw)))
        return xy, yaw
    return 0.7, math.radians(25)


# ---------------------------------------------------------------------------------------------------
# ROS node
# ---------------------------------------------------------------------------------------------------
class Localizer:
    """ROS node: keeps the map -> odom transform so that map -> body is the robot's true map pose.

    State: map_T_odom (the correction), localized (bool), score (last match quality).
    Inputs:  /tron/odom (from tron_scan_odom), /tron/scan, /initialpose, /tron/global_localize.
    Outputs: TF map->odom, /tron/loc_status (latched JSON), /tron/pose, /tron/loc_marker (RViz).
    """

    def __init__(self):
        """Read parameters and the map, set up subscribers, publishers and timers."""
        self.map_frame = rospy.get_param('~map_frame', 'map')
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        # Replay of the 14 Dec lab drive: correct pose scores 0.6-0.8, wrong candidates <= 0.50
        self.min_score = rospy.get_param('~min_score', 0.55)  # accept a start pose
        self.track_score = rospy.get_param('~track_score', 0.50)  # accept a tracking correction
        self.lost_score = rospy.get_param('~lost_score', 0.25)  # below this for long -> lost
        self.max_beams = int(rospy.get_param('~max_beams', 360))
        # Global: runner-up this close -> ask
        self.ambiguity_margin = rospy.get_param('~ambiguity_margin', 0.05)
        # Largest per-update correction accepted while tracking. Must exceed what the +-0.15 m search can
        # find, otherwise drift above the limit is never corrected (was a fixed 0.12 m before 1.6.1).
        self.max_jump = rospy.get_param('~max_jump', 0.20)
        yaml_path = rospy.get_param('~map_yaml')
        self.map = LikelihoodMap(yaml_path, rospy.get_param('~sigma', 0.10))
        rospy.loginfo(
            'tron_localizer: map %s (%dx%d, %.2f m)', yaml_path, self.map.w, self.map.h, self.map.res
        )
        self.lock = threading.Lock()
        self.map_T_odom = (0.0, 0.0, 0.0)
        self.localized = False
        self.score = 0.0
        self.bad_since = None
        self.odoms = deque(maxlen=200)  # (t, x, y, yaw) odom -> body
        self.scan = None
        self.pending_init = None
        self.pending_global = False
        self.gather = []  # scans collected for an init / global search (merged)
        self.init_scans = int(rospy.get_param('~init_scans', 3))
        self.global_scans = int(rospy.get_param('~global_scans', 5))
        self.last_track = 0.0
        self.tfb = tf2_ros.TransformBroadcaster()
        self.pub_status = rospy.Publisher('/tron/loc_status', String, queue_size=2, latch=True)
        self.pub_pose = rospy.Publisher('/tron/pose', PoseWithCovarianceStamped, queue_size=2)
        rospy.Subscriber('/tron/odom', Odometry, self.on_odom, queue_size=50)
        rospy.Subscriber('/tron/scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.on_init, queue_size=1)
        rospy.Subscriber('/tron/global_localize', Empty, self.on_global, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.publish_tf)
        # RViz: an arrow + label that always sits on the robot (odometry-predicted), green when
        # localized, red when lost / not yet localized. /tron/pose alone freezes when lost.
        self.pub_marker = rospy.Publisher('/tron/loc_marker', MarkerArray, queue_size=1)
        rospy.Timer(rospy.Duration(0.25), self.publish_marker)
        self.publish_status('waiting for 2D Pose Estimate')

    # ---- inputs
    def on_odom(self, m):
        """Keep the last 200 odometry poses (t, x, y, yaw) to look up the pose at a scan's time."""
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odoms.append((m.header.stamp.to_sec(), m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    def on_init(self, m):
        """/initialpose (RViz 2D Pose Estimate or the GUI "Kezdopont" button): start collecting scans
        for an initial search around this guess. The window size comes from the covariance.
        """
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        xy, ya = init_window(m.pose.covariance[0], m.pose.covariance[35])
        self.pending_init = (m.pose.pose.position.x, m.pose.pose.position.y, yaw, xy, ya)
        self.gather = []
        rospy.loginfo(
            'tron_localizer: initial guess %.2f %.2f %.0f deg (window +-%.2f m, +-%.0f deg)',
            self.pending_init[0],
            self.pending_init[1],
            math.degrees(yaw),
            xy,
            math.degrees(ya),
        )

    def on_global(self, _):
        """/tron/global_localize (GUI button 4): collect scans for a whole-map search."""
        self.pending_global = True
        self.gather = []

    def odom_at(self, t):
        """Odometry pose closest in time to t (within 0.15 s), else None."""
        if not self.odoms:
            return None
        best = min(self.odoms, key=lambda o: abs(o[0] - t))
        if abs(best[0] - t) > 0.15:
            return None
        return best[1:]

    def on_scan(self, m):
        """Every scan: either collect it for a pending init / global search, or (twice a second) track.

        Scans are thinned to max_beams to keep the search time bounded.
        """
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r < 8.0)
        r, a = r[ok], a[ok]
        if len(r) < 30:
            return
        if len(r) > self.max_beams:
            k = np.linspace(0, len(r) - 1, self.max_beams).astype(int)
            r, a = r[k], a[k]
        pts = np.c_[r * np.cos(a), r * np.sin(a)]
        ob = self.odom_at(m.header.stamp.to_sec())
        if ob is None:
            return
        # Start-up search pending: collect init_scans / global_scans scans, merge them, then search.
        if self.pending_global or self.pending_init is not None:
            self.gather.append((pts, ob))
            need = self.global_scans if self.pending_global else self.init_scans
            if len(self.gather) < need:
                return
            merged, self.gather = merge_scans(self.gather), []
            if len(merged) > 2 * self.max_beams:  # keep the search time like before (~2x points)
                merged = merged[np.linspace(0, len(merged) - 1, 2 * self.max_beams).astype(int)]
            if self.pending_global:
                self.pending_global = False
                self.global_localize(merged, ob)
            else:
                guess, self.pending_init = self.pending_init, None
                self.init_localize(merged, ob, guess)
        # Normal operation: drift correction every 0.5 s.
        elif self.localized and m.header.stamp.to_sec() - self.last_track > 0.5:
            self.last_track = m.header.stamp.to_sec()
            self.track(pts, ob)

    # ---- matching
    def refine(self, pts, pose):
        """Very fine search (+-6 cm, +-1.5 deg) around a pose: the final polish of every match."""
        pose, sc = self.map.search(pts, pose, 0.06, 0.02, math.radians(1.5), math.radians(0.5))
        return pose, sc

    def accept(self, pose_map_body, odom_body, sc, why):
        """Accept pose_map_body as the truth for this scan: map_T_odom = pose (+) inverse(odom pose).
        From now on map->body = map_T_odom (+) odom, until the next correction.
        """
        with self.lock:
            self.map_T_odom = compose(pose_map_body, inverse(odom_body))
            self.localized = True
            self.score = sc
            self.bad_since = None
        self.publish_status(why, pose_map_body)

    def init_localize(self, pts, ob, guess):
        """Search around the operator's guess; accept only if the match is good enough (min_score)."""
        t0 = time.time()
        x, y, yaw, xy, ya = guess
        # Coarse search in the window (finer xy step for a narrow window), then refine.
        pose, sc = self.map.search(pts, (x, y, yaw), xy, 0.05 if xy > 0.35 else 0.025, ya, math.radians(1.5))
        pose, sc = self.refine(pts, pose)
        rospy.loginfo(
            'tron_localizer: init search %.2fs score %.3f at %.2f %.2f %.0f deg',
            time.time() - t0,
            sc,
            pose[0],
            pose[1],
            math.degrees(pose[2]),
        )
        if sc >= self.min_score:
            self.accept(
                pose, ob, sc, 'localized from 2D Pose Estimate' if xy > 0.35 else 'localized from start pose'
            )
        else:
            with self.lock:
                self.localized = False
                self.score = sc
            where = 'the 2D Pose Estimate' if xy > 0.35 else 'the start pose'
            self.publish_status(
                'NO MATCH near %s (score %.2f). Try again, closer and with the right heading.' % (where, sc)
            )

    def global_localize(self, pts, ob):
        """Whole-map search: try every free cell at every 2 deg of heading, refine the best distinct
        places, then let decide_global() choose (accept / keep current / ambiguous / failed).
        """
        t0 = time.time()
        cells = self.map.free_cells(0.1)
        cands = []
        # Coarse pass on ~250 points: best cell for every heading.
        yaws = np.arange(-math.pi, math.pi, math.radians(2))
        sub = pts[:: max(1, len(pts) // 250)]
        for y0 in yaws:
            poses = np.c_[cells, np.full(len(cells), y0)]
            sc = self.map.score(sub, poses)
            k = int(np.argmax(sc))
            cands.append((float(sc[k]), tuple(poses[k])))
        cands.sort(reverse=True)
        # Refine the best distinct places (> 0.8 m apart). A lab has look-alike spots: if the runner-up
        # is nearly as good, do NOT pick one at random - report them and ask for a 2D Pose Estimate.
        places = []
        for _, p in cands:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.8 for _, q in places):
                pose, sc = self.map.search(pts, p, 0.15, 0.05, math.radians(3), math.radians(1))
                pose, sc = self.refine(pts, pose)
                places.append((sc, pose))
            if len(places) >= 6:
                break
        places.sort(key=lambda c: -c[0])
        # The current estimate is always a candidate: refined on the same scan, it shows whether the
        # robot already knows where it is.
        current = None
        with self.lock:
            localized = self.localized
            pred = compose(self.map_T_odom, ob)
        if localized:
            cpose, csc = self.map.search(pts, pred, 0.15, 0.025, math.radians(4), math.radians(0.5))
            cpose, csc = self.refine(pts, cpose)
            current = (csc, cpose)
        rospy.loginfo(
            'tron_localizer: global search %.1fs best %s%s',
            time.time() - t0,
            ', '.join('%.3f@(%.2f,%.2f)' % (c, q[0], q[1]) for c, q in places),
            (' | current %.3f@(%.2f,%.2f)' % (current[0], current[1][0], current[1][1])) if current else '',
        )
        action, sc, pose, text = decide_global(
            places, current, localized, self.min_score, self.track_score, self.ambiguity_margin
        )
        if action in ('accept', 'keep'):
            self.accept(pose, ob, sc, text)
        elif action == 'ambiguous':
            with self.lock:
                self.localized = False
                self.score = sc
            self.publish_status(text)
        else:
            self.publish_status(text)

    def track(self, pts, ob):
        """Small search around the odometry prediction. Accept the correction only if the match is good
        AND the jump is small; otherwise keep odometry. Score below lost_score for 5 s -> not localized
        (the bridge then blocks motion).
        """
        with self.lock:
            pred = compose(self.map_T_odom, ob)
        pose, sc = self.map.search(pts, pred, 0.15, 0.025, math.radians(4), math.radians(0.5))
        pose, sc = self.refine(pts, pose)
        now = rospy.get_time()
        if sc >= self.track_score:
            jump = math.hypot(pose[0] - pred[0], pose[1] - pred[1])
            if jump < self.max_jump:
                self.accept(pose, ob, sc, 'tracking')
                return
        with self.lock:
            self.score = sc
            if sc < self.lost_score:
                if self.bad_since is None:
                    self.bad_since = now
                elif now - self.bad_since > 5.0:
                    self.localized = False
        self.publish_status('tracking: weak match, keeping odometry', pred)

    # ---- outputs
    def publish_tf(self, _):
        """Publish map->odom at 20 Hz. Stamped 0.2 s in the future so the costmaps never wait for it
        (common practice for map->odom publishers such as AMCL).
        """
        with self.lock:
            x, y, yaw = self.map_T_odom
        ts = TransformStamped()
        ts.header.stamp = rospy.Time.now() + rospy.Duration(0.2)
        ts.header.frame_id = self.map_frame
        ts.child_frame_id = self.odom_frame
        ts.transform.translation.x = x
        ts.transform.translation.y = y
        ts.transform.rotation.z = math.sin(yaw / 2)
        ts.transform.rotation.w = math.cos(yaw / 2)
        self.tfb.sendTransform(ts)

    def publish_marker(self, _):
        """RViz arrow + text on the robot: green "OK score" when localized, red "LOST" otherwise."""
        if not self.odoms:
            return
        with self.lock:
            x, y, yaw = compose(self.map_T_odom, self.odoms[-1][1:])
            ok, sc = self.localized, self.score
        col = ColorRGBA(0.1, 0.9, 0.2, 1.0) if ok else ColorRGBA(1.0, 0.15, 0.15, 1.0)
        arr = MarkerArray()
        for i, kind in enumerate((Marker.ARROW, Marker.TEXT_VIEW_FACING)):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.map_frame, rospy.Time.now()
            m.ns, m.id, m.type, m.action = 'tron_loc', i, kind, Marker.ADD
            m.pose.position.x, m.pose.position.y = x, y
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.color = col
            m.lifetime = rospy.Duration(1.0)
            if kind == Marker.ARROW:
                m.scale.x, m.scale.y, m.scale.z = 0.7, 0.12, 0.12
            else:
                m.pose.position.z = 0.8
                m.scale.z = 0.3
                m.text = ('OK %.2f' % sc) if ok else ('LOST / nincs helyzet %.2f' % sc)
            arr.markers.append(m)
        self.pub_marker.publish(arr)

    def publish_status(self, text, pose=None):
        """Publish /tron/loc_status (JSON: localized, score, msg, pose) and, if a pose is given, /tron/pose.
        TRON Control shows msg; the bridge reads `localized`.
        """
        d = {'localized': self.localized, 'score': round(self.score, 3), 'msg': text}
        if pose is not None:
            d['pose'] = [round(pose[0], 3), round(pose[1], 3), round(math.degrees(pose[2]), 1)]
            p = PoseWithCovarianceStamped()
            p.header.stamp = rospy.Time.now()
            p.header.frame_id = self.map_frame
            p.pose.pose.position.x, p.pose.pose.position.y = pose[0], pose[1]
            p.pose.pose.orientation.z = math.sin(pose[2] / 2)
            p.pose.pose.orientation.w = math.cos(pose[2] / 2)
            self.pub_pose.publish(p)
        self.pub_status.publish(String(json.dumps(d)))


if __name__ == '__main__':
    rospy.init_node('tron_localizer')
    Localizer()
    rospy.spin()
