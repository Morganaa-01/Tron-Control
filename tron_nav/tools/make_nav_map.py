#!/usr/bin/env python3
"""Make the planning map (nav map) from a 2D map made from a LiDAR point cloud.

The point-cloud map marks floor as free only where LiDAR points hit it, so the free
space is a sparse dot pattern full of "unknown" holes. With allow_unknown:false the
planner could not use it. This tool:

1. closes the free space: unknown cells within --close metres of observed floor become free;
2. applies virtual walls from a keepout file (yaml):
     area:  [[x, y], ...]   polygon of the allowed area; everything outside becomes a wall
     walls: [[[x1, y1], [x2, y2]], ...]   extra wall segments (doors, gaps)
     zones: [[[x, y], ...], ...]          forbidden polygons inside the area
   Walls are --wall-width metres thick.

The localizer keeps using the original map (real walls only). Only move_base gets the nav map.

usage: make_nav_map.py IN.yaml KEEPOUT.yaml OUT_PREFIX [--close 0.15] [--wall-width 0.1]
"""

import argparse
import math
import os

import numpy as np
import yaml


def read_pgm(path):
    """Read a binary (P5) PGM image as a uint8 array (row 0 = top of the image)."""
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
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[pos : pos + w * h], dtype=np.uint8).reshape(h, w).copy()


def write_pgm(path, img):
    """Write a uint8 array as a binary (P5) PGM image."""
    with open(path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.astype(np.uint8).tobytes())


def dilate(mask, r):
    """Grow a boolean mask by a disc of radius r cells (simple shift-and-OR, no scipy needed)."""
    h, w = mask.shape
    pad = np.pad(mask, r)
    out = np.zeros_like(mask)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= pad[r + dy : r + dy + h, r + dx : r + dx + w]
    return out


def inside_polygon(xs, ys, poly):
    """Even-odd rule, vectorised over grid coordinates."""
    poly = np.asarray(poly, dtype=float)
    inside = np.zeros(xs.shape, dtype=bool)
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        cond = (yi > ys) != (yj > ys)
        xcross = (xj - xi) * (ys - yi) / ((yj - yi) if yj != yi else 1e-12) + xi
        inside ^= cond & (xs < xcross)
        j = i
    return inside


def segment_mask(xs, ys, a, b, half_width):
    """Cells within half_width metres of the line segment a-b (used for wall segments)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    L2 = float(d @ d) or 1e-12
    t = np.clip(((xs - a[0]) * d[0] + (ys - a[1]) * d[1]) / L2, 0, 1)
    px, py = a[0] + t * d[0], a[1] + t * d[1]
    return np.hypot(xs - px, ys - py) <= half_width


def main():
    """Read the map and the keepout file, build the nav map (steps 1-2 above), write OUT_PREFIX.pgm/.yaml."""
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml')
    ap.add_argument('keepout_yaml')
    ap.add_argument('out_prefix')
    ap.add_argument('--close', type=float, default=0.15)
    ap.add_argument('--wall-width', type=float, default=0.10)
    a = ap.parse_args()
    meta = yaml.safe_load(open(a.map_yaml))
    img_path = (
        meta['image']
        if os.path.isabs(meta['image'])
        else os.path.join(os.path.dirname(a.map_yaml), meta['image'])
    )
    img = read_pgm(img_path)
    res, ox, oy = meta['resolution'], meta['origin'][0], meta['origin'][1]
    p = 1.0 - img / 255.0 if not meta.get('negate', 0) else img / 255.0
    occ = p > meta.get('occupied_thresh', 0.65)
    free = p < meta.get('free_thresh', 0.196)
    h, w = img.shape
    # pixel centres in metres (image row 0 = top = max y)
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (h - np.arange(h) - 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    ko = yaml.safe_load(open(a.keepout_yaml)) or {}
    # free2 = observed floor, grown by --close (fills the dot pattern), never over real walls or outside the area.
    # wall  = a band just outside the allowed area, plus extra wall segments and forbidden zones.
    allowed = inside_polygon(X, Y, ko['area']) if ko.get('area') else np.ones_like(occ)
    free2 = (free | dilate(free, max(1, int(round(a.close / res))))) & ~occ & allowed
    wall = ~allowed & (dilate(allowed, max(1, int(round(a.wall_width / res)))))
    for seg in ko.get('walls') or []:
        wall |= segment_mask(X, Y, seg[0], seg[1], a.wall_width / 2)
    for zone in ko.get('zones') or []:
        wall |= inside_polygon(X, Y, zone)
    # map_server grey levels: 254 = free, 0 = occupied, 205 = unknown.
    out = np.full(img.shape, 205, np.uint8)  # unknown
    out[free2] = 254
    out[occ] = 0
    out[wall] = 0
    out[~allowed & ~wall] = 205  # outside the area stays unknown (never planned)
    name = os.path.basename(a.out_prefix)
    write_pgm(a.out_prefix + '.pgm', out)
    with open(a.out_prefix + '.yaml', 'w') as f:
        f.write(
            'image: %s.pgm\nresolution: %s\norigin: [%.4f, %.4f, 0.0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % (name, res, ox, oy)
        )
    print(
        'free %d -> %d cells, walls %d cells, allowed %.1f m2'
        % (free.sum(), free2.sum(), wall.sum(), allowed.sum() * res * res)
    )


if __name__ == '__main__':
    main()
