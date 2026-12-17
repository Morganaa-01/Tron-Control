#!/usr/bin/env python3
"""Generate campus_map.pgm/.yaml from the box collisions of a .world file.

Usage: make_campus_map.py WORLD OUTPUT_DIR
The map always comes from what Gazebo collides with, so the two cannot drift.
"""

import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

# Map grid: 5 cm cells, 32 x 17 m, lower-left corner at ORIGIN (m). START = robot start (x, y).
RES, WIDTH, HEIGHT, ORIGIN = 0.05, 640, 340, (-16.0, -8.5)
FLOOR_MODEL = 'tron_test_floor'
START = (-12.8, -2.3)


def pose(node):
    """The 6 numbers of a <pose> element (x y z roll pitch yaw), zeros if missing."""
    element = node.find('pose')
    return [float(v) for v in element.text.split()] if element is not None else [0.0] * 6


def occupied_cells(world):
    """Grid cells covered by any box collision in the world (the floor model excluded)."""
    cells = set()
    for model in ET.parse(str(world)).getroot().iter('model'):
        if model.get('name') == FLOOR_MODEL:
            continue
        mx, my, _, _, _, yaw = pose(model)
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                size = collision.find('geometry/box/size')
                if size is None:
                    raise ValueError('Only box collisions can be mapped: ' + model.get('name'))
                sx, sy, _ = (float(v) for v in size.text.split())
                px, py = pose(collision)[:2]
                c, s = math.cos(yaw), math.sin(yaw)
                cx, cy = mx + c * px - s * py, my + s * px + c * py
                ex = (abs(c) * sx + abs(s) * sy) / 2
                ey = (abs(s) * sx + abs(c) * sy) / 2
                cell = RES / 2 * (abs(c) + abs(s))
                eps = 1e-6
                for i in range(
                    math.floor((cx - ex - ORIGIN[0]) / RES + eps),
                    math.ceil((cx + ex - ORIGIN[0]) / RES - eps),
                ):
                    for j in range(
                        math.floor((cy - ey - ORIGIN[1]) / RES + eps),
                        math.ceil((cy + ey - ORIGIN[1]) / RES - eps),
                    ):
                        # separating axis along the box axes: any overlap counts
                        dx = ORIGIN[0] + (i + 0.5) * RES - cx
                        dy = ORIGIN[1] + (j + 0.5) * RES - cy
                        if (
                            abs(c * dx + s * dy) < sx / 2 + cell - eps
                            and abs(-s * dx + c * dy) < sy / 2 + cell - eps
                            and 0 <= i < WIDTH
                            and 0 <= j < HEIGHT
                        ):
                            cells.add((i, j))
    return cells


def reachable(cells):
    """Free cells reachable from START (flood fill); unreachable pockets become walls in the map."""
    first = (int((START[0] - ORIGIN[0]) / RES), int((START[1] - ORIGIN[1]) / RES))
    if first in cells:
        raise ValueError('Start position is inside an obstacle')
    seen, stack = {first}, [first]
    while stack:
        i, j = stack.pop()
        for n in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= n[0] < WIDTH and 0 <= n[1] < HEIGHT and n not in cells and n not in seen:
                seen.add(n)
                stack.append(n)
    return seen


def main(world, output):
    """Write campus_map.pgm / campus_map.yaml into OUTPUT_DIR (free = reachable, everything else occupied)."""
    free = reachable(occupied_cells(world))
    data = bytes(254 if (i, HEIGHT - 1 - row) in free else 0 for row in range(HEIGHT) for i in range(WIDTH))
    Path(output, 'campus_map.pgm').write_bytes(b'P5\n%d %d\n255\n' % (WIDTH, HEIGHT) + data)
    Path(output, 'campus_map.yaml').write_bytes(
        (
            'image: campus_map.pgm\nresolution: %g\norigin: [%g, %g, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' % ((RES,) + ORIGIN)
        ).encode()
    )
    print('free cells:', len(free))


if __name__ == '__main__':
    main(*sys.argv[1:3])
