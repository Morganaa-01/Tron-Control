#!/usr/bin/env python3
"""Build the Gazebo world "Campus Heart V3" from the real TRON1 map of 18 Dec 2026.

Inputs (all in the repo except the optional point cloud):
  tron_nav/places/campus_v3/map_solid.pgm  real obstacles (people trails already erased)
  tron_nav/places/campus_v3/nav.pgm        planning map: the same + the virtual walls
  --cloud V3.npy                           optional levelled, downsampled Campus_heartV3 point
                                           cloud (N x 3 or N x 4 float32, map frame, z = height above the
                                           floor); gives every obstacle its real height
Outputs in OUT_DIR:
  CampusHeart_V3.world                     box collisions (what the simulated LiDARs see), one
                                           visual mesh per height band, green virtual walls
  models/campusheart_v3/meshes/*.stl       the visual meshes (GAZEBO_MODEL_PATH = OUT_DIR/models)
  campus_v3_map.pgm/.yaml                  map for campus_nav.py, made from the very same boxes

The world frame IS the V3 map frame: (0, 0) = where the mapping drive started, x = its heading.
usage: python3 sim/campus_v3/make_v3_world.py OUT_DIR [--cloud V3.npy]
"""

import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tron_nav/tools'))
from make_nav_map import read_pgm, write_pgm  # noqa: E402

PLACE = REPO / 'tron_nav/places/campus_v3'
RES, ORIGIN = 0.05, (-8.2195, -10.3909)
# Height bands (m): obstacle height is rounded UP to one of these, so a box is never lower than
# the real object. Without a point cloud every obstacle is DEFAULT_HEIGHT tall.
BANDS = (0.5, 0.9, 1.4, 2.0, 2.6)
DEFAULT_HEIGHT = 1.4
VIRTUAL_HEIGHT = 1.0
# Collisions only need two heights: below LOW_TOP the object is low (seen by the low scanners
# only, as on the real robot); everything taller collides up to COLLISION_TOP, which is above
# every simulated scanner and the robot itself. Fewer, larger boxes keep Gazebo fast.
LOW_TOP, COLLISION_TOP = 0.5, 1.5
SMOOTH_CELLS = 3  # cells (15 cm) around each obstacle cell for smooth_heights()  # virtual walls: low enough to see over in the Gazebo window
# Band colours: low furniture blue/teal, mid lavender, high sand, walls light grey. Not green, so the
# green virtual walls stay easy to tell apart.
COLOURS = ('0.25 0.40 0.85', '0.20 0.62 0.72', '0.58 0.52 0.78', '0.86 0.74 0.48', '0.82 0.82 0.85')
GREEN = '0.1 1.0 0.2'
# The atrium ceiling layer is at 2.5-2.7 m: points above this belong to the ceiling or upper floors,
# not to the obstacle below them, so they are left out of the obstacle heights.
CEILING = 2.4


def cell_heights(cloud, shape):
    """95th percentile of the point heights (floor .. CEILING) above every map cell (0 where there are none)."""
    h, w = shape
    pts = np.load(cloud).astype(np.float32)[:, :3]
    col = ((pts[:, 0] - ORIGIN[0]) / RES).astype(int)
    row = (h - 1 - ((pts[:, 1] - ORIGIN[1]) / RES)).astype(int)
    ok = (col >= 0) & (col < w) & (row >= 0) & (row < h) & (pts[:, 2] > 0.05) & (pts[:, 2] < CEILING)
    idx, z = row[ok] * w + col[ok], pts[ok, 2]
    order = np.lexsort((z, idx))
    idx, z = idx[order], z[order]
    out = np.zeros(h * w, np.float32)
    starts = np.r_[0, np.flatnonzero(np.diff(idx)) + 1]
    ends = np.r_[starts[1:], len(idx)]
    pick = starts + ((ends - starts - 1) * 0.95).astype(int)
    out[idx[starts]] = z[pick]
    return out.reshape(h, w)


def smooth_heights(z, occupied, radius=SMOOTH_CELLS):
    """Every obstacle cell takes the highest height of the obstacle cells around it.

    A 5 cm cell holds only a few points, so a straight wall would get a ragged top. The maximum
    over a small square makes walls even and never makes an obstacle lower than measured.
    """
    zo = np.where(occupied, z, 0.0)
    h, w = z.shape
    pad = np.pad(zo, radius)
    out = zo.copy()
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            out = np.maximum(out, pad[radius + dy : radius + dy + h, radius + dx : radius + dx + w])
    return np.where(occupied, out, z)


def rectangles(mask):
    """Cover a boolean grid exactly with few axis-aligned rectangles (greedy, row runs grown down).

    Returns (row, col, height_in_rows, width_in_cols) tuples; together they cover every True cell once.
    """
    mask = mask.copy()
    h, w = mask.shape
    out = []
    for r in range(h):
        c = 0
        while c < w:
            if not mask[r, c]:
                c += 1
                continue
            c2 = c
            while c2 < w and mask[r, c2]:
                c2 += 1
            r2 = r + 1
            while r2 < h and mask[r2, c:c2].all():
                r2 += 1
            mask[r:r2, c:c2] = False
            out.append((r, c, r2 - r, c2 - c))
            c = c2
    return out


def box_xy(rect, h):
    """Centre x, y and size x, y (m) of a grid rectangle."""
    r, c, nr, nc = rect
    x0 = ORIGIN[0] + c * RES
    y0 = ORIGIN[1] + (h - r - nr) * RES
    return x0 + nc * RES / 2, y0 + nr * RES / 2, nc * RES, nr * RES


def write_stl(path, boxes):
    """Binary STL of closed boxes, each (cx, cy, sx, sy, height) standing on the floor."""
    tris = []
    for cx, cy, sx, sy, hz in boxes:
        x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
        v = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0), (x0, y0, hz), (x1, y0, hz), (x1, y1, hz), (x0, y1, hz)]
        for a, b, c, d, n in (
            (0, 3, 2, 1, (0, 0, -1)), (4, 5, 6, 7, (0, 0, 1)), (0, 1, 5, 4, (0, -1, 0)),
            (2, 3, 7, 6, (0, 1, 0)), (1, 2, 6, 5, (1, 0, 0)), (3, 0, 4, 7, (-1, 0, 0)),
        ):
            tris.append((n, v[a], v[b], v[c]))
            tris.append((n, v[a], v[c], v[d]))
    with open(path, 'wb') as f:
        f.write(b'TRON1 Campus Heart V3'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for n, a, b, c in tris:
            f.write(struct.pack('<12fH', *n, *a, *b, *c, 0))


def material(rgb, emissive='0 0 0'):
    """SDF material element text for a plain colour."""
    return (
        f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
        f'<specular>0.1 0.1 0.1 1</specular><emissive>{emissive} 1</emissive></material>'
    )


def build(out, cloud=None):
    """Write the world, the meshes and the campus_nav map into `out`; returns a summary dict."""
    out = Path(out)
    meshes = out / 'models/campusheart_v3/meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    solid, nav = read_pgm(PLACE / 'map_solid.pgm'), read_pgm(PLACE / 'nav.pgm')
    h, w = solid.shape
    real = solid == 0
    virtual = (nav == 0) & ~real
    if cloud:
        z = cell_heights(cloud, solid.shape)
        z = np.where(z > 0, z, DEFAULT_HEIGHT)
        z = smooth_heights(z, real)
    else:
        z = np.full(solid.shape, DEFAULT_HEIGHT, np.float32)
    band = np.searchsorted(np.array(BANDS), z, side="left").clip(0, len(BANDS) - 1)

    collisions, visuals, summary = [], [], {'boxes': {}, 'cloud': bool(cloud)}
    for i, top in enumerate(BANDS):
        boxes = [box_xy(r, h) + (top,) for r in rectangles(real & (band == i))]
        summary['boxes'][str(top)] = len(boxes)
        if not boxes:
            continue
        write_stl(meshes / f'band_{i}.stl', boxes)
        visuals.append(
            f'<visual name="band_{i}"><geometry><mesh><uri>model://campusheart_v3/meshes/band_{i}.stl</uri>'
            f'</mesh></geometry>{material(COLOURS[i])}</visual>'
        )
    low = real & (z <= LOW_TOP)
    for name, mask, hz in (('low', low, LOW_TOP), ('tall', real & ~low, COLLISION_TOP)):
        for k, rect in enumerate(rectangles(mask)):
            cx, cy, sx, sy = box_xy(rect, h)
            collisions.append(
                f'<collision name="{name}_{k}"><pose>{cx:.4f} {cy:.4f} {hz / 2:.3f} 0 0 0</pose>'
                f'<geometry><box><size>{sx:.3f} {sy:.3f} {hz:.3f}</size></box></geometry></collision>'
            )
    walls = []
    for k, rect in enumerate(rectangles(virtual)):
        cx, cy, sx, sy = box_xy(rect, h)
        g = f'<geometry><box><size>{sx:.3f} {sy:.3f} {VIRTUAL_HEIGHT}</size></box></geometry>'
        walls.append(
            f'<collision name="c{k}"><pose>{cx:.4f} {cy:.4f} {VIRTUAL_HEIGHT / 2} 0 0 0</pose>{g}</collision>'
            f'<visual name="v{k}"><pose>{cx:.4f} {cy:.4f} {VIRTUAL_HEIGHT / 2} 0 0 0</pose>{g}'
            f'{material(GREEN, "0.0 0.3 0.05")}</visual>'
        )
    summary['virtual_wall_boxes'] = len(walls)
    sx, sy = w * RES, h * RES
    fx, fy = ORIGIN[0] + sx / 2, ORIGIN[1] + sy / 2
    world = f'''<?xml version="1.0"?>
<!-- Campus Heart V3: generated by sim/campus_v3/make_v3_world.py from the real TRON1 map
     Campus_heartV3 (18 Dec 2026). World frame = map frame, (0, 0) = start of the mapping drive.
     Do not edit by hand: change the map and run the script again. -->
<sdf version="1.6"><world name="campus_heart_v3">
<light name="sun" type="directional"><cast_shadows>false</cast_shadows><pose>0 0 30 0 0 0</pose>
<diffuse>0.85 0.85 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.85</direction></light>
<scene><ambient>0.5 0.5 0.5 1</ambient><background>0.55 0.65 0.75 1</background><shadows>false</shadows></scene>
<model name="tron_test_floor"><static>true</static><pose>{fx:.3f} {fy:.3f} -0.05 0 0 0</pose><link name="link">
<collision name="collision"><geometry><box><size>{sx:.2f} {sy:.2f} 0.1</size></box></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="visual"><geometry><box><size>{sx:.2f} {sy:.2f} 0.1</size></box></geometry>{material("0.62 0.62 0.60")}</visual>
</link></model>
<model name="campusheart_v3_scan"><static>true</static><link name="link">
{chr(10).join(visuals)}
{chr(10).join(collisions)}
</link></model>
<model name="virtual_wall_v3"><static>true</static><link name="link">
{chr(10).join(walls)}
</link></model>
</world></sdf>
'''
    (out / 'CampusHeart_V3.world').write_text(world)
    (out / 'models/campusheart_v3/model.config').write_text(
        '<?xml version="1.0"?><model><name>campusheart_v3</name><version>1.0</version>'
        '<sdf version="1.6">model.sdf</sdf><description>Campus Heart V3 meshes (visual only)</description></model>\n'
    )
    # model.sdf: the meshes alone, so the model is also valid in Gazebo's Insert list.
    (out / 'models/campusheart_v3/model.sdf').write_text(
        '<?xml version="1.0"?><sdf version="1.6"><model name="campusheart_v3"><static>true</static>'
        '<link name="link">' + ''.join(visuals) + '</link></model></sdf>\n'
    )
    # campus_nav map: occupied = every box above (real + virtual), free = the planning map's free
    # floor, unknown elsewhere. Made from the same cells as the boxes, so map and world agree.
    grid = np.full(solid.shape, 205, np.uint8)
    grid[nav == 254] = 254
    grid[real | virtual] = 0
    write_pgm(out / 'campus_v3_map.pgm', grid)
    (out / 'campus_v3_map.yaml').write_text(
        f'image: campus_v3_map.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
    )
    summary['collisions'] = len(collisions)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('out')
    parser.add_argument('--cloud', help='levelled V3 point cloud (.npy, N x 3, map frame)')
    args = parser.parse_args()
    print(json.dumps(build(args.out, args.cloud)))
