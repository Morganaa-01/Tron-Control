#!/usr/bin/env python3
"""FAST-LIO PCD -> floor-levelled 2D occupancy map (map_server pgm + yaml).

Runs on the Dell (Python 3.8, numpy). Reads one or more saved scans*.pcd files of one
recording, finds the floor plane, rotates the cloud so the floor is level (z up), then
projects it to a grid:
  * occupied (black): cells with at least --min-points points between --min-height and
    --max-height above the floor (obstacles the robot body could touch),
  * free (white): cells where the floor itself was measured and nothing is occupied,
  * unknown (grey): everything else.
The map origin (0, 0) is the FAST-LIO start point (camera_init) projected onto the floor,
and the x axis keeps the start heading, so the start point of the mapping run is (0, 0).
Similar in spirit to the robot's pcd2pgm package (height pass-through + projection), with
an added automatic floor levelling, because the LiDAR/IMU start frame is not gravity-aligned.

usage:
  python3 map_from_pcd.py scans.pcd [scans_2.pcd ...] [--out NAME] [--resolution 0.05]
Output: NAME.pgm, NAME.yaml, NAME_report.json (existing files are never overwritten).
"""

import argparse
import json
import math
import os
from pathlib import Path
import sys

try:
    import numpy as np
except ImportError:  # pragma: no cover - reported to the user
    np = None

FREE, UNKNOWN, OCCUPIED = 254, 205, 0
TYPES = {
    ('F', 4): 'f4',
    ('F', 8): 'f8',
    ('I', 1): 'i1',
    ('I', 2): 'i2',
    ('I', 4): 'i4',
    ('I', 8): 'i8',
    ('U', 1): 'u1',
    ('U', 2): 'u2',
    ('U', 4): 'u4',
    ('U', 8): 'u8',
}
CHUNK = 4000000


class MapError(RuntimeError):
    """A problem the user can fix (bad file, wrong options); shown as a message, not a traceback."""

    pass


def read_header(path):
    """Read the PCD header (up to the DATA line): returns ({KEY: [values]}, byte offset of the data)."""
    header = {}
    with open(str(path), 'rb') as f:
        for _ in range(64):
            line = f.readline(4096)
            if not line or len(line) >= 4096:
                raise MapError('Invalid PCD header: %s' % path)
            text = line.decode('ascii', 'replace').strip()
            if not text or text.startswith('#'):
                continue
            key, *values = text.split()
            header[key.upper()] = values
            if key.upper() == 'DATA':
                break
        else:
            raise MapError('PCD header has no DATA line: %s' % path)
        offset = f.tell()
    for key in ('FIELDS', 'SIZE', 'TYPE', 'POINTS', 'DATA'):
        if key not in header:
            raise MapError('PCD header misses %s: %s' % (key, path))
    return header, offset


def load_xyz(path):
    """Return an (n, 3) float array view/iterator source for x, y, z of a PCD file."""
    header, offset = read_header(path)
    fields = header['FIELDS']
    sizes = [int(s) for s in header['SIZE']]
    types = header['TYPE']
    counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
    if not (len(fields) == len(sizes) == len(types) == len(counts)):
        raise MapError('Inconsistent PCD fields: %s' % path)
    if not all(name in fields for name in ('x', 'y', 'z')):
        raise MapError('PCD has no x y z fields: %s' % path)
    n = int(header['POINTS'][0])
    mode = header['DATA'][0].lower()
    if n <= 0:
        raise MapError('Empty PCD: %s' % path)
    if mode == 'binary':
        dtype = []
        for i, (name, size, kind, count) in enumerate(zip(fields, sizes, types, counts)):
            base = TYPES.get((kind.upper(), size))
            if base is None:
                raise MapError('Unsupported PCD field type %s%d' % (kind, size))
            label = name if name not in [d[0] for d in dtype] else '%s_%d' % (name, i)
            dtype.append((label, '<' + base) if count == 1 else (label, '<' + base, (count,)))
        dtype = np.dtype(dtype)
        if os.path.getsize(str(path)) < offset + n * dtype.itemsize:
            raise MapError('Truncated PCD file: %s' % path)
        data = np.memmap(str(path), dtype=dtype, mode='r', offset=offset, shape=(n,))
        return data, n
    if mode == 'ascii':
        column = {}
        position = 0
        for name, count in zip(fields, counts):
            column.setdefault(name, position)
            position += count
        with open(str(path), 'rb') as f:
            skip = f.read(offset).count(b'\n')
        raw = np.loadtxt(
            str(path),
            skiprows=skip,
            usecols=(column['x'], column['y'], column['z']),
            dtype=np.float64,
            ndmin=2,
        )
        data = np.zeros(raw.shape[0], dtype=[('x', 'f8'), ('y', 'f8'), ('z', 'f8')])
        data['x'], data['y'], data['z'] = raw[:, 0], raw[:, 1], raw[:, 2]
        return data, data.shape[0]
    raise MapError(
        'PCD DATA %s is not supported (use binary or ascii; '
        'convert binary_compressed with pcl_convert_pcd_ascii_binary)' % mode
    )


def chunks(sources):
    """Yield finite xyz points of all sources in blocks of CHUNK points (bounded memory for big maps)."""
    for data, n in sources:
        for start in range(0, n, CHUNK):
            part = data[start : start + CHUNK]
            xyz = np.empty((part.shape[0], 3), dtype=np.float64)
            xyz[:, 0] = part['x']
            xyz[:, 1] = part['y']
            xyz[:, 2] = part['z']
            yield xyz[np.isfinite(xyz).all(axis=1)]


def sample(sources, total, target=300000):
    """About `target` evenly spaced finite points from all sources (enough to fit the floor quickly)."""
    step = max(1, total // target)
    picked = []
    for data, n in sources:
        part = data[::step]
        xyz = np.empty((part.shape[0], 3), dtype=np.float64)
        xyz[:, 0] = part['x']
        xyz[:, 1] = part['y']
        xyz[:, 2] = part['z']
        picked.append(xyz[np.isfinite(xyz).all(axis=1)])
    return np.concatenate(picked) if picked else np.zeros((0, 3))


def _refine(points, normal, d, threshold):
    """Refine a plane (normal, d) by least squares (SVD) on its inliers, three times."""
    for _ in range(3):  # least-squares refinement on the inliers
        inlier = points[np.abs(points.dot(normal) + d) < threshold]
        if inlier.shape[0] < 3:
            break
        centre = inlier.mean(axis=0)
        _, _, vt = np.linalg.svd(inlier - centre, full_matrices=False)
        refined = vt[2]
        if refined.dot(normal) < 0:
            refined = -refined
        normal = refined / np.linalg.norm(refined)
        d = -float(normal.dot(centre))
    return normal, d


def fit_floor(points, max_tilt_deg=40.0, sensor_height=(0.2, 1.4), threshold=0.05, iterations=3000, seed=1):
    """Return (normal, d, inlier_fraction, inverted): floor plane n.p + d = 0, d > 0.

    n points from the floor toward the LiDAR start position (origin of camera_init), so d is
    the LiDAR height above the floor at the start. FAST-LIO's start frame follows the IMU, so
    the floor can be tilted, and with an upside-down LiDAR it lies on the +z side (inverted).
    Candidates are near-horizontal planes (within max_tilt_deg of the z axis, either sign).
    The floor is the best supported one whose distance from the start point is a plausible
    LiDAR mounting height; a ceiling is farther away than that.
    """
    if points.shape[0] < 100:
        raise MapError('Too few points for floor detection')
    rng = np.random.RandomState(seed)
    score_set = points[rng.choice(points.shape[0], min(points.shape[0], 60000), replace=False)]
    # Sample plane candidates from points of the same 1 m cell: local triples are coplanar
    # much more often than triples from the whole cloud.
    cells = np.floor(points / 1.0).astype(np.int64)
    _, inverse = np.unique(cells, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    order = np.argsort(inverse, kind='stable')
    bounds = np.searchsorted(inverse[order], np.arange(inverse.max() + 2))
    cos_limit = math.cos(math.radians(max_tilt_deg))
    low, high = sensor_height
    best = {}
    for _ in range(iterations):
        i = rng.randint(0, points.shape[0])
        group = order[bounds[inverse[i]] : bounds[inverse[i] + 1]]
        if group.shape[0] < 3:
            continue
        a, b, c = points[group[rng.randint(0, group.shape[0], 3)]]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        normal = normal / length
        d = -float(normal.dot(a))
        if d < 0:  # orient the normal toward the start point
            normal, d = -normal, -d
        if abs(normal[2]) < cos_limit or not (low <= d <= high):
            continue
        score = int((np.abs(score_set.dot(normal) + d) < threshold).sum())
        side = normal[2] < 0
        if side not in best or score > best[side][0]:
            best[side] = (score, normal, d)
    if not best:
        raise MapError(
            'No floor plane found %.1f-%.1f m from the start point within %.0f degrees '
            'of level. Check the PCD or widen --sensor-height.' % (low, high, max_tilt_deg)
        )
    score, normal, d = max(best.values(), key=lambda item: item[0])
    normal, d = _refine(points, normal, d, threshold)
    if d < 0:
        normal, d = -normal, -d
    fraction = float((np.abs(points.dot(normal) + d) < threshold).mean())
    return normal, d, fraction, bool(normal[2] < 0)


def levelling_rotation(normal):
    """Rotation taking `normal` to +z with the smallest turn (keeps the start heading).

    An upside-down start frame (normal toward -z) is first turned 180 degrees about x, so
    the x axis (start heading) is kept and only y and z change sign; then levelled.
    """
    normal = np.asarray(normal, dtype=float)
    if normal[2] < 0:
        flip = np.diag([1.0, -1.0, -1.0])
        return levelling_rotation(flip.dot(normal)).dot(flip)
    z = np.array([0.0, 0.0, 1.0])
    axis = np.cross(normal, z)
    s = np.linalg.norm(axis)
    c = float(normal.dot(z))
    if s < 1e-9:
        return np.eye(3)
    k = axis / s
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + s * kx + (1 - c) * kx.dot(kx)


def build_map(
    paths,
    resolution=0.05,
    min_height=0.15,
    max_height=1.5,
    floor_band=0.08,
    min_points=3,
    margin=1.0,
    max_cells=60000000,
    max_tilt=40.0,
    sensor_height=(0.2, 1.4),
):
    """Build the 2D map image and a report dict from PCD files. Steps:
    1. fit the floor plane on a sample and compute the rotation that makes it level,
    2. find the map extent (robust percentiles + margin),
    3. stream all points: count obstacle points (min..max height) and floor points per cell,
    4. occupied if >= min_points obstacle points, else free if the floor was seen, else unknown.
    """
    if np is None:
        raise MapError('numpy is missing. On the Dell: sudo apt install python3-numpy')
    if not (0.01 <= resolution <= 1.0):
        raise MapError('Resolution must be between 0.01 and 1 m')
    if not (floor_band < min_height < max_height):
        raise MapError('Heights must satisfy floor band < min height < max height')
    sources = [load_xyz(Path(p)) for p in paths]
    total = sum(n for _, n in sources)
    probe = sample(sources, total)
    normal, d, fraction, inverted = fit_floor(probe, max_tilt_deg=max_tilt, sensor_height=sensor_height)
    rotation = levelling_rotation(normal)
    lifted = probe.dot(rotation.T)
    lifted[:, 2] += d  # height above the floor (rotation keeps distances)
    keep = (lifted[:, 2] > -0.5) & (lifted[:, 2] < max_height + 0.5)
    if keep.sum() < 10:
        raise MapError('No points near the floor after levelling')
    # Robust extent: ignore the most extreme 0.05 % (stray reflections).
    xmin, ymin = np.percentile(lifted[keep, :2], 0.05, axis=0) - margin
    xmax, ymax = np.percentile(lifted[keep, :2], 99.95, axis=0) + margin
    width = int(math.ceil((xmax - xmin) / resolution))
    height = int(math.ceil((ymax - ymin) / resolution))
    if width * height > max_cells:
        raise MapError('Map would be %dx%d cells; use a coarser --resolution' % (width, height))
    occupied = np.zeros(width * height, dtype=np.int64)
    floor = np.zeros(width * height, dtype=np.int64)
    used = 0
    for xyz in chunks(sources):
        p = xyz.dot(rotation.T)
        h = p[:, 2] + d
        col = np.floor((p[:, 0] - xmin) / resolution).astype(np.int64)
        row = np.floor((p[:, 1] - ymin) / resolution).astype(np.int64)
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        cell = row * width + col
        obstacle = inside & (h >= min_height) & (h <= max_height)
        ground = inside & (np.abs(h) <= floor_band)
        occupied += np.bincount(cell[obstacle], minlength=width * height)
        floor += np.bincount(cell[ground], minlength=width * height)
        used += int(obstacle.sum() + ground.sum())
    grid = np.full(width * height, UNKNOWN, dtype=np.uint8)
    grid[floor > 0] = FREE
    grid[occupied >= min_points] = OCCUPIED
    image = grid.reshape(height, width)[::-1]  # pgm row 0 is the top (largest y)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(float(normal[2]))))))
    report = {
        'format': 'tron-2dmap-1',
        'inputs': [str(p) for p in paths],
        'points_total': int(total),
        'points_used': used,
        'resolution_m': resolution,
        'size_cells': [width, height],
        'origin_m': [round(float(xmin), 4), round(float(ymin), 4), 0.0],
        'floor_normal_in_start_frame': [round(float(v), 5) for v in normal],
        'floor_tilt_deg': round(tilt, 2),
        'start_height_above_floor_m': round(float(d), 3),
        'start_frame_upside_down': inverted,
        'floor_inlier_fraction': round(fraction, 3),
        'heights_m': {'floor_band': floor_band, 'obstacle_min': min_height, 'obstacle_max': max_height},
        'min_points_per_occupied_cell': min_points,
        'cells': {
            'occupied': int((grid == OCCUPIED).sum()),
            'free': int((grid == FREE).sum()),
            'unknown': int((grid == UNKNOWN).sum()),
        },
    }
    return image, report


def unique_base(base):
    """First free output name: base, base_2, base_3, ... (existing maps are never overwritten)."""
    base = Path(base)
    candidate = base
    i = 2
    while any(Path(str(candidate) + s).exists() for s in ('.pgm', '.yaml', '_report.json')):
        candidate = Path('%s_%d' % (base, i))
        i += 1
    return candidate


def write_map(image, report, base):
    """Write NAME.pgm, NAME.yaml (map_server format) and NAME_report.json; return their paths."""
    base = unique_base(base)
    pgm = Path(str(base) + '.pgm')
    yaml = Path(str(base) + '.yaml')
    info = Path(str(base) + '_report.json')
    height, width = image.shape
    with open(str(pgm), 'xb') as f:
        f.write(b'P5\n%d %d\n255\n' % (width, height))
        f.write(np.ascontiguousarray(image, dtype=np.uint8).tobytes())
    x, y, _ = report['origin_m']
    with open(str(yaml), 'x') as f:
        f.write(
            'image: %s\nresolution: %g\norigin: [%.4f, %.4f, 0.0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % (pgm.name, report['resolution_m'], x, y)
        )
    report = dict(report, pgm=str(pgm), yaml=str(yaml))
    with open(str(info), 'x') as f:
        json.dump(report, f, indent=2)
    return report


def summary(report):
    """Human-readable summary lines of a report (printed and shown in TRON Control)."""
    w, h = report['size_cells']
    r = report['resolution_m']
    lines = [
        '2D map: %s' % report['pgm'],
        '  %d x %d cells, %.2f m/cell (%.1f x %.1f m)' % (w, h, r, w * r, h * r),
        '  floor tilt corrected: %.1f deg; start point %.2f m above the floor; floor fit %.0f %%'
        % (
            report['floor_tilt_deg'],
            report['start_height_above_floor_m'],
            100 * report['floor_inlier_fraction'],
        ),
        '  occupied %d, free %d, unknown %d cells'
        % (report['cells']['occupied'], report['cells']['free'], report['cells']['unknown']),
        '  start point of the mapping run = map (0, 0)',
    ]
    if report.get('start_frame_upside_down'):
        lines.append('  start frame was upside down (z toward the floor); turned 180 deg about x')
    if report['floor_inlier_fraction'] < 0.05:
        lines.append('  WARNING: little floor found; check the result before using it.')
    return '\n'.join(lines)


def main(argv=None):
    """Command line entry: build and write the map; the last stdout line is JSON for TRON Control."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('pcd', nargs='+', help='scans.pcd or the scans_*.pcd parts of one recording')
    parser.add_argument('--out', help='output path without extension (default: next to the first PCD)')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--min-height', type=float, default=0.15)
    parser.add_argument('--max-height', type=float, default=1.5)
    parser.add_argument('--min-points', type=int, default=3)
    parser.add_argument('--max-tilt', type=float, default=40.0)
    parser.add_argument(
        '--sensor-height',
        type=float,
        nargs=2,
        default=(0.2, 1.4),
        metavar=('MIN', 'MAX'),
        help='plausible LiDAR height above the floor at the start (m)',
    )
    args = parser.parse_args(argv)
    paths = [Path(p).expanduser().resolve() for p in args.pcd]
    first = paths[0]
    default = first.parent / ((first.parent.name if first.stem.startswith('scans') else first.stem) + '_2d')
    base = Path(args.out).expanduser() if args.out else default
    try:
        image, report = build_map(
            paths,
            args.resolution,
            args.min_height,
            args.max_height,
            min_points=args.min_points,
            max_tilt=args.max_tilt,
            sensor_height=tuple(args.sensor_height),
        )
        report = write_map(image, report, base)
    except (MapError, OSError, ValueError) as exc:
        print('ERROR: %s' % exc, file=sys.stderr)
        return 1
    print(summary(report))
    print(json.dumps({'pgm': report['pgm'], 'yaml': report['yaml']}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
