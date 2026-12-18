"""Rebuild the campus_v3 place maps from the raw Campus_heartV3 2D map (map_from_pcd.py output).

Erases the people trails (occupied cells inside the TRAILS polygons become free floor), writes
map_solid.pgm/.yaml and the outline-only localization map map.pgm/.yaml. Then run make_nav_map.py
(see keepout.yaml). Run from tron_nav/: python3 places/campus_v3/make_v3.py RAW.pgm places/campus_v3
"""
import sys, json
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2] / 'tools'))
from make_nav_map import read_pgm, write_pgm, inside_polygon
import numpy as np
src, out = sys.argv[1], sys.argv[2]
img = read_pgm(src)
res, ox, oy = 0.05, -8.2195, -10.3909
h, w = img.shape
xs = ox + (np.arange(w) + 0.5) * res
ys = oy + (h - np.arange(h) - 0.5) * res
X, Y = np.meshgrid(xs, ys)
# People walking through the atrium during mapping left dotted trails (2026-12-18 Campus_heartV3).
TRAILS = {
    'arc above the platform': [(0.6, 6.95), (10.9, 6.95), (10.9, 10.0), (0.6, 10.0)],
    'line left of the platform': [(0.8, 2.6), (1.95, 2.6), (1.95, 6.95), (0.8, 6.95)],
    'X between platform and table block': [(10.0, 0.2), (16.4, 0.2), (16.4, 8.7), (10.0, 8.7)],
    'dotted curve below the table block': [(16.4, -0.2), (23.6, -0.2), (23.6, 2.7), (16.4, 2.7)],
}
erase = np.zeros_like(img, bool)
report = {}
for name, poly in TRAILS.items():
    m = inside_polygon(X, Y, poly) & (img == 0)
    report[name] = int(m.sum()); erase |= m
img = img.copy(); img[erase] = 254
write_pgm(out + '/map_solid.pgm', img)
occ, free = img == 0, img == 254
p = np.pad(free, 1); sq = np.zeros_like(free)
for dy in (-1, 0, 1):
    for dx in (-1, 0, 1):
        sq |= p[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
outline = np.full_like(img, 205); outline[free] = 254; outline[occ & sq] = 0
write_pgm(out + '/map.pgm', outline)
meta = 'resolution: 0.05\norigin: [-8.2195, -10.3909, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
open(out + '/map_solid.yaml', 'w').write('image: map_solid.pgm\n' + meta)
open(out + '/map.yaml', 'w').write('image: map.pgm\n' + meta)
print(json.dumps(report), 'erased', int(erase.sum()), 'outline occ', int((outline == 0).sum()), 'solid occ', int(occ.sum()))
