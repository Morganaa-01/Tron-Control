#!/usr/bin/env python3
"""Turn virtual walls drawn as SVG lines on a 2D map image (e.g. the CloudCompare /
GIMP workflow: CampusHeart_virtual_walls_v2) into the `walls:` list of a tron_nav keepout file.

The SVG must use the map image's pixel coordinates (same width/height as the PGM).
Pixel (0, 0) is the top-left corner; the map yaml gives resolution and origin.

usage: svg_walls_to_keepout.py WALLS.svg MAP.yaml [--offset DX DY] > keepout.yaml
       --offset: pixel shift if the SVG was drawn on a cropped/padded preview of the map.
"""

import argparse
import os
import re

import yaml


def main():
    """Read the SVG <line> elements, convert their pixel ends to map metres, print a keepout yaml."""
    ap = argparse.ArgumentParser()
    ap.add_argument('svg')
    ap.add_argument('map_yaml')
    ap.add_argument('--offset', type=float, nargs=2, default=(0.0, 0.0))
    a = ap.parse_args()
    meta = yaml.safe_load(open(a.map_yaml))
    img = (
        meta['image']
        if os.path.isabs(meta['image'])
        else os.path.join(os.path.dirname(a.map_yaml), meta['image'])
    )
    with open(img, 'rb') as f:
        # Only the PGM header is needed: P5, width, height, maxval.
        head = f.read(64).split()
    height = int(head[2])
    res, ox, oy = float(meta['resolution']), float(meta['origin'][0]), float(meta['origin'][1])
    svg = open(a.svg).read()
    lines = re.findall(
        r'<line[^>]*?x1="([-\d.]+)"[^>]*?y1="([-\d.]+)"[^>]*?x2="([-\d.]+)"[^>]*?y2="([-\d.]+)"', svg
    )

    def to_m(px, py):
        """SVG pixel (x right, y down) -> map metres (x right, y up), using the cell centre."""
        px, py = float(px) + a.offset[0], float(py) + a.offset[1]
        return [round(ox + (px + 0.5) * res, 3), round(oy + (height - py - 0.5) * res, 3)]

    walls = [[to_m(x1, y1), to_m(x2, y2)] for x1, y1, x2, y2 in lines]
    print('# from %s on %s (%d walls)' % (os.path.basename(a.svg), os.path.basename(a.map_yaml), len(walls)))
    print(yaml.safe_dump({'walls': walls, 'zones': []}, default_flow_style=None, sort_keys=False))


if __name__ == '__main__':
    main()
