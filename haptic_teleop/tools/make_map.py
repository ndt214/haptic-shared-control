#!/usr/bin/env python3
"""Tao ban do Nav2 (PGM + YAML) truc tiep tu cac khoi hop trong file .world.
Model ten bat dau bang 'unmapped_' va 'ground_plane' bi bo qua.
Chay: python3 tools/make_map.py worlds/haptic_world.world maps/haptic_map
"""
import sys
import math
import xml.etree.ElementTree as ET

RES = 0.05
SIZE = 14.4
ORIGIN = -SIZE / 2


def boxes(world):
    root = ET.parse(world).getroot()
    for m in root.iter('model'):
        name = m.get('name')
        if name.startswith('unmapped_') or name == 'ground_plane':
            continue
        pose = [float(v) for v in m.find('pose').text.split()]
        size = m.find('.//collision/geometry/box/size')
        if size is None:
            continue
        sx, sy, _ = (float(v) for v in size.text.split())
        yield pose[0], pose[1], pose[5], sx, sy, name


def main(world, out):
    n = int(round(SIZE / RES))
    grid = [[254] * n for _ in range(n)]
    for cx, cy, yaw, sx, sy, name in boxes(world):
        c, s = math.cos(yaw), math.sin(yaw)
        for j in range(n):
            y = ORIGIN + (j + 0.5) * RES
            for i in range(n):
                x = ORIGIN + (i + 0.5) * RES
                dx, dy = x - cx, y - cy
                lx, ly = c * dx + s * dy, -s * dx + c * dy
                if abs(lx) <= sx / 2 + RES / 2 and abs(ly) <= sy / 2 + RES / 2:
                    grid[j][i] = 0
    with open(out + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (n, n))
        for j in reversed(range(n)):
            f.write(bytes(grid[j]))
    with open(out + '.yaml', 'w') as f:
        f.write('image: %s.pgm\nresolution: %.3f\norigin: [%.2f, %.2f, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
                % (out.split('/')[-1], RES, ORIGIN, ORIGIN))
    print('Da tao', out + '.pgm', out + '.yaml', '(%dx%d)' % (n, n))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
