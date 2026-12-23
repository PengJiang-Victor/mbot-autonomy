#!/usr/bin/env python3
"""Generate a simulator world (map_server .pgm + .yaml) from a post-and-wall layout.

  ros2 run mbot_sim make_world <layout.yaml> <output_prefix>
  -> <output_prefix>.pgm, <output_prefix>.yaml

Layout file (YAML):
  spacing: 0.61            # post-to-post distance (m)
  resolution: 0.01         # m / cell
  wall_thickness: 0.02     # m
  post_size: 0.05          # m (square posts at every grid node a wall touches)
  margin: 0.30             # free space around the arena (m)
  origin_node: [0.5, 0.5]  # grid coordinates placed at world (0, 0), e.g. the START spot
  walls:                   # segments between grid nodes [i, j] (i = column, j = row, row 0 at the bottom)
    - [[0, 0], [4, 0]]
"""
import os
import sys

import cv2
import numpy as np
import yaml


def make_world(layout_path, out_prefix):
    with open(layout_path, 'r') as f:
        L = yaml.safe_load(f)
    s = float(L.get('spacing', 0.61))
    res = float(L.get('resolution', 0.01))
    thick = float(L.get('wall_thickness', 0.02))
    post = float(L.get('post_size', 0.05))
    margin = float(L.get('margin', 0.30))
    oi, oj = (float(v) for v in L.get('origin_node', [0.0, 0.0]))
    walls = [((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))) for a, b in L['walls']]

    def to_world(i, j):
        return (i - oi) * s, (j - oj) * s

    nodes = [n for w in walls for n in w]
    xs = [to_world(*n)[0] for n in nodes]
    ys = [to_world(*n)[1] for n in nodes]
    x0, y0 = min(xs) - margin, min(ys) - margin
    w_cells = int(np.ceil((max(xs) + margin - x0) / res))
    h_cells = int(np.ceil((max(ys) + margin - y0) / res))

    gy, gx = np.mgrid[0:h_cells, 0:w_cells]
    px = x0 + (gx + 0.5) * res
    py = y0 + (gy + 0.5) * res
    occ = np.zeros((h_cells, w_cells), dtype=bool)

    # Walls: cells within thickness/2 of the segment
    post_nodes = set()
    for a, b in walls:
        ax, ay = to_world(*a)
        bx, by = to_world(*b)
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = np.clip(((px - ax) * dx + (py - ay) * dy) / L2, 0.0, 1.0)
        d = np.hypot(px - (ax + t * dx), py - (ay + t * dy))
        occ |= d <= thick / 2
        # every integer grid node on this wall gets a post
        n = int(round(max(abs(b[0] - a[0]), abs(b[1] - a[1]))))
        for k in range(n + 1):
            fi = a[0] + (b[0] - a[0]) * k / max(n, 1)
            fj = a[1] + (b[1] - a[1]) * k / max(n, 1)
            if abs(fi - round(fi)) < 1e-6 and abs(fj - round(fj)) < 1e-6:
                post_nodes.add((round(fi), round(fj)))

    for i, j in post_nodes:
        cx, cy = to_world(i, j)
        occ |= (np.abs(px - cx) <= post / 2) & (np.abs(py - cy) <= post / 2)

    img = np.where(occ, 0, 254).astype(np.uint8)
    img = np.flipud(img)                       # image row 0 = top of the map
    pgm_path = out_prefix + '.pgm'
    cv2.imwrite(pgm_path, img)
    meta = {
        'image': os.path.basename(pgm_path),
        'mode': 'trinary',
        'resolution': res,
        'origin': [round(x0, 4), round(y0, 4), 0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.15,
    }
    with open(out_prefix + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    print(f'wrote {pgm_path} ({w_cells}x{h_cells} @ {res} m) and {out_prefix}.yaml; '
          f'{len(walls)} walls, {len(post_nodes)} posts')


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        print(__doc__)
        sys.exit(1)
    make_world(argv[0], argv[1])


if __name__ == '__main__':
    main()
