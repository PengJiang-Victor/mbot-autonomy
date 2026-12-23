"""Shared Event 3 geometry, tag IDs and the crate file.

Crates: a 100 mm box on a 17 mm pallet. Pair p (1-4) carries tag 2p-1 (odd) on the two
forkable faces and tag 2p (even) on the other two. Every face has the big tag (id,
90 mm) with the small tag (10 * id, 18 mm) nested in its centre.

Crate file (YAML), written by crate_recorder, read by warehouse; safe to edit by hand:
  frame: map
  crate_size: 0.1
  crates:
    - {name: UK1a, pair: 1, color: UK, x: 0.04, y: 1.74, yaw_deg: 45.0, observations: 57}
  yaw_deg = direction of a forkable face's outward normal (the other one is +180).
"""
import math
import os
import tempfile

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

# Crate (m)
CRATE_SIZE = 0.10
CRATE_HEIGHT = 0.117
SLOT_TOP = 0.01425          # slot top above the crate bottom
TAG_OFFSET = 0.001          # tag surface in front of the box face

# Robot (base_footprint frame, from the CAD / URDF)
CAMERA_X = 0.0575           # camera ahead of the axle
BODY_FRONT = 0.068          # uprights: the frontmost fixed part
TINE_TIP = 0.164            # fork tips ahead of the axle
TINE_TOP = 0.009            # tine top above the ground with the fork down

# Fork heights (m above fully down)
FORK_DOWN = 0.0
FORK_ENTRY = 0.0          # tines centred in the slot opening
FORK_CARRY = 0.015          # crate ~1 cm off the ground; crate top stays below the lidar
FORK_STACK = 0.132          # carried crate bottom ~1 cm above a 117 mm crate
FORK_RELEASE = 0.12        # stacked: crate rests on the one below, tines free in its slots


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def tag_info(tid):
    """(pair, odd, inner) for a crate tag id, or None for other ids.
    Big tags are 1-8, the nested small tags 10-80."""
    tid = int(tid)
    inner = False
    if tid >= 10 and tid % 10 == 0:
        tid //= 10
        inner = True
    if not 1 <= tid <= 8:
        return None
    return (tid + 1) // 2, tid % 2 == 1, inner


def tag_size(tid):
    info = tag_info(tid)
    if info is None:
        return None
    return 0.018 if info[2] else 0.090


def crate_from_tag(x, y, facing, odd, size=CRATE_SIZE):
    """Crate centre and forkable-axis yaw from one tag seen at (x, y) facing `facing`."""
    d = size / 2 + TAG_OFFSET
    cx, cy = x - d * math.cos(facing), y - d * math.sin(facing)
    axis = facing if odd else facing + math.pi / 2
    return cx, cy, axis


def axis_mod_pi(a):
    """Forkable axis in [-90, 90) deg (both forkable faces describe the same axis)."""
    a = wrap(a)
    if a >= math.pi / 2:
        a -= math.pi
    elif a < -math.pi / 2:
        a += math.pi
    return a


def load_crates(path):
    with open(path, 'r') as f:
        meta = yaml.safe_load(f) or {}
    out = []
    for k, c in enumerate(meta.get('crates', []) or []):
        out.append({
            'name': str(c.get('name', f'C{k}')),
            'pair': int(c['pair']),
            'color': str(c['color']),
            'x': float(c['x']), 'y': float(c['y']),
            'yaw': math.radians(float(c.get('yaw_deg', 0.0))),
            'size': float(meta.get('crate_size', CRATE_SIZE)),
        })
    return meta, out


def save_crates(path, crates, frame='map', size=CRATE_SIZE):
    rows = []
    for c in crates:
        row = {'name': c['name'], 'pair': int(c['pair']), 'color': c['color'],
               'x': round(float(c['x']), 4), 'y': round(float(c['y']), 4),
               'yaw_deg': round(math.degrees(float(c['yaw'])), 1)}
        for k in ('observations', 'precise'):
            if k in c:
                row[k] = c[k]
        rows.append(row)
    data = {'frame': frame, 'crate_size': size, 'crates': rows}
    d = os.path.dirname(os.path.abspath(path))
    os.makedirs(d, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=d, prefix='.crates_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write('# Event 3 crates (crate_recorder). yaw_deg = outward normal of a forkable face.\n'
                '# Color is UK (unknown) as recorded; set green / red and check pair here.\n')
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
    os.chmod(tmp, 0o644)          # mkstemp creates the file private (0600)
    os.replace(tmp, path)


def crate_cells(info, shape, c, grow):
    """Grid cells (rows, cols) covered by crate c (dict with x, y, yaw, size) grown by `grow`."""
    res = info.resolution
    h = c.get('size', CRATE_SIZE) / 2 + grow
    H, W = shape
    ox, oy = info.origin.position.x, info.origin.position.y
    r0, r1 = max(0, int((c['y'] - 1.5 * h - oy) / res)), min(H, int((c['y'] + 1.5 * h - oy) / res) + 1)
    c0, c1 = max(0, int((c['x'] - 1.5 * h - ox) / res)), min(W, int((c['x'] + 1.5 * h - ox) / res) + 1)
    if r0 >= r1 or c0 >= c1:
        return None
    ys, xs = np.mgrid[r0:r1, c0:c1]
    wx = ox + (xs + 0.5) * res - c['x']
    wy = oy + (ys + 0.5) * res - c['y']
    cs, sn = math.cos(c['yaw']), math.sin(c['yaw'])
    u, v = cs * wx + sn * wy, -sn * wx + cs * wy
    inside = (np.abs(u) <= h) & (np.abs(v) <= h)
    return ys[inside], xs[inside]


def nav_grid(grid, info, crates, extra_inflation, occ_thresh=65, crate_grow=0.01):
    """Planning grid: the map with the crates painted in (the lidar does not see them)
    and every obstacle grown by extra_inflation (the fork / a carried crate stick out
    in front of the robot, beyond navigation_node's own inflation)."""
    occ = grid >= occ_thresh
    for c in crates:
        cells = crate_cells(info, grid.shape, c, crate_grow)
        if cells is not None:
            occ[cells] = True
    nav = grid.copy()
    if extra_inflation > 0 and occ.any():
        dist = distance_transform_edt(~occ) * info.resolution
        nav[(dist < extra_inflation + 1e-9) & (grid >= 0)] = 100
    nav[occ] = 100
    return nav
