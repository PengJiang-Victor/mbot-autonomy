"""Read / write AprilTag map files.

Same format as mbot_sim's world tag files, so a recorded file can be compared
with (or used as) a simulator tag file:

  frame: map
  family: tagCustom48h12
  tags:
    - {id: 1, x: 2.12, y: 0.79, z: 0.06, yaw_deg: 180.0, n: 42, spread_m: 0.008}

yaw_deg is the direction the tag FACES (its outward normal) in the map frame.

Nested tags: each wall tag N (1-9) has a small tag 10*N printed in its centre, so both
give the same position and facing. tag_key() maps the inner ID onto the outer one, and
the recorder and the patrol treat a nested pair as ONE tag N.

Crate mode (tags on crates, Event 3 style): a crate carries tag 2p-1 on two opposite
faces and tag 2p on the other two. The recorder then writes one entry per crate, keyed
by the odd ID, with the crate centre and orientation:
    - {id: 1, x, y, yaw_deg (best-seen face), crate: true, cx, cy, crate_yaw_deg, crate_size,
       odd_yaw_deg, ...}
odd_yaw_deg: facing yaw of one face with the odd tag (the opposite face has it too; the
other two have the even tag). Missing in older files: then any face could be either.
"""
import math
import os
import tempfile

import numpy as np
import yaml


CRATE_SIZE = 0.10     # m, crate box edge (the tags are on its faces)
TAG_OFFSET = 0.001    # m, tag surface in front of the box face


def tag_key(tid, merge_nested=True, crate_mode=False):
    """Tag (or crate) a detection belongs to.
    merge_nested: inner tag 10*N (N = 1-9) -> N (it is printed in the centre of tag N).
    crate_mode:   tags 2p-1 and 2p are the faces of one crate -> key 2p-1 (the odd ID)."""
    tid = int(tid)
    if merge_nested and 10 <= tid <= 90 and tid % 10 == 0:
        tid //= 10
    if crate_mode and tid >= 1 and tid % 2 == 0:
        tid -= 1
    return tid


def crate_axis(yaws):
    """Crate orientation (deg, in [-45, 45)) from the facing yaws (deg) of tags on its
    faces: the faces are 90 deg apart, so average 4 * yaw on the circle."""
    a = np.radians(np.asarray(yaws, dtype=float)) * 4.0
    m = math.atan2(float(np.mean(np.sin(a))), float(np.mean(np.cos(a)))) / 4.0
    return math.degrees(m)


def odd_face_yaw(axis_deg, yaws_deg, odd_flags):
    """Facing yaw (deg) of a crate face carrying the odd tag 2p-1, from tag sightings:
    yaws_deg (facing yaw of each sighting) and odd_flags (True = the odd tag was seen).
    Majority vote on which pair of opposite faces the odd tag is on. None if no sightings."""
    yaws = np.asarray(yaws_deg, dtype=float)
    if yaws.size == 0:
        return None
    k = np.round((yaws - axis_deg) / 90.0).astype(int) % 2         # 0: axis pair, 1: the other
    votes = np.where(np.asarray(odd_flags, dtype=bool), k, 1 - k)  # pair holding the odd tag
    pair = int(np.mean(votes) > 0.5)
    return (axis_deg + 90.0 * pair + 180.0) % 360.0 - 180.0


def is_odd_face(face_yaw_deg, odd_yaw_deg):
    """True if a crate face (facing yaw, deg) carries the odd tag (same axis as odd_yaw_deg)."""
    return math.cos(2.0 * math.radians(face_yaw_deg - odd_yaw_deg)) > 0.0


def crate_faces(cx, cy, axis_deg, size=CRATE_SIZE):
    """The 4 faces of a crate: list of (x, y, yaw_deg) of each face centre and its
    outward normal, starting at axis_deg."""
    out = []
    for k in range(4):
        yaw = math.radians(axis_deg + 90.0 * k)
        d = size / 2 + TAG_OFFSET
        out.append((cx + d * math.cos(yaw), cy + d * math.sin(yaw), math.degrees(yaw)))
    return out


def crate_cells(info, shape, cx, cy, axis_deg, size, grow):
    """(rows, cols) of the OccupancyGrid cells covered by a crate, grown by `grow` (m)."""
    res, H, W = info.resolution, shape[0], shape[1]
    h = size / 2 + grow
    ox, oy = info.origin.position.x, info.origin.position.y
    r0, r1 = max(0, int((cy - 1.5 * h - oy) / res)), min(H, int((cy + 1.5 * h - oy) / res) + 1)
    c0, c1 = max(0, int((cx - 1.5 * h - ox) / res)), min(W, int((cx + 1.5 * h - ox) / res) + 1)
    ys, xs = np.mgrid[r0:r1, c0:c1]
    wx, wy = ox + (xs + 0.5) * res - cx, oy + (ys + 0.5) * res - cy
    a = math.radians(axis_deg)
    u, v = math.cos(a) * wx + math.sin(a) * wy, -math.sin(a) * wx + math.cos(a) * wy
    inside = (np.abs(u) <= h) & (np.abs(v) <= h)
    return ys[inside], xs[inside]


def crates_from_tags(tags, size=CRATE_SIZE, merge_nested=True):
    """Crate mode: {key: crate} from tag file entries. Entries the recorder wrote in
    crate mode (crate: true, cx, cy, crate_yaw_deg) are used directly; plain tag entries
    (recorded without crate mode) are turned into crate centres (tag pose minus half the
    crate along its normal) and merged per crate key (tags 2p-1 and 2p).
    crate = {id, cx, cy, axis_deg, size, x, y, yaw_deg (a seen face, for markers),
             odd_yaw_deg (a face with the odd tag, or None if unknown)}."""
    groups = {}
    for t in tags.values():
        key = tag_key(t['id'], merge_nested, crate_mode=True)
        if t.get('crate'):
            cx, cy = float(t['cx']), float(t['cy'])
            yaw = float(t.get('crate_yaw_deg', t['yaw_deg']))
            sz = float(t.get('crate_size', size))
        else:
            yaw = float(t['yaw_deg'])
            d = size / 2 + TAG_OFFSET
            cx = float(t['x']) - d * math.cos(math.radians(yaw))
            cy = float(t['y']) - d * math.sin(math.radians(yaw))
            sz = size
        groups.setdefault(key, []).append((cx, cy, yaw, sz, t))
    crates = {}
    for key, g in groups.items():
        cx = float(np.mean([e[0] for e in g]))
        cy = float(np.mean([e[1] for e in g]))
        first = g[0][4]
        axis = crate_axis([e[2] for e in g])
        # Which faces carry the odd tag: recorded (crate entries), else from plain tag entries
        odd = next((float(e[4]['odd_yaw_deg']) for e in g
                    if e[4].get('crate') and e[4].get('odd_yaw_deg') is not None), None)
        plain = [e for e in g if not e[4].get('crate')]
        if odd is None and plain:
            odd = odd_face_yaw(axis, [e[2] for e in plain], [int(e[4]['id']) % 2 == 1 for e in plain])
        crates[key] = {'id': key, 'cx': cx, 'cy': cy, 'axis_deg': axis,
                       'size': g[0][3], 'x': float(first['x']), 'y': float(first['y']),
                       'yaw_deg': float(first['yaw_deg']), 'odd_yaw_deg': odd}
    return crates


def save_tags(path, tags, family='tagCustom48h12', frame='map'):
    """tags: list of dicts with id, x, y, z, yaw_deg (+ optional n, spread_m)."""
    data = {
        'frame': frame,
        'family': family,
        'tags': [{k: (round(v, 4) if isinstance(v, float) else v) for k, v in t.items()}
                 for t in sorted(tags, key=lambda t: t['id'])],
    }
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    # Write to a temp file and rename, so the file is never half-written
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(path), prefix='.tags_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
    os.replace(tmp, path)


def load_tags(path, merge_nested=True):
    """Returns (family, {id: dict}). With merge_nested, an inner tag 10*N in the file
    (from an older recording) is folded into tag N; N's own entry wins if both exist."""
    with open(os.path.expanduser(path), 'r') as f:
        data = yaml.safe_load(f) or {}
    tags = {}
    for t in data.get('tags', []) or []:
        tid = int(t['id'])
        key = tag_key(tid, merge_nested)
        if key in tags and key != tid:
            continue                    # the outer tag's own entry is already there
        tags[key] = dict(t, id=key)
    return data.get('family', 'tagCustom48h12'), tags
