"""Event 3 (warehouse) crates for the simulator: pallets the forklift can pick up,
carry and stack, plus the judge.

Crate file format (YAML):
  crate_size: 0.10          # optional, footprint (m)
  crates:
    - {name: G1, pair: 1, color: green, x: 0.04, y: 1.74, yaw_deg: 45}
    - {name: R1, pair: 1, color: red,   x: 1.04, y: 1.23, yaw_deg: 0}
  pair p carries tags 2p-1 (odd, on the two forkable faces) and 2p (even, on the other
  two faces); each face has the big tag (id, 90 mm) with the small tag (10 * id, 18 mm)
  nested in its centre. yaw_deg = direction one forkable face points (its outward normal).

Geometry (measured on the real crates / robot CAD):
  crate: 100 mm box on a 17 mm pallet (117 mm). Fork slots 33 mm wide with a 12 mm gap
         between them, centred; slot opening 2.5 .. 14.25 mm above the crate bottom.
  fork:  two tines 14 mm wide at |y| 14..28 mm, x 65..164 mm ahead of the axle,
         4..9 mm above the ground with the fork down (height h adds to that).
  body:  x -125..68 mm, |y| <= 97 mm (wheels included).

Physics (simple, but strict where it matters for the mission):
  * The robot body hits any crate. The tines hit a crate unless they are inside its two
    slots (both edges of each tine within a slot, at slot height).
  * Raising the fork with the tines in the slots lifts the crate once the tine tops reach
    the slot tops, if at least MIN_INSERT of tine is under the crate (otherwise it would
    tip, so it is not lifted). A lifted crate moves with the robot.
  * Lowering a carried crate puts it down on whatever is below: the ground, or a crate.
    On a crate with its centre within STACK_TOL of that crate's centre it is stacked;
    farther off it topples and lands next to it.
  * A carried crate hits walls and crates it overlaps in height.
  * Lidar (scan plane LIDAR_Z) sees only crates whose height range covers the plane
    (a stacked crate on top of another, not a crate on the ground). The carried crate
    blocks the beams it covers once its top passes the plane, and the rack bars block
    RACK_SECTOR on both sides as soon as the fork is up (both closer than the lidar's
    minimum range, so those beams come back empty).
"""
import math

import numpy as np
import yaml

from mbot_sim.tags import Tag

CRATE_SIZE = 0.10
CRATE_HEIGHT = 0.117
PALLET_HEIGHT = 0.017
SLOT_Z = (0.0025, 0.01425)      # slot bottom / top above the crate bottom
SLOT_V = (0.006, 0.039)         # |v| of the slot edges across the forkable axis
TAG_Z = PALLET_HEIGHT + 0.05    # tag centre above the crate bottom
OUTER_TAG = 0.090
INNER_TAG = 0.018

BODY = (-0.125, 0.068, -0.097, 0.097)   # x min, x max, y min, y max (base frame)
TINE_X = (0.065, 0.164)
TINE_Y = (0.014, 0.028)                 # inner / outer edge |y| of each tine
TINE_Z = (0.004, 0.009)                 # tine bottom / top above the ground, fork down
LIDAR_Z = 0.042 + 0.14179               # scan plane above the ground (URDF)
RACK_SECTOR = (math.radians(29.0), math.radians(44.0))   # |beam angle| blocked by the racks
RACK_UP = 0.002                         # fork height (m) above which the racks block
MIN_INSERT = 0.06                       # m of tine under the crate needed to lift it
STACK_TOL = 0.04                        # m, centre offset for a stable stack
TOUCH_DIST = 0.005                      # m, judge: crates "touch" within this gap


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rect_poly(x0, x1, y0, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=np.float64)


def transform(poly, x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.column_stack([x + c * poly[:, 0] - s * poly[:, 1],
                            y + s * poly[:, 0] + c * poly[:, 1]])


def polys_overlap(a, b, margin=0.0):
    """Separating-axis test for two convex polygons (N x 2). margin > 0 grows the gap
    that still counts as overlapping."""
    for poly in (a, b):
        n = len(poly)
        for i in range(n):
            e = poly[(i + 1) % n] - poly[i]
            axis = np.array([-e[1], e[0]])
            norm = math.hypot(*axis)
            if norm < 1e-12:
                continue
            axis /= norm
            pa, pb = a @ axis, b @ axis
            if pa.max() + margin < pb.min() or pb.max() + margin < pa.min():
                return False
    return True


class Crate:
    def __init__(self, name, pair, color, x, y, yaw, size=CRATE_SIZE):
        self.name, self.pair, self.color = name, int(pair), color
        self.x, self.y, self.yaw, self.z = x, y, yaw, 0.0
        self.size = size
        self.state = 'ground'       # ground | carried | stacked
        self.rel = None             # (x, y, yaw) in the robot frame while carried
        self.below = None           # crate this one sits on
        self.above = None           # crate sitting on this one

    @property
    def odd_id(self):
        return 2 * self.pair - 1

    @property
    def even_id(self):
        return 2 * self.pair

    def poly(self, grow=0.0):
        h = self.size / 2 + grow
        return transform(rect_poly(-h, h, -h, h), self.x, self.y, self.yaw)

    def to_local(self, px, py):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = np.asarray(px) - self.x, np.asarray(py) - self.y
        return c * dx + s * dy, -s * dx + c * dy

    def z_range(self):
        return self.z, self.z + CRATE_HEIGHT

    def tags(self):
        """The 8 tags on this crate: (id, size) on each of the 4 faces."""
        out = []
        faces = ((self.yaw, self.odd_id), (self.yaw + math.pi, self.odd_id),
                 (self.yaw + math.pi / 2, self.even_id), (self.yaw - math.pi / 2, self.even_id))
        d = self.size / 2 + 0.001
        for phi, tid in faces:
            tx, ty = self.x + d * math.cos(phi), self.y + d * math.sin(phi)
            for t, size in ((tid, OUTER_TAG), (10 * tid, INNER_TAG)):
                tag = Tag(t, tx, ty, self.z + TAG_Z, wrap(phi), size, 0.0)
                tag.crate = self
                out.append(tag)
        return out


def segment_hits_box(p0, p1, crate, shrink=0.002):
    """Does the 3D segment p0 -> p1 pass through the crate's box?"""
    u0, v0 = crate.to_local(p0[0], p0[1])
    u1, v1 = crate.to_local(p1[0], p1[1])
    z0, z1 = p0[2], p1[2]
    h = crate.size / 2 - shrink
    lo = (-h, -h, crate.z + shrink)
    hi = (h, h, crate.z + CRATE_HEIGHT - shrink)
    t0, t1 = 0.0, 1.0
    for a, b, l, u in ((u0, u1, lo[0], hi[0]), (v0, v1, lo[1], hi[1]), (z0, z1, lo[2], hi[2])):
        d = b - a
        if abs(d) < 1e-12:
            if a < l or a > u:
                return False
            continue
        ta, tb = (l - a) / d, (u - a) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


class CrateWorld:
    def __init__(self, crates, log=print):
        self.crates = crates
        self.log = log
        self.carried = None
        self._last_score = None

    # ------------------------------------------------------------------ loading
    @staticmethod
    def load(path, rng=None, jitter_pos=0.0, jitter_yaw=0.0, shuffle_pairs=False, log=print):
        with open(path, 'r') as f:
            meta = yaml.safe_load(f) or {}
        size = float(meta.get('crate_size', CRATE_SIZE))
        rows = list(meta.get('crates', []) or [])
        rng = rng if rng is not None else np.random.default_rng()
        if shuffle_pairs:
            for color in ('green', 'red'):
                idx = [k for k, r in enumerate(rows) if r['color'] == color]
                pairs = [rows[k]['pair'] for k in idx]
                rng.shuffle(pairs)
                for k, p in zip(idx, pairs):
                    rows[k] = dict(rows[k], pair=p)
        crates = []
        for r in rows:
            x, y = float(r['x']), float(r['y'])
            yaw = math.radians(float(r.get('yaw_deg', 0.0)))
            if jitter_pos > 0:
                x += float(rng.uniform(-jitter_pos, jitter_pos))
                y += float(rng.uniform(-jitter_pos, jitter_pos))
            if jitter_yaw > 0:
                yaw += float(rng.uniform(-jitter_yaw, jitter_yaw))
            crates.append(Crate(str(r.get('name', f"{r['color'][0].upper()}{r['pair']}")),
                                r['pair'], str(r['color']), x, y, wrap(yaw), size))
        return CrateWorld(crates, log)

    # ------------------------------------------------------------------ robot geometry
    @staticmethod
    def body_poly(x, y, th):
        return transform(rect_poly(*BODY), x, y, th)

    @staticmethod
    def tine_polys(x, y, th):
        return [transform(rect_poly(TINE_X[0], TINE_X[1], s * TINE_Y[0], s * TINE_Y[1])
                          if s > 0 else rect_poly(TINE_X[0], TINE_X[1], -TINE_Y[1], -TINE_Y[0]),
                          x, y, th) for s in (1, -1)]

    @staticmethod
    def tine_points(x, y, th, n=21):
        """Sample points along both long edges of both tines (world frame), and their
        distance along the tine (robot x)."""
        xs = np.linspace(TINE_X[0], TINE_X[1], n)
        pts, along = [], []
        for yy in (TINE_Y[0], TINE_Y[1], -TINE_Y[0], -TINE_Y[1]):
            pts.append(np.column_stack([xs, np.full(n, yy)]))
            along.append(xs)
        pts = transform(np.vstack(pts), x, y, th)
        return pts, np.concatenate(along)

    def tines_in_slots(self, x, y, th, crate):
        """(ok, depth): ok = every tine point under the crate footprint is inside a slot;
        depth = length of tine under the crate (m)."""
        pts, along = self.tine_points(x, y, th)
        u, v = crate.to_local(pts[:, 0], pts[:, 1])
        h = crate.size / 2
        inside = (np.abs(u) <= h) & (np.abs(v) <= h)
        if not inside.any():
            return True, 0.0
        av = np.abs(v[inside])
        ok = bool(np.all((av >= SLOT_V[0]) & (av <= SLOT_V[1])))
        depth = float(along[inside].max() - along[inside].min()) + (TINE_X[1] - TINE_X[0]) / 20
        return ok, depth

    # ------------------------------------------------------------------ collisions
    def collision(self, x, y, th, fork_h, world):
        """None if the robot (+ fork + carried crate) at (x, y, th) is free, else
        (reason, crate or None)."""
        body = self.body_poly(x, y, th)
        tines = self.tine_polys(x, y, th)
        tz0, tz1 = TINE_Z[0] + fork_h, TINE_Z[1] + fork_h
        for c in self.crates:
            if c is self.carried:
                continue
            cp = c.poly()
            if polys_overlap(body, cp):
                return f'body hits crate {c.name}', c
            z0, z1 = c.z_range()
            if tz1 <= z0 or tz0 >= z1:
                continue                     # tines pass above / below this crate
            if not any(polys_overlap(t, cp) for t in tines):
                continue
            in_slot_height = c.z + SLOT_Z[0] <= tz0 and tz1 <= c.z + SLOT_Z[1]
            ok, _ = self.tines_in_slots(x, y, th, c)
            if not (in_slot_height and ok):
                why = 'not in the slots' if in_slot_height else 'at the wrong height'
                return f'fork jams on crate {c.name} ({why})', c
        # Fork tips against walls
        pts, _ = self.tine_points(x, y, th, n=5)
        for px, py in pts:
            if world.clearance(px, py) < 0.004:
                return 'fork hits a wall', None
        car = self.carried
        if car is not None:
            cp = self.carried_poly(x, y, th)
            z0, z1 = car.z_range()
            for c in self.crates:
                if c is car:
                    continue
                cz0, cz1 = c.z_range()
                if z1 <= cz0 or z0 >= cz1:
                    continue
                if polys_overlap(cp, c.poly()):
                    return f'carried crate hits crate {c.name}', c
            # sample the carried crate's outline against the walls
            for k in range(4):
                a, b = cp[k], cp[(k + 1) % 4]
                for s in np.linspace(0.0, 1.0, 6):
                    px, py = a + s * (b - a)
                    if world.clearance(px, py) < 0.004:
                        return 'carried crate hits a wall', None
        return None

    def carried_poly(self, x, y, th):
        c = self.carried
        rx, ry, ryaw = c.rel
        h = c.size / 2
        local = transform(rect_poly(-h, h, -h, h), rx, ry, ryaw)
        return transform(local, x, y, th)

    def move_blocked(self, cur, nxt, fork_h, world):
        """Reason the move cur -> nxt is blocked, or None. A move out of an existing
        contact (getting farther from that crate) is allowed."""
        hit = self.collision(nxt[0], nxt[1], nxt[2], fork_h, world)
        if hit is None:
            return None
        reason, crate = hit
        now = self.collision(cur[0], cur[1], cur[2], fork_h, world)
        if now is not None and crate is not None and now[1] is crate:
            if (math.hypot(nxt[0] - crate.x, nxt[1] - crate.y) >
                    math.hypot(cur[0] - crate.x, cur[1] - crate.y)):
                return None
        return reason

    # ------------------------------------------------------------------ fork / carrying
    def update_carried_pose(self, x, y, th):
        c = self.carried
        if c is None:
            return
        rx, ry, ryaw = c.rel
        cs, sn = math.cos(th), math.sin(th)
        c.x, c.y, c.yaw = x + cs * rx - sn * ry, y + sn * rx + cs * ry, wrap(th + ryaw)

    def fork_moved(self, pose, h_old, h_new):
        """Lift / lower crates as the fork moves from h_old to h_new. Returns messages."""
        x, y, th = pose
        events = []
        if self.carried is None and h_new > h_old:
            top_old, top_new = TINE_Z[1] + h_old, TINE_Z[1] + h_new
            for c in self.crates:
                if c.above is not None:
                    continue
                lift_at = c.z + SLOT_Z[1]
                if not (top_old < lift_at <= top_new):
                    continue
                if not (c.z + SLOT_Z[0] <= TINE_Z[0] + h_old):
                    continue
                ok, depth = self.tines_in_slots(x, y, th, c)
                if depth <= 0.0 or not ok:
                    continue
                if depth < MIN_INSERT:
                    events.append(f'crate {c.name}: only {depth * 100:.1f} cm of fork under it, '
                                  f'not lifted (it would tip)')
                    continue
                cs, sn = math.cos(th), math.sin(th)
                dx, dy = c.x - x, c.y - y
                c.rel = (cs * dx + sn * dy, -sn * dx + cs * dy, wrap(c.yaw - th))
                if c.below is not None:
                    c.below.above = None
                    c.below = None
                c.state = 'carried'
                self.carried = c
                events.append(f'LIFTED crate {c.name} (pair {c.pair}, {c.color}), '
                              f'{depth * 100:.1f} cm of fork under it')
                break
        c = self.carried
        if c is not None:
            c.z = h_new + TINE_Z[1] - SLOT_Z[1]
            support, sup = 0.0, None
            cp = c.poly()
            for d in self.crates:
                if d is c or d.above is not None:
                    continue
                if polys_overlap(cp, d.poly()) and d.z + CRATE_HEIGHT > support:
                    support, sup = d.z + CRATE_HEIGHT, d
            if c.z <= support:
                c.z = support
                c.rel = None
                self.carried = None
                if sup is None:
                    c.state = 'ground'
                    events.append(f'PUT DOWN crate {c.name} on the ground at '
                                  f'({c.x:.3f}, {c.y:.3f})')
                else:
                    off = math.hypot(c.x - sup.x, c.y - sup.y)
                    if off <= STACK_TOL:
                        c.state, c.below, sup.above = 'stacked', sup, c
                        events.append(f'STACKED crate {c.name} on {sup.name} '
                                      f'(centre offset {off * 100:.1f} cm)')
                    else:
                        a = math.atan2(c.y - sup.y, c.x - sup.x)
                        dist = (c.size + sup.size) / 2 * 1.2 + 0.005
                        c.x, c.y = sup.x + dist * math.cos(a), sup.y + dist * math.sin(a)
                        c.z, c.state = 0.0, 'ground'
                        events.append(f'TOPPLED: crate {c.name} put down {off * 100:.1f} cm off '
                                      f'the centre of {sup.name} (limit {STACK_TOL * 100:.0f} cm), '
                                      f'it fell next to it')
        return events

    # ------------------------------------------------------------------ sensors
    def lidar_boxes(self):
        """(cx, cy, yaw, size) of crates the scan plane hits (not the carried one)."""
        return [(c.x, c.y, c.yaw, c.size) for c in self.crates
                if c is not self.carried and c.z <= LIDAR_Z <= c.z + CRATE_HEIGHT]

    def lidar_blocked(self, beam_base, fork_h):
        """Mask of beams (angles in the base frame) blocked by the racks / carried crate."""
        a = np.angle(np.exp(1j * np.asarray(beam_base)))
        mask = np.zeros(a.shape, dtype=bool)
        if fork_h > RACK_UP:
            mask |= (np.abs(a) >= RACK_SECTOR[0]) & (np.abs(a) <= RACK_SECTOR[1])
        c = self.carried
        if c is not None and c.z + CRATE_HEIGHT > LIDAR_Z:
            rx, ry, ryaw = c.rel
            hit = ray_box(np.zeros_like(a), np.zeros_like(a), a, rx, ry, ryaw, c.size)
            mask |= np.isfinite(hit)
        return mask

    def camera_tags(self):
        tags = []
        for c in self.crates:
            tags += c.tags()
        return tags

    def occluded(self, cam_xyz, tag, corners_world):
        """Is the line from the camera to the tag centre or any corner blocked by a crate
        (other than the tag's own)?"""
        targets = [np.array([tag.x, tag.y, tag.z])] + list(corners_world)
        for c in self.crates:
            if c is tag.crate:
                continue
            for t in targets:
                if segment_hits_box(cam_xyz, t, c):
                    return True
        return False

    # ------------------------------------------------------------------ judge
    def score(self):
        """(total, [per-pair text]) under the Event 3 rules: +100 for a green crate
        stacked on its red pair, else +50 if the two touch."""
        total, lines = 0, []
        pairs = sorted({c.pair for c in self.crates})
        for p in pairs:
            g = [c for c in self.crates if c.pair == p and c.color == 'green']
            r = [c for c in self.crates if c.pair == p and c.color == 'red']
            if not g or not r:
                continue
            g, r = g[0], r[0]
            if g.state == 'stacked' and g.below is r:
                total += 100
                lines.append(f'pair {p}: STACKED (100)')
            elif (g.state != 'carried' and g.z == 0.0 and
                  polys_overlap(g.poly(), r.poly(), margin=TOUCH_DIST)):
                total += 50
                lines.append(f'pair {p}: touching (50)')
            else:
                state = g.state if g.state != 'stacked' else f'stacked on {g.below.name}'
                lines.append(f'pair {p}: {state}')
        return total, lines

    def status(self):
        total, lines = self.score()
        if total != self._last_score:
            if self._last_score is not None:
                self.log(f'WAREHOUSE SCORE {total} / {100 * len(lines)}: ' + '; '.join(lines))
            self._last_score = total
        return f'score {total}/{100 * len(lines)} | ' + ' | '.join(lines)


def ray_box(ox, oy, ang, cx, cy, yaw, size):
    """Distance along rays (ox, oy, ang) to a square (cx, cy, yaw, size); inf = miss."""
    c, s = math.cos(yaw), math.sin(yaw)
    lx = c * (ox - cx) + s * (oy - cy)
    ly = -s * (ox - cx) + c * (oy - cy)
    dx = c * np.cos(ang) + s * np.sin(ang)
    dy = -s * np.cos(ang) + c * np.sin(ang)
    h = size / 2
    with np.errstate(divide='ignore', invalid='ignore'):
        tx1, tx2 = (-h - lx) / dx, (h - lx) / dx
        ty1, ty2 = (-h - ly) / dy, (h - ly) / dy
    # rays parallel to a slab: inside it = (-inf, inf), outside = empty
    par_x = np.abs(dx) < 1e-12
    par_y = np.abs(dy) < 1e-12
    in_x = np.abs(lx) <= h
    in_y = np.abs(ly) <= h
    tx_lo = np.where(par_x, np.where(in_x, -np.inf, np.inf), np.minimum(tx1, tx2))
    tx_hi = np.where(par_x, np.where(in_x, np.inf, -np.inf), np.maximum(tx1, tx2))
    ty_lo = np.where(par_y, np.where(in_y, -np.inf, np.inf), np.minimum(ty1, ty2))
    ty_hi = np.where(par_y, np.where(in_y, np.inf, -np.inf), np.maximum(ty1, ty2))
    t_near = np.maximum(tx_lo, ty_lo)
    t_far = np.minimum(tx_hi, ty_hi)
    hit = (t_near <= t_far) & (t_far >= 0)
    return np.where(hit, np.maximum(t_near, 0.0), np.inf)
