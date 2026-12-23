"""Event 2 patrol judge, scored from ground truth.

Rules (from the competition description):
  * A tag is surveyed when it comes within 50 cm of the camera (and in view), and the
    robot then stops and rotates 360 degrees before continuing.
  * Tags must be surveyed in ascending ID order: +25 per survey in the correct order.
  * The robot returns to the start: scored by final pose error tiers.

Approximations: a "360" is >= SPIN_REQUIRED of accumulated rotation while staying
within SPIN_RADIUS of where it started; it counts for the last tag approached within
APPROACH_LINK of that spot.
"""
import math

PATROL_DIST = 0.50
SPIN_REQUIRED = math.radians(350.0)
SPIN_RADIUS = 0.10
APPROACH_LINK = 0.25
STOPPED_TIME = 2.0
HOME_RADIUS = 0.5

# (dx, dy, dtheta_deg, points) - Event 2 Level 1 "pose return accuracy"
RETURN_TIERS = [(0.03, 0.03, 15.0, 200), (0.05, 0.05, 15.0, 150),
                (0.10, 0.10, 30.0, 100), (0.20, 0.20, 45.0, 50)]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PatrolJudge:
    def __init__(self, tag_ids, home, log):
        self.expected = sorted(tag_ids)
        self.home = home                    # (x, y, theta) in the world frame
        self.log = log
        self.surveyed = []                  # tag ids, in survey order
        self.pending = None                 # (tag id, x, y) of the last close approach
        self.closest = {}                   # tag id -> closest camera distance so far
        self.anchor = None                  # (x, y) where the current spin started
        self.spin = 0.0
        self.last_theta = None
        self.stopped_since = None
        self.reported_stop = False

    # Called at the camera rate with ground truth
    def update(self, t, x, y, theta, v, w, visible):
        """visible: {tag_id: camera distance} for tags in view right now."""
        for tid, d in visible.items():
            if d < self.closest.get(tid, math.inf):
                self.closest[tid] = d
            if d <= PATROL_DIST and tid not in self.surveyed:
                if self.pending is None or self.pending[0] != tid:
                    self.log(f'[judge] tag {tid} within {d*100:.0f} cm of the camera')
                self.pending = (tid, x, y)

        # Accumulate rotation while (roughly) in place
        if self.anchor is None or math.hypot(x - self.anchor[0], y - self.anchor[1]) > SPIN_RADIUS:
            self.anchor, self.spin = (x, y), 0.0
        elif self.last_theta is not None:
            self.spin += wrap(theta - self.last_theta)
        self.last_theta = theta

        if abs(self.spin) >= SPIN_REQUIRED:
            self.spin = 0.0
            if (self.pending is not None and
                    math.hypot(self.pending[1] - x, self.pending[2] - y) <= APPROACH_LINK):
                tid = self.pending[0]
                self.pending = None
                if tid not in self.surveyed:
                    self.surveyed.append(tid)
                    k = len(self.surveyed) - 1
                    ok = k < len(self.expected) and self.expected[k] == tid
                    self.log(f'[judge] tag {tid} SURVEYED (#{k+1}) - '
                             f'{"correct order" if ok else "WRONG ORDER, expected " + str(self.expected[k] if k < len(self.expected) else "none")}')
            else:
                self.log('[judge] 360 deg spin with no tag within 50 cm nearby (not counted)')

        # Stopped near home -> report the return score once per stop
        moving = abs(v) > 0.01 or abs(w) > 0.02
        if moving:
            self.stopped_since, self.reported_stop = None, False
        elif self.stopped_since is None:
            self.stopped_since = t
        elif (not self.reported_stop and t - self.stopped_since >= STOPPED_TIME
              and self.surveyed
              and math.hypot(x - self.home[0], y - self.home[1]) <= HOME_RADIUS):
            self.reported_stop = True
            self.log(self.report(x, y, theta))

    def order_points(self):
        return 25 * sum(1 for k, tid in enumerate(self.surveyed)
                        if k < len(self.expected) and self.expected[k] == tid)

    def report(self, x, y, theta):
        dx, dy = abs(x - self.home[0]), abs(y - self.home[1])
        dth = abs(math.degrees(wrap(theta - self.home[2])))
        ret = next((p for tx, ty, tth, p in RETURN_TIERS if dx < tx and dy < ty and dth < tth), 0)
        return (f'[judge] STOPPED AT HOME: error dx {dx*100:.1f} cm, dy {dy*100:.1f} cm, '
                f'dtheta {dth:.1f} deg -> return {ret} pts | surveyed {self.surveyed} '
                f'(expected {self.expected}) -> order {self.order_points()} pts')

    def status(self):
        return (f'surveyed={self.surveyed} expected={self.expected} '
                f'order_pts={self.order_points()} closest_cm='
                + str({k: round(v * 100) for k, v in sorted(self.closest.items())}))
