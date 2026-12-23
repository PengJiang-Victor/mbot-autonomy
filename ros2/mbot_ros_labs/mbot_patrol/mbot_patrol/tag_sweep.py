#!/usr/bin/env python3
"""Level 1 camera coverage + tag sweep.

Exploration ends when the LIDAR has seen everything, but the camera only reads tags
up close. This node tracks which wall faces the camera has actually seen and makes
sure it sees the rest before Level 1 ends:

1. Coverage (always): a "face" is a free map cell next to a wall (so the two sides of
   a thin wall are separate faces). A face is covered when, in a frame taken while the
   robot was not turning fast, it was within view_range of the camera, inside the
   horizontal FOV, in direct line of sight, and seen within max_incidence of its normal.

2. Look-around (during exploration): exploration_node (look_around:=true) publishes
   /look_around/request at the start and at every frontier goal, and waits for
   /look_around/done. Then this node:
   a. dead_ends:=true: drives down every unvisited dead end (a corridor or alcove closed
      at the far end, see find_dead_ends) within dead_end_range, and stops
      dead_end_standoff in front of its end wall, facing it for refine_dwell;
   b. look_turns:=true: turns the robot toward uncovered faces in range, pausing at each
      heading so frames count;
   then answers /look_around/done.

3. Sweep (after /exploration_done): first visit every dead end not visited yet
   (dead_ends:=true), anywhere in the map. Then cluster the uncovered faces, drive to a viewpoint
   facing each cluster (nearest first), look around there. With sweep_narrow_only, only
   faces in narrow spaces (corridors, alcoves) are swept, and in tight spots the viewpoint
   may move closer to the wall, or to an angle to it, looking along the corridor. Unreachable viewpoints
   (planner failure / timeout) and viewpoints that did not help are blacklisted.
   Stops early once expected_tags tags are recorded (/recorded_tags from tag_recorder).

4. Refine (refine:=true): every tag still recorded from far detections only
   (precise: false on /recorded_tags/list) gets a short visit: drive ~0.6 m in front of
   it and face it for a moment, so the recorder gets close-up detections. Each tag is
   capped at refine_timeout; unreachable ones are skipped.

5. Return home: /goal_pose to home, then turn to the home heading. Publishes /level1_done.

Driving: /goal_pose -> navigation_node for travel; /waypoints (single in-place
waypoint) -> controller_node for turning. Never /cmd_vel (the controller owns it).
"""
import math
import subprocess
from enum import Enum

import cv2
import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt

from geometry_msgs.msg import Point, Pose2D, PoseStamped
from mbot_interfaces.msg import Pose2DArray
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import Bool, String, UInt32
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Mode(Enum):
    IDLE = 0        # exploring; serve look-around requests
    LOOK = 1        # executing a list of headings
    SWEEP = 2       # choose the next viewpoint
    DRIVE = 3       # driving to a viewpoint (or home)
    DONE = 4
    WAIT = 5        # pause, then call after_wait


class TagSweep(Node):
    def __init__(self):
        super().__init__('tag_sweep')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.camera_frame = p('camera_frame', 'camera').value
        # A wall face counts as checked once it was within view_range of the camera.
        # This is about DETECTING that a tag is there (Level 2 refines its pose up close),
        # so set it to the distance at which the real camera still detects tags.
        self.view_range = p('view_range', 1.0).value                 # m, camera -> face
        self.half_fov = math.radians(p('camera_hfov_deg', 62.2).value) / 2
        self.fov_margin = math.radians(p('fov_margin_deg', 5.0).value)
        self.max_incidence = math.radians(p('max_incidence_deg', 60.0).value)
        self.max_turn_rate = p('max_turn_rate', 0.6).value           # rad/s, frames above don't count
        self.occ_thresh = p('occupied_thresh', 65).value
        self.free_thresh = p('free_thresh', 20).value
        self.standoff = p('standoff', 0.8).value                     # m, viewpoint distance from a face
        # sweep_narrow_only: fallbacks when no spot ~standoff out from the wall fits
        self.close_standoffs = list(p('close_standoffs', [0.6, 0.5, 0.4, 0.3]).value)   # m
        self.oblique_angles = [math.radians(a) for a in
                               p('oblique_angles_deg', [30.0, 45.0, 55.0]).value]            # off the normal
        # Sweep only walls in narrow spaces (corridors, alcoves, dead ends), not open walls.
        # A face is narrow if the next wall straight out from it is within narrow_width
        # (corridor side wall), or the walls on both sides along it are (dead-end wall).
        self.narrow_only = p('sweep_narrow_only', False).value
        self.narrow_width = p('narrow_width', 0.7).value              # m
        # Look-around requests: turn toward unseen walls (exploration's look_around)
        self.look_turns = p('look_turns', True).value
        # Dead ends (corridors / alcoves no wider than narrow_width, closed at the far end):
        # drive down each one and face its end wall, once.
        self.dead_ends = p('dead_ends', False).value
        self.dead_end_range = p('dead_end_range', 2.5).value          # m, detours while exploring
        self.dead_end_budget = p('dead_end_budget', 90.0).value       # s per look-around request
        self.dead_end_standoff = p('dead_end_standoff', 0.35).value   # m, robot -> end wall
        self.dead_end_min_depth = p('dead_end_min_depth', 0.3).value  # m of corridor in front
        # At viewpoints: just face the target wall (false), or also turn toward every
        # other unseen wall in range (true, more turning).
        self.viewpoint_look_around = p('viewpoint_look_around', False).value
        # After exploration (and the dead-end pass): drive to a viewpoint facing each
        # unseen wall (true), or skip that and go straight to refine / home (false)
        self.wall_sweep = p('wall_sweep', True).value
        self.robot_clearance = p('robot_clearance', 0.17).value      # m, viewpoint distance from walls
        self.min_cluster_len = p('min_cluster_length', 0.12).value   # m of face cells
        self.expected_tags = p('expected_tags', 4).value
        self.sweep_time_limit = p('sweep_time_limit', 300.0).value   # s
        self.goal_timeout = p('goal_timeout', 45.0).value            # s per viewpoint
        self.dwell = p('dwell', 0.6).value                           # s pause at each heading
        self.heading_tol = math.radians(p('heading_tol_deg', 4.0).value)
        self.home = (p('home_x', 0.0).value, p('home_y', 0.0).value, p('home_theta', 0.0).value)
        self.refine = p('refine', True).value
        # Save the map when Level 1 is done (map_saver_cli -f <map_out>); '' = don't
        self.map_out = p('map_out', '').value
        self.refine_standoff = p('refine_standoff', 0.6).value        # m in front of the tag
        self.refine_timeout = p('refine_timeout', 20.0).value         # s per tag (drive + look)
        self.refine_dwell = p('refine_dwell', 1.5).value              # s facing the tag

        # Map-derived arrays (rebuilt on every /map)
        self.map_info = None
        self.grid = None            # int16 (H, W) occupancy, -1 unknown
        self.face = None            # bool (H, W) free cell next to a wall
        self.normal = None          # float (H, W, 2) unit normal out of the wall (0 if unknown)
        self.clearance = None       # float (H, W) m to nearest occupied/unknown cell
        self.covered = None         # bool (H, W), persists while the map geometry is unchanged
        self.narrow = None          # bool (H, W) face in a narrow space (sweep_narrow_only)

        self.v = 0.0
        self.w = 0.0
        self.tags_found = 0
        self.mode = Mode.IDLE
        self.look = None            # dict: headings, index, phase, timers, on_done
        self.look_seq_pending = None
        self.exploration_done = False
        self.sweep_start = None
        self.target = None          # dict: x, y, theta, sent, cluster rep, kind
        self.blacklist = []         # [(x, y)]
        self.path_failed = False
        self.arrived_since = None
        self.viewpoints_visited = 0
        self.home_attempts = []
        self.wait_until, self.after_wait = 0.0, None
        self.tag_list = {}          # id -> dict from /recorded_tags/list
        self.refine_queue = None    # tag ids still to refine (None = refine not started)
        self.dead_ends_done = []    # [(x, y)] end walls visited or tried
        self.de_queue, self.de_on_done, self.de_deadline = [], None, None
        self.final_dead_ends = False  # the after-exploration dead-end pass has started

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Odometry, '/gyrodom', self.on_odom, qos_profile_sensor_data)
        # latched (exploration_node publishes it latched): request #1 is sent before this
        # node is up, and would otherwise be lost
        self.create_subscription(UInt32, '/look_around/request', self.on_look_request, latched)
        self.create_subscription(Bool, '/exploration_done', self.on_exploration_done, latched)
        self.create_subscription(MarkerArray, '/recorded_tags', self.on_recorded_tags, 10)
        self.create_subscription(String, '/recorded_tags/list', self.on_tag_list, 10)
        self.create_subscription(Path, '/planned_path', self.on_planned_path, 10)

        self.look_done_pub = self.create_publisher(UInt32, '/look_around/done', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.waypoints_pub = self.create_publisher(Pose2DArray, '/waypoints', latched)
        self.done_pub = self.create_publisher(Bool, '/level1_done', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/tag_sweep/markers', 10)
        self.done_pub.publish(Bool(data=False))

        self.create_timer(0.2, self.update_coverage)
        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.publish_markers)
        self.get_logger().info('Tag sweep ready (waiting for look-around requests / exploration done)')

    # ================================================================== inputs
    def on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

    def on_recorded_tags(self, msg):
        self.tags_found = sum(1 for m in msg.markers if m.type == Marker.ARROW)

    def on_tag_list(self, msg):
        try:
            data = yaml.safe_load(msg.data) or {}
            self.tag_list = {int(t['id']): t for t in data.get('tags', []) or []}
            self.tags_found = max(self.tags_found, len(self.tag_list))
        except (yaml.YAMLError, KeyError, TypeError, ValueError):
            pass

    def on_planned_path(self, msg):
        if self.mode == Mode.DRIVE and self.target and self.target.get('sent') and not msg.poses:
            self.path_failed = True

    def on_look_request(self, msg):
        self.look_seq_pending = msg.data

    def on_exploration_done(self, msg):
        if msg.data and not self.exploration_done:
            self.exploration_done = True
            self.get_logger().info('Exploration done -> starting the tag sweep')

    def on_map(self, msg):
        info = msg.info
        H, W = info.height, info.width
        grid = np.array(msg.data, dtype=np.int16).reshape(H, W)
        same_geometry = (self.map_info is not None and self.map_info.width == W and
                         self.map_info.height == H and
                         abs(self.map_info.resolution - info.resolution) < 1e-9 and
                         abs(self.map_info.origin.position.x - info.origin.position.x) < 1e-6 and
                         abs(self.map_info.origin.position.y - info.origin.position.y) < 1e-6)
        if not same_geometry:
            if self.covered is not None:
                self.get_logger().warn('Map geometry changed; resetting camera coverage')
            self.covered = np.zeros((H, W), dtype=bool)
        self.map_info = info
        self.grid = grid

        occ = grid >= self.occ_thresh
        free = (grid >= 0) & (grid <= self.free_thresh)
        occ_u8 = occ.astype(np.uint8)
        near_wall = cv2.dilate(occ_u8, np.ones((3, 3), np.uint8)).astype(bool)
        self.face = free & near_wall

        # Normal = sum of unit vectors from nearby occupied cells to this cell
        r = 2
        offs = np.arange(-r, r + 1)
        dx, dy = np.meshgrid(offs, offs)
        d2 = (dx * dx + dy * dy).astype(np.float32)
        d2[r, r] = 1.0
        kx = (-dx / d2).astype(np.float32)
        ky = (-dy / d2).astype(np.float32)
        kx[r, r] = ky[r, r] = 0.0
        occ_f = occ.astype(np.float32)
        nx = cv2.filter2D(occ_f, -1, kx, borderType=cv2.BORDER_CONSTANT)
        ny = cv2.filter2D(occ_f, -1, ky, borderType=cv2.BORDER_CONSTANT)
        norm = np.hypot(nx, ny)
        ok = norm > 0.5          # weak / cancelling normals (e.g. in narrow gaps) are unusable
        n = np.zeros((H, W, 2), dtype=np.float32)
        n[ok, 0] = nx[ok] / norm[ok]
        n[ok, 1] = ny[ok] / norm[ok]
        self.normal = n
        self.face &= ok

        blocked = occ | (grid < 0)
        self.clearance = (distance_transform_edt(~blocked) * info.resolution
                          if blocked.any() else np.full((H, W), np.inf))
        self.narrow = self.narrow_faces(blocked) if self.narrow_only else None

    def narrow_faces(self, blocked):
        """Faces in a narrow space: the free run straight out from the wall is at most
        narrow_width (corridor side wall), or the free width along the wall, just in front
        of it, is (end wall of a corridor or alcove). Open walls and room corners are not."""
        out = np.zeros_like(self.face)
        rr, cc = np.nonzero(self.face)
        if rr.size == 0:
            return out
        res = self.map_info.resolution
        lim = self.narrow_width
        s = np.arange(res, lim + res, 0.5 * res)
        H, W = blocked.shape

        def free_run(ox, oy, dx, dy):     # m to the first blocked cell, inf if beyond lim
            r, c = self.to_cell(ox[:, None] + dx[:, None] * s, oy[:, None] + dy[:, None] * s)
            inside = (r >= 0) & (r < H) & (c >= 0) & (c < W)
            b = ~inside | blocked[np.clip(r, 0, H - 1), np.clip(c, 0, W - 1)]
            return np.where(b.any(axis=1), s[np.argmax(b, axis=1)], np.inf)

        fx, fy = self.cell_xy(rr, cc)
        nx, ny = self.normal[rr, cc, 0], self.normal[rr, cc, 1]
        across = free_run(fx, fy, nx, ny)
        qx, qy = fx + 0.08 * nx, fy + 0.08 * ny          # just in front of the wall
        along = free_run(qx, qy, -ny, nx) + free_run(qx, qy, ny, -nx)
        out[rr, cc] = (across <= lim) | (along <= lim)
        return out

    # ================================================================== geometry helpers
    def cell_xy(self, rows, cols):
        res = self.map_info.resolution
        return (self.map_info.origin.position.x + (cols + 0.5) * res,
                self.map_info.origin.position.y + (rows + 0.5) * res)

    def to_cell(self, x, y):
        res = self.map_info.resolution
        c = np.floor((np.asarray(x) - self.map_info.origin.position.x) / res).astype(np.int64)
        r = np.floor((np.asarray(y) - self.map_info.origin.position.y) / res).astype(np.int64)
        return r, c

    def line_of_sight(self, ox, oy, tx, ty):
        """Vectorized: True where the straight line from (ox, oy) to each (tx, ty) only
        crosses known-free cells (the last ~1.5 cells before the target are ignored)."""
        tx, ty = np.atleast_1d(tx), np.atleast_1d(ty)
        res = self.map_info.resolution
        d = np.hypot(tx - ox, ty - oy)
        n_steps = int(np.ceil(d.max() / (0.5 * res))) + 1 if d.size else 1
        s = np.linspace(0.0, 1.0, n_steps)[None, :]
        px = ox + (tx - ox)[:, None] * s
        py = oy + (ty - oy)[:, None] * s
        r, c = self.to_cell(px, py)
        H, W = self.grid.shape
        inside = (r >= 0) & (r < H) & (c >= 0) & (c < W)
        vals = np.where(inside, self.grid[np.clip(r, 0, H - 1), np.clip(c, 0, W - 1)], -1)
        bad = (vals >= self.occ_thresh) | (vals < 0)
        near_target = (1.0 - s) * d[:, None] <= 1.5 * res
        return ~np.any(bad & ~near_target, axis=1)

    def visible_faces(self, cx, cy, cam_yaw=None, only_uncovered=True):
        """Face cells the camera at (cx, cy) can see. cam_yaw=None: any heading.
        Returns (rows, cols, bearings)."""
        mask = self.face & ~self.covered if only_uncovered else self.face
        res = self.map_info.resolution
        r0, c0 = self.to_cell(cx, cy)
        k = int(np.ceil(self.view_range / res)) + 1
        H, W = mask.shape
        rs, re = max(0, r0 - k), min(H, r0 + k + 1)
        cs, ce = max(0, c0 - k), min(W, c0 + k + 1)
        rr, cc = np.nonzero(mask[rs:re, cs:ce])
        if rr.size == 0:
            return rr, cc, np.zeros(0)
        rr += rs
        cc += cs
        fx, fy = self.cell_xy(rr, cc)
        dx, dy = fx - cx, fy - cy
        d = np.hypot(dx, dy)
        keep = (d <= self.view_range) & (d >= 0.05)
        n = self.normal[rr, cc]
        cos_inc = -(n[:, 0] * dx + n[:, 1] * dy) / np.maximum(d, 1e-9)
        keep &= cos_inc >= math.cos(self.max_incidence)
        bearing = np.arctan2(dy, dx)
        if cam_yaw is not None:
            keep &= np.abs(np.angle(np.exp(1j * (bearing - cam_yaw)))) <= self.half_fov - self.fov_margin
        rr, cc, fx, fy, bearing = rr[keep], cc[keep], fx[keep], fy[keep], bearing[keep]
        if rr.size:
            los = self.line_of_sight(cx, cy, fx, fy)
            rr, cc, bearing = rr[los], cc[los], bearing[los]
        return rr, cc, bearing

    def pose(self, frame):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
        except TransformException:
            return None
        t = tf.transform
        return t.translation.x, t.translation.y, yaw_from_quat(t.rotation), t

    # ================================================================== coverage
    def update_coverage(self):
        if self.grid is None or abs(self.w) > self.max_turn_rate:
            return
        cam = self.pose(self.camera_frame)
        if cam is None:
            return
        cx, cy, _, t = cam
        q = t.rotation
        # camera optical axis (z) in the map frame, projected onto the floor
        zx = 2.0 * (q.x * q.z + q.w * q.y)
        zy = 2.0 * (q.y * q.z - q.w * q.x)
        cam_yaw = math.atan2(zy, zx)
        rr, cc, _ = self.visible_faces(cx, cy, cam_yaw, only_uncovered=True)
        self.covered[rr, cc] = True

    # ================================================================== look-around
    def plan_headings(self, x, y, yaw):
        """Fewest headings that point the camera at every uncovered face in range."""
        _, _, b = self.visible_faces(x, y, None, only_uncovered=True)
        if b.size < 3:      # a couple of stray cells isn't worth a turn
            return []
        b = np.sort(np.mod(b, 2 * np.pi))
        gaps = np.diff(np.concatenate([b, [b[0] + 2 * np.pi]]))
        start = (int(np.argmax(gaps)) + 1) % b.size      # begin after the largest empty gap
        b = np.concatenate([b[start:], b[:start] + 2 * np.pi])
        # 1 deg tighter than the coverage check, so faces at the edge of a view still count
        span = 2 * (self.half_fov - self.fov_margin) - math.radians(2.0)
        headings, i = [], 0
        while i < b.size:
            lo = b[i]
            headings.append(wrap(lo + span / 2))
            while i < b.size and b[i] <= lo + span:
                i += 1
        # Visit in the rotation direction with the smaller total turn
        ccw = sorted(headings, key=lambda h: np.mod(h - yaw, 2 * np.pi))
        cw = sorted(headings, key=lambda h: np.mod(yaw - h, 2 * np.pi))
        ccw_cost = np.mod(ccw[-1] - yaw, 2 * np.pi)
        cw_cost = np.mod(yaw - cw[-1], 2 * np.pi)
        return ccw if ccw_cost <= cw_cost else cw

    def start_look(self, on_done, headings=None, reason='', dwell=None):
        self.look = {'headings': headings, 'i': 0, 'phase': 'settle', 't': self.now_s(),
                     'on_done': on_done, 'reason': reason,
                     'dwell': self.dwell if dwell is None else dwell}
        self.mode = Mode.LOOK

    def step_look(self):
        L = self.look
        base = self.pose(self.base_frame)
        if base is None:
            return
        x, y, yaw, _ = base
        now = self.now_s()
        stopped = abs(self.v) < 0.02 and abs(self.w) < 0.05

        if L['phase'] == 'settle':                     # let the robot finish its last move
            if not (stopped or now - L['t'] > 3.0):
                return
            if L['headings'] is None:
                L['headings'] = self.plan_headings(x, y, yaw) if self.grid is not None else []
            if L['headings']:
                self.get_logger().info(
                    f'Look-around{L["reason"]}: {len(L["headings"])} heading(s) '
                    f'{[round(math.degrees(h)) for h in L["headings"]]}')
            L['phase'] = 'send'

        if L['phase'] == 'send':
            if L['i'] >= len(L['headings']):
                self.mode = Mode.IDLE
                on_done, self.look = L['on_done'], None
                on_done()
                return
            h = L['headings'][L['i']]
            msg = Pose2DArray()
            msg.poses = [Pose2D(x=x, y=y, theta=h)]
            self.waypoints_pub.publish(msg)
            L['phase'], L['t'] = 'turn', now
            return

        h = L['headings'][L['i']]
        if L['phase'] == 'turn':
            if (abs(wrap(yaw - h)) < self.heading_tol and stopped) or now - L['t'] > 8.0:
                L['phase'], L['t'] = 'dwell', now
            return
        if L['phase'] == 'dwell' and now - L['t'] >= L['dwell']:
            L['i'] += 1
            L['phase'] = 'send'

    # ================================================================== sweep
    def uncovered_clusters(self, chunk_len=None):
        """Groups of uncovered faces that one viewpoint can see: split by which way the
        wall faces (8 directions), then into runs of at most chunk_len along the wall."""
        if chunk_len is None:   # width of wall one view covers from the standoff distance
            chunk_len = max(0.3, 2 * self.standoff * math.tan(self.half_fov - self.fov_margin))
        mask = self.face & ~self.covered
        if self.narrow_only and self.narrow is not None:
            mask &= self.narrow
        if not mask.any():
            return []
        res = self.map_info.resolution
        link = max(1, int(round(0.06 / res)))
        kernel = np.ones((2 * link + 1, 2 * link + 1), np.uint8)
        min_cells = max(3, int(self.min_cluster_len / res))
        ang = np.arctan2(self.normal[..., 1], self.normal[..., 0])
        dir_bin = np.mod(np.round(ang / (np.pi / 4)).astype(int), 8)
        clusters = []
        for d in range(8):
            m = (mask & (dir_bin == d)).astype(np.uint8)
            if not m.any():
                continue
            n, labels = cv2.connectedComponents(cv2.dilate(m, kernel), connectivity=8)
            rr, cc = np.nonzero(m)
            lab = labels[rr, cc]
            tang = (-math.sin(d * np.pi / 4), math.cos(d * np.pi / 4))
            for k in range(1, n):
                sel = lab == k
                if sel.sum() < min_cells:
                    continue
                r_k, c_k = rr[sel], cc[sel]
                x, y = self.cell_xy(r_k, c_k)
                t = x * tang[0] + y * tang[1]
                span = t.max() - t.min()
                pieces = max(1, int(math.ceil(span / chunk_len)))
                idx = np.minimum(((t - t.min()) / (span / pieces + 1e-9)).astype(int), pieces - 1)
                for j in range(pieces):
                    s = idx == j
                    if s.sum() >= min_cells:
                        clusters.append((r_k[s], c_k[s]))
        return clusters

    def viewpoint_for(self, rows, cols):
        fx, fy = self.cell_xy(rows, cols)
        mx, my = fx.mean(), fy.mean()
        i = int(np.argmin(np.hypot(fx - mx, fy - my)))
        tx, ty = float(fx[i]), float(fy[i])
        n = self.normal[rows, cols].mean(axis=0)
        if np.hypot(*n) < 0.3:
            n = self.normal[rows[i], cols[i]]
        n = n / max(np.hypot(*n), 1e-9)
        tangent = np.array([-n[1], n[0]])
        H, W = self.grid.shape
        # (distance along the normal, angle off the normal, lateral shift): the usual spots
        # ~standoff straight out from the wall. With sweep_narrow_only, if none fits (in a
        # narrow corridor or a short alcove round a corner they land behind the corner or
        # too close to the opposite wall) also try closer spots, then spots at an angle to
        # the wall (looking along the corridor; within max_incidence, as tag_recorder).
        cands = [(s, 0.0, lat)
                 for s in (self.standoff, self.standoff - 0.1, self.standoff + 0.1, self.standoff + 0.2)
                 for lat in (0.0, 0.1, -0.1, 0.2, -0.2)]
        if self.narrow_only:
            cands += [(s, 0.0, lat) for s in self.close_standoffs for lat in (0.0, 0.05, -0.05)]
            cands += [(s, math.copysign(a, sgn), 0.0)
                      for a in self.oblique_angles if a < self.max_incidence
                      for s in (0.6, 0.5, 0.4, 0.3, 0.8) for sgn in (1.0, -1.0)]
        for stand, ang, lat in cands:
            dirx = math.cos(ang) * n[0] + math.sin(ang) * tangent[0]
            diry = math.cos(ang) * n[1] + math.sin(ang) * tangent[1]
            px = tx + dirx * stand + tangent[0] * lat
            py = ty + diry * stand + tangent[1] * lat
            if math.hypot(px - tx, py - ty) > self.view_range - 0.05:
                continue
            if any(math.hypot(px - bx, py - by) < 0.15 for bx, by in self.blacklist):
                continue
            r, c = self.to_cell(px, py)
            if not (0 <= r < H and 0 <= c < W) or self.clearance[r, c] < self.robot_clearance:
                continue
            if not self.line_of_sight(px, py, np.array([tx]), np.array([ty]))[0]:
                continue
            return {'x': px, 'y': py, 'theta': math.atan2(ty - py, tx - px), 'tx': tx, 'ty': ty,
                    'size': len(rows)}
        return None

    # ------------------------------------------------------------------ dead ends
    def find_dead_ends(self):
        """Dead ends in the current map: a stretch of wall with walls on both sides, no
        more than narrow_width apart, that stay about as far apart for at least
        dead_end_min_depth in front of it (a corridor or alcove closed at this end).
        Room corners fail that last test (the gap widens with distance).
        Returns [dict(x, y, theta: goal facing the end wall; tx, ty: end wall)]."""
        if self.grid is None:
            return []
        g = self.grid
        occ = g >= self.occ_thresh
        free = (g >= 0) & (g <= self.free_thresh)
        rr, cc = np.nonzero(self.face)
        if rr.size == 0:
            return []
        res = self.map_info.resolution
        lim = self.narrow_width
        s = np.arange(res, lim + res, 0.5 * res)
        H, W = g.shape

        def wall_dist(ox, oy, dx, dy):
            # m to the first non-free cell if it is a wall; inf if unknown, off the map or
            # beyond lim (an unmapped side is not evidence of a wall)
            r, c = self.to_cell(ox[:, None] + dx[:, None] * s, oy[:, None] + dy[:, None] * s)
            inside = (r >= 0) & (r < H) & (c >= 0) & (c < W)
            r, c = np.clip(r, 0, H - 1), np.clip(c, 0, W - 1)
            stop = ~inside | ~free[r, c]
            first = np.argmax(stop, axis=1)
            hit = stop[np.arange(len(first)), first]
            is_wall = occ[r[np.arange(len(first)), first], c[np.arange(len(first)), first]]
            return np.where(hit & is_wall, s[first], np.inf)

        fx, fy = self.cell_xy(rr, cc)
        nx, ny = self.normal[rr, cc, 0], self.normal[rr, cc, 1]

        def width(off):
            qx, qy = fx + off * nx, fy + off * ny
            return wall_dist(qx, qy, -ny, nx) + wall_dist(qx, qy, ny, -nx)

        near, deep = width(0.08), width(self.dead_end_min_depth)
        ok = (near <= lim) & (deep <= lim)
        ok[ok] &= np.abs(deep[ok] - near[ok]) <= 0.15     # parallel sides: not a room corner
        pr, pc = self.to_cell(fx + self.dead_end_min_depth * nx, fy + self.dead_end_min_depth * ny)
        inside = (pr >= 0) & (pr < H) & (pc >= 0) & (pc < W)
        ok &= inside & free[np.clip(pr, 0, H - 1), np.clip(pc, 0, W - 1)]
        if not ok.any():
            return []

        m = np.zeros(g.shape, np.uint8)
        m[rr[ok], cc[ok]] = 1
        link = max(1, int(round(0.06 / res)))
        n_lab, labels = cv2.connectedComponents(
            cv2.dilate(m, np.ones((2 * link + 1, 2 * link + 1), np.uint8)), connectivity=8)
        r_ok, c_ok = rr[ok], cc[ok]
        lab = labels[r_ok, c_ok]
        min_cells = max(3, int(self.min_cluster_len / res))
        out = []
        for k in range(1, n_lab):
            sel = lab == k
            if sel.sum() < min_cells:
                continue
            r_k, c_k = r_ok[sel], c_ok[sel]
            x, y = self.cell_xy(r_k, c_k)
            i = int(np.argmin(np.hypot(x - x.mean(), y - y.mean())))
            tx, ty = float(x[i]), float(y[i])
            n = self.normal[r_k, c_k].mean(axis=0)
            n = n / max(float(np.hypot(*n)), 1e-9)
            for d in (self.dead_end_standoff, self.dead_end_standoff - 0.05,
                      self.dead_end_standoff + 0.05, self.dead_end_standoff + 0.1,
                      self.dead_end_standoff - 0.1):
                px, py = tx + n[0] * d, ty + n[1] * d
                r, c = self.to_cell(px, py)
                if not (0 <= r < H and 0 <= c < W) or self.clearance[r, c] < self.robot_clearance:
                    continue
                if not self.line_of_sight(px, py, np.array([tx]), np.array([ty]))[0]:
                    continue
                out.append({'x': px, 'y': py, 'theta': math.atan2(-n[1], -n[0]),
                            'tx': tx, 'ty': ty})
                break
            else:
                self.get_logger().warn(f'Dead end at ({tx:.2f}, {ty:.2f}): no room to stop in '
                                       f'front of it (narrower than the robot needs?)',
                                       throttle_duration_sec=30.0)
        return out

    def start_dead_ends(self, max_dist, on_done, budget=None):
        """Visit the unvisited dead ends within max_dist (nearest first), then on_done()."""
        base = self.pose(self.base_frame)
        if (not self.dead_ends or base is None or self.grid is None
                or self.tags_found >= self.expected_tags):
            return on_done()
        x, y = base[0], base[1]
        todo = [d for d in self.find_dead_ends()
                if math.hypot(d['tx'] - x, d['ty'] - y) <= max_dist and not self.dead_end_seen(d)]
        todo.sort(key=lambda d: math.hypot(d['x'] - x, d['y'] - y))
        self.de_queue, self.de_on_done = todo, on_done
        self.de_deadline = None if budget is None else self.now_s() + budget
        if todo:
            self.get_logger().info(f'{len(todo)} dead end(s) to drive down: ' + ', '.join(
                f'({d["tx"]:.2f}, {d["ty"]:.2f})' for d in todo))
        self.next_dead_end()

    def dead_end_seen(self, d):
        return any(math.hypot(d['tx'] - ex, d['ty'] - ey) < 0.3 for ex, ey in self.dead_ends_done)

    def next_dead_end(self):
        while self.de_queue:
            if self.tags_found >= self.expected_tags:
                break
            if self.de_deadline is not None and self.now_s() > self.de_deadline:
                self.get_logger().info('Dead-end time budget used; the rest after exploring')
                break
            d = self.de_queue.pop(0)
            if self.dead_end_seen(d):
                continue
            self.dead_ends_done.append((d['tx'], d['ty']))
            self.get_logger().info(f'Dead end: driving to ({d["x"]:.2f}, {d["y"]:.2f}) to face '
                                   f'its end wall at ({d["tx"]:.2f}, {d["ty"]:.2f})')
            self.target = dict(d, kind='dead_end', sent=True, t=self.now_s())
            self.send_goal(d['x'], d['y'], d['theta'])
            self.mode = Mode.DRIVE
            return
        self.de_queue = []
        on_done, self.de_on_done = self.de_on_done, None
        self.mode = Mode.IDLE
        if on_done:
            on_done()

    def send_goal(self, x, y, theta):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
        self.path_failed = False
        self.arrived_since = None
        self.goal_pub.publish(msg)

    def step_sweep(self):
        base = self.pose(self.base_frame)
        if base is None or self.grid is None:
            return
        if self.dead_ends and not self.final_dead_ends:
            self.final_dead_ends = True       # then back to SWEEP via next_dead_end -> IDLE
            return self.start_dead_ends(math.inf, lambda: None)
        now = self.now_s()
        if self.sweep_start is None:
            self.sweep_start = now
        x, y, _, _ = base
        if self.tags_found >= self.expected_tags:
            self.get_logger().info(f'All {self.expected_tags} tags recorded')
            return self.refine_or_home()
        if now - self.sweep_start > self.sweep_time_limit:
            self.get_logger().warn('Sweep time limit reached')
            return self.refine_or_home()
        if not self.wall_sweep:
            self.get_logger().info('Wall sweep off (dead ends only); skipping viewpoints')
            return self.refine_or_home()

        best = None
        for rows, cols in self.uncovered_clusters():
            vp = self.viewpoint_for(rows, cols)
            if vp is None:
                continue
            d = math.hypot(vp['x'] - x, vp['y'] - y)
            if best is None or d < best[0]:
                best = (d, vp)
        if best is None:
            self.get_logger().info(
                f'No reachable unseen walls left ({self.tags_found}/{self.expected_tags} tags)')
            return self.refine_or_home()

        vp = best[1]
        vp['kind'], vp['sent'], vp['t'] = 'viewpoint', True, now
        self.target = vp
        self.viewpoints_visited += 1
        self.get_logger().info(
            f'Viewpoint #{self.viewpoints_visited}: ({vp["x"]:.2f}, {vp["y"]:.2f}) facing '
            f'unseen wall at ({vp["tx"]:.2f}, {vp["ty"]:.2f}), {vp["size"]} cells')
        self.send_goal(vp['x'], vp['y'], vp['theta'])
        self.mode = Mode.DRIVE

    def step_drive(self):
        T = self.target
        base = self.pose(self.base_frame)
        if base is None:
            return
        x, y, _, _ = base
        now = self.now_s()
        if self.path_failed or now - T['t'] > T.get('timeout', self.goal_timeout):
            why = 'no path' if self.path_failed else 'timeout'
            self.get_logger().warn(f'{T["kind"]} ({T["x"]:.2f}, {T["y"]:.2f}) failed ({why})')
            if T['kind'] == 'home':
                return self.home_failed(now)
            if T['kind'] == 'refine':
                return self.next_refine()
            if T['kind'] == 'dead_end':
                return self.next_dead_end()
            self.blacklist.append((T['x'], T['y']))
            self.mode = Mode.SWEEP
            return
        close = math.hypot(x - T['x'], y - T['y']) < 0.10
        stopped = abs(self.v) < 0.02 and abs(self.w) < 0.05
        if close and stopped:
            if self.arrived_since is None:
                self.arrived_since = now
            if now - self.arrived_since >= 0.5:
                if T['kind'] == 'home':
                    self.start_look(self.finish, headings=[self.home[2]], reason=' (home heading)')
                    return
                if T['kind'] == 'refine':
                    self.start_look(self.next_refine, headings=[T['theta']],
                                    reason=f' (refine tag {T["tag"]})', dwell=self.refine_dwell)
                    return
                if T['kind'] == 'dead_end':
                    # Face the end wall for a moment (side walls left unseen: the sweep)
                    self.start_look(self.next_dead_end, headings=[T['theta']],
                                    reason=' (dead end)', dwell=self.refine_dwell)
                    return
                # Face the wall first, then cover whatever else is unseen around here
                headings = [T['theta']]
                if self.viewpoint_look_around:
                    rest = self.plan_headings(x, y, T['theta'])
                    headings += [h for h in rest if abs(wrap(h - T['theta'])) > 0.2]
                self.start_look(self.after_viewpoint, headings=headings, reason=' (viewpoint)')
        else:
            self.arrived_since = None

    def after_viewpoint(self):
        T = self.target
        r, c = self.to_cell(T['tx'], T['ty'])
        if self.face[r, c] and not self.covered[r, c]:
            # the wall we came for is still unseen from here: don't pick this spot again
            self.blacklist.append((T['x'], T['y']))
        self.mode = Mode.SWEEP

    # ------------------------------------------------------------------ refine
    def refine_or_home(self):
        if not self.refine or self.refine_queue is not None:
            return self.go_home()
        base = self.pose(self.base_frame)
        x, y = (base[0], base[1]) if base else self.home[:2]
        far = [t for t in self.tag_list.values() if not t.get('precise', True)]
        far.sort(key=lambda t: math.hypot(t['x'] - x, t['y'] - y))
        self.refine_queue = [int(t['id']) for t in far]
        if self.refine_queue:
            self.get_logger().info(f'Refining far-only tags {self.refine_queue} before going home')
        self.next_refine()

    def refine_viewpoint(self, t):
        yaw = math.radians(float(t['yaw_deg']))
        nx, ny = math.cos(yaw), math.sin(yaw)
        tx, ty = float(t['x']) + 0.03 * nx, float(t['y']) + 0.03 * ny   # just in front of the tag
        H, W = self.grid.shape
        for stand in (self.refine_standoff, self.refine_standoff - 0.1, self.refine_standoff + 0.15):
            for ang in (0.0, 0.25, -0.25, 0.5, -0.5):      # rad, swing around the tag's normal
                px = tx + stand * math.cos(yaw + ang)
                py = ty + stand * math.sin(yaw + ang)
                r, c = self.to_cell(px, py)
                if not (0 <= r < H and 0 <= c < W) or self.clearance[r, c] < self.robot_clearance:
                    continue
                if not self.line_of_sight(px, py, np.array([tx]), np.array([ty]))[0]:
                    continue
                return px, py, math.atan2(ty - py, tx - px)
        return None

    def next_refine(self):
        while self.refine_queue:
            tid = self.refine_queue.pop(0)
            t = self.tag_list.get(tid)
            if t is None or t.get('precise', True):
                continue
            vp = self.refine_viewpoint(t) if self.grid is not None else None
            if vp is None:
                self.get_logger().warn(f'Refine tag {tid}: no reachable spot in front of it; skipping')
                continue
            self.get_logger().info(f'Refine tag {tid}: going to ({vp[0]:.2f}, {vp[1]:.2f})')
            self.target = {'x': vp[0], 'y': vp[1], 'theta': vp[2], 'kind': 'refine', 'tag': tid,
                           'sent': True, 't': self.now_s(), 'timeout': self.refine_timeout}
            self.send_goal(*vp)
            self.mode = Mode.DRIVE
            return
        self.go_home()

    def go_home(self):
        self.home_attempts = []          # goals tried: (x, y)
        self.send_home_goal(self.home[0], self.home[1])

    def send_home_goal(self, x, y):
        self.home_attempts.append((x, y))
        self.target = {'x': x, 'y': y, 'theta': self.home[2], 'kind': 'home', 'sent': True,
                       't': self.now_s()}
        self.send_goal(x, y, self.home[2])
        self.mode = Mode.DRIVE

    def home_failed(self, now):
        """Home unreachable in the current map (e.g. inside an inflated wall after SLAM
        drift): wait a moment, retry once, then try the nearest reachable spots around
        home, then give up and finish where we are."""
        if len(self.home_attempts) == 1:
            self.mode = Mode.WAIT
            self.wait_until, self.after_wait = now + 2.0, lambda: self.send_home_goal(*self.home[:2])
            return
        alt = self.near_home_alternative()
        if alt is not None and len(self.home_attempts) < 6:
            self.get_logger().warn(f'Home unreachable; trying nearby ({alt[0]:.2f}, {alt[1]:.2f})')
            return self.send_home_goal(*alt)
        self.get_logger().error('Could not reach home; finishing where the robot is')
        return self.finish()

    def near_home_alternative(self):
        if self.grid is None:
            return None
        hx, hy = self.home[:2]
        res = self.map_info.resolution
        k = int(0.4 / res)
        r0, c0 = self.to_cell(hx, hy)
        H, W = self.grid.shape
        rs, re, cs, ce = max(0, r0 - k), min(H, r0 + k + 1), max(0, c0 - k), min(W, c0 + k + 1)
        ok = self.clearance[rs:re, cs:ce] >= self.robot_clearance
        rr, cc = np.nonzero(ok)
        if rr.size == 0:
            return None
        xs, ys = self.cell_xy(rr + rs, cc + cs)
        d = np.hypot(xs - hx, ys - hy)
        for i in np.argsort(d):
            x, y = float(xs[i]), float(ys[i])
            if all(math.hypot(x - ax, y - ay) > 0.05 for ax, ay in self.home_attempts):
                return x, y
        return None

    def finish(self):
        self.mode = Mode.DONE
        base = self.pose(self.base_frame)
        if base:
            x, y, yaw, _ = base
            self.get_logger().info(
                f'LEVEL 1 DONE: {self.tags_found}/{self.expected_tags} tags '
                f'(precise: {sorted(k for k, t in self.tag_list.items() if t.get("precise", True))}, '
                f'far only: {sorted(k for k, t in self.tag_list.items() if not t.get("precise", True))}), '
                f'{self.viewpoints_visited} viewpoints; final pose ({x:.3f}, {y:.3f}, '
                f'{math.degrees(yaw):.1f} deg) vs home ({self.home[0]:.2f}, {self.home[1]:.2f}, '
                f'{math.degrees(self.home[2]):.0f} deg)')
        self.done_pub.publish(Bool(data=True))
        if self.map_out:
            # --free 0.15: keep unknown cells unknown when the map is loaded again
            cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', self.map_out,
                   '--free', '0.15', '--occ', '0.65']
            self.get_logger().info(f'Saving the map: {" ".join(cmd)}')
            subprocess.Popen(cmd)

    # ================================================================== main loop
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def answer_look(self, seq):
        def done():
            self.look_done_pub.publish(UInt32(data=seq))
        return done

    def step(self):
        if self.mode == Mode.LOOK:
            return self.step_look()
        if self.mode == Mode.IDLE:
            if self.look_seq_pending is not None:
                seq, self.look_seq_pending = self.look_seq_pending, None

                def after_dead_ends():
                    if self.look_turns:
                        self.start_look(self.answer_look(seq), reason=f' #{seq}')
                    else:
                        self.answer_look(seq)()
                self.start_dead_ends(self.dead_end_range, after_dead_ends,
                                     budget=self.dead_end_budget)
                return
            if self.exploration_done:
                self.mode = Mode.SWEEP
            return
        if self.mode == Mode.SWEEP:
            return self.step_sweep()
        if self.mode == Mode.DRIVE:
            return self.step_drive()
        if self.mode == Mode.WAIT and self.now_s() >= self.wait_until:
            self.after_wait()

    # ================================================================== visualization
    def publish_markers(self):
        if self.grid is None:
            return
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        def points(mid, mask, color):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.ns, m.id, m.type = 'coverage', mid, Marker.POINTS
            m.scale.x = m.scale.y = self.map_info.resolution
            m.color.r, m.color.g, m.color.b, m.color.a = color
            m.pose.orientation.w = 1.0
            rr, cc = np.nonzero(mask)
            xs, ys = self.cell_xy(rr, cc)
            m.points = [Point(x=float(a), y=float(b), z=0.02) for a, b in zip(xs, ys)]
            if not m.points:
                m.action = Marker.DELETE
            return m

        arr.markers.append(points(0, self.face & self.covered, (0.1, 0.8, 0.1, 0.9)))
        todo = self.face & ~self.covered
        if self.narrow_only and self.narrow is not None:
            arr.markers.append(points(2, todo & ~self.narrow, (0.6, 0.6, 0.6, 0.6)))  # not swept
            todo &= self.narrow
        arr.markers.append(points(1, todo, (1.0, 0.45, 0.0, 0.9)))
        vp = Marker()
        vp.header.frame_id, vp.header.stamp = self.map_frame, stamp
        vp.ns, vp.id, vp.type = 'viewpoint', 0, Marker.ARROW
        if self.target and self.mode in (Mode.DRIVE, Mode.LOOK):
            t = self.target
            vp.pose.position.x, vp.pose.position.y = t['x'], t['y']
            vp.pose.orientation.z = math.sin(t['theta'] / 2)
            vp.pose.orientation.w = math.cos(t['theta'] / 2)
            vp.scale.x, vp.scale.y, vp.scale.z = 0.25, 0.05, 0.05
            vp.color.r, vp.color.g, vp.color.b, vp.color.a = 0.2, 0.4, 1.0, 1.0
        else:
            vp.action = Marker.DELETE
        arr.markers.append(vp)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = TagSweep()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:     # a second Ctrl-C / SIGINT while shutting down
            pass


if __name__ == '__main__':
    main()
