#!/usr/bin/env python3
"""Event 3 warehouse mission: pick up each green crate and stack it on its red pair.

Inputs: the map and crate file from the mapping run (crate_recorder), localization on
that map (the robot starts at START = home, the map origin by default).

For each pair, until none is left (or none can be reached):
  1. Choose: every green crate with a red pair, both forkable faces, a few standoff
     distances. A standoff is usable if it is free in the planning map and connected to
     the robot. Nearest first. A crate blocked by another one (its only open face looks at
     it) becomes reachable once that one is gone.
  2. Drive to the standoff (navigation_node on /map_nav = map + crates as obstacles,
     walls grown by extra_inflation for the fork), face the crate.
  3. Align (controller off, /cmd_vel direct): average the tag pose while stopped
     (big tag far, small nested tag close), then turn-drive-turn onto the tag's normal
     line until the tines are within align_fork_error of it. The tines have
     ~8 mm of side clearance in the slots, so this is the critical step.
  4. Insert: fork at entry height, drive straight in, holding the heading (odometry,
     plus small corrections while the tag is still visible), until the crate face is at
     the uprights. Lift to carry height. Back out.
  5. Drive to a standoff on a free side of the red crate (a side with approach_clearance
     of room first, nearest first; otherwise the side with the most room). Raise to stack height: the
     green crate is now above the camera, which sees the red crate's tags. Align, drive
     in until the red crate is under the green one, lower to the release height (the green
     crate rests on the red one, tines free in its slots), back out, lower the fork.

Outputs: /goal_pose, /waypoints (via navigation_node / controller_node), /cmd_vel and
/controller/enable during align / insert, /fork/target_height, /initialpose,
/map_nav, /warehouse/status, /warehouse/markers.

Parameters (main ones):
  crates_file       crate_recorder output (required)
  home_x/y/theta    start pose = initial pose (default 0, 0, 0 = map origin)
  set_initial_pose  true
  extra_inflation   0.01 m   walls / crates grown in /map_nav (fork + crate stick out front)
  standoff_gaps     [0.10, 0.06, 0.14, 0.04]  m, fork tips -> crate face at the standoff
  align_fork_error  0.015 m (worst tine offset from the line), align_heading_deg 12.0
                    (pick_test.launch.py overrides these with 0.0035 m / 2.0 deg)
  max_fork_error    0.012 m  abort the insert (back out, re-align) above this tine error
  deliver_fork_error 0.035 m, deliver_heading_deg 15.0, deliver_along_tol 0.08 m,
                    deliver_max_fork_error 0.040 m: the same, for the drop-off (stacking)
  approach_clearance 0.20 m  faces whose approach line (axle path, standoff -> end of the
                    insert) stays this far from walls / other crates are preferred; tighter
                    faces are used only when a crate has nothing better (most room first)
  tight_face_penalty 1.0 m   added to choose()'s cost for a pick face below approach_clearance
  time_limit        600 s

Pick test (test_pick:=p, hardware or sim): no map, localization or navigation. Place the
robot 20-35 cm in front of a forkable face of pair p's crate (the face with tag 2p-1),
roughly facing it, fork down. The node aligns, inserts, lifts to carry height, backs out
15 cm, waits test_hold s, then puts the crate down and backs away (test_put_down).
test_insert:=false stops after the align (line-up only). Uses only odometry, the tag
detections and the fork; no crates_file needed.

Pick-and-place test (test_pick:=p test_place:=q, q != p): as above, but the robot must
also see a face of crate q (either of its tags) at the start. It records that face in
the odometry frame, picks up crate p, drives (odometry only) to a spot in front of the
face, raises the fork to stack height, aligns on q's tag, inserts, lowers to release
height and backs out: crate p ends up stacked on crate q.
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt, label

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Point, Pose2D, PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from mbot_interfaces.msg import Pose2DArray
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from mbot_warehouse.common import (BODY_FRONT, CAMERA_X, CRATE_HEIGHT, CRATE_SIZE, FORK_CARRY, FORK_DOWN,
                                   FORK_ENTRY, FORK_RELEASE, FORK_STACK, TAG_OFFSET, TINE_TIP,
                                   load_crates, nav_grid, tag_info, wrap)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tag_facing_yaw(q):
    """Yaw of a tag's z axis (out of its face) from its orientation quaternion."""
    zx = 2.0 * (q.x * q.z + q.w * q.y)
    zy = 2.0 * (q.y * q.z - q.w * q.x)
    return math.atan2(zy, zx)


class Warehouse(Node):
    def __init__(self):
        super().__init__('warehouse')
        p = self.declare_parameter
        self.crates_file = p('crates_file', '').value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.family = p('family', 'tagCustom48h12').value
        self.home = (p('home_x', 0.0).value, p('home_y', 0.0).value, p('home_theta', 0.0).value)
        if not all(math.isfinite(v) for v in self.home):
            self.get_logger().warn(f'home {self.home} is not finite; using (0, 0, 0)')
            self.home = (0.0, 0.0, 0.0)
        self.set_initial_pose = p('set_initial_pose', True).value
        # 0.03 closed the gap between the red crates in arena3 (bag warehouse_hardware)
        self.extra_inflation = p('extra_inflation', 0.01).value
        self.planner_inflation = p('planner_inflation', 0.13).value     # navigation_node's A*
        # Body x -125..68 mm, |y| <= 97 mm: turning in place sweeps 0.158 m (rear corner),
        # 0.175 m with a crate on the fork. Prefer faces with this much room on the approach.
        self.approach_clearance = p('approach_clearance', 0.20).value
        self.tight_face_penalty = p('tight_face_penalty', 1.0).value   # m, choose() cost
        self.standoff_gaps = list(p('standoff_gaps', [0.10, 0.06, 0.14, 0.04]).value)
        self.deliver_gaps = list(p('deliver_gaps', [0.10, 0.06, 0.14]).value)
        self.goal_timeout = p('goal_timeout', 60.0).value
        self.time_limit = p('time_limit', 600.0).value
        # Aligned when the tines are within align_fork_error of the tag's normal line
        # (the slots leave ~8 mm each side) and the heading within align_heading.
        # Loosened from 0.010 m / 10 deg: the insert steers onto the line and corrected a
        # 9.9 mm / -4.4 deg line-up to 0.6 mm at the slots (hardware, 2026-12-16).
        # max_fork_error (the insert's abort) still guards the slots.
        self.align_fork_error = p('align_fork_error', 0.015).value
        self.align_heading = math.radians(p('align_heading_deg', 12.0).value)
        self.align_along_tol = p('align_along_tol', 0.05).value     # m, distance to the tag vs target
        self.align_tries = p('align_tries', 6).value
        # A look at the tag lasts at least measure_time, then goes on until it has
        # measure_min_detections or measure_max_time has passed. Detections can be slow
        # (event3p1: ~1.7 Hz, the detector got 1 image in 5): a fixed 1 s look then often
        # had none, and a good side was given up after one look ("tag not visible").
        self.measure_time = p('measure_time', 1.0).value
        self.measure_min_dets = p('measure_min_detections', 3).value
        self.measure_max_time = p('measure_max_time', 4.0).value
        self.insert_speed = p('insert_speed', 0.04).value
        self.stop_x = p('stop_x', BODY_FRONT + TAG_OFFSET + 0.008).value   # tag x (base) at the end
        self.max_fork_error = p('max_fork_error', 0.012).value   # m at the tines, abort insert
        # Drop-off (stacking on a crate): no slots to hit, the carried crate only has to
        # land on the one below (10 cm crates), so the line-up is looser than the pick's.
        # (was 0.025 m / 12 deg / 0.06 m / 0.035 m; 40 mm still keeps the carried crate's
        # centre well inside the 100 mm crate below)
        self.deliver_fork_error = p('deliver_fork_error', 0.035).value
        self.deliver_heading = math.radians(p('deliver_heading_deg', 15.0).value)
        self.deliver_along_tol = p('deliver_along_tol', 0.08).value
        self.deliver_max_fork_error = p('deliver_max_fork_error', 0.040).value
        self.occ_thresh = p('occupied_thresh', 65).value
        # Pick test (see docstring)
        self.test_pick = p('test_pick', 0).value            # pair 1-4; 0 = normal mission
        self.test_insert = p('test_insert', True).value
        self.test_hold = p('test_hold', 3.0).value
        self.test_put_down = p('test_put_down', True).value
        self.test_place = p('test_place', 0).value          # pair 1-4 to stack on; 0 = put down
        if self.test_pick and not 1 <= self.test_pick <= 4:
            raise RuntimeError('test_pick must be a pair number 1-4 (0 = normal mission)')
        if self.test_place and (not 1 <= self.test_place <= 4 or self.test_place == self.test_pick
                                or not self.test_pick):
            raise RuntimeError('test_place must be a pair 1-4 other than test_pick (and needs test_pick)')
        if not self.crates_file and not self.test_pick:
            raise RuntimeError("Parameter 'crates_file' is required (crate_recorder output)")

        _, crates = load_crates(self.crates_file) if self.crates_file else (None, [])
        self.crates = crates
        for c in self.crates:
            c['state'] = 'ground'      # ground | carried | stacked | lost
            c['bad_faces'] = set()
            c['fails'] = 0
        self.get_logger().info('Crates: ' + ', '.join(
            f"{c['name']} pair {c['pair']} {c['color']} ({c['x']:.2f}, {c['y']:.2f})" for c in self.crates))

        self.grid = self.map_msg = None
        self.nav_clear = self.reach = self.wall_clear = None
        self.v = self.w = 0.0
        self.fork_h = None
        self.fork_target = None
        self.localized = False
        self.path_failed = False
        self.det_queue = deque()
        self.meas = deque(maxlen=200)     # (time, tag id, x, y, facing) tag in the CURRENT base frame
        self.status = 'starting'
        self.target = None                # (x, y, th) current goal, for markers
        self.done_pairs = []
        self.t_start = None

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Odometry, '/gyrodom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/localized', self.on_localized, latched)
        self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections, 10)
        self.create_subscription(Path, '/planned_path', self.on_planned_path, 10)
        self.create_subscription(Float32, '/fork/height', self.on_fork, 10)
        self.nav_map_pub = self.create_publisher(OccupancyGrid, '/map_nav', latched)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.waypoints_pub = self.create_publisher(Pose2DArray, '/waypoints', latched)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.enable_pub = self.create_publisher(Bool, '/controller/enable', latched)
        self.fork_pub = self.create_publisher(Float32, '/fork/target_height', 10)
        self.status_pub = self.create_publisher(String, '/warehouse/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/warehouse/markers', 10)

        self.enable_pub.publish(Bool(data=True))
        self.mission_gen = self.mission()
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.publish_status)

    # ================================================================== inputs
    def on_odom(self, msg):
        self.v, self.w = msg.twist.twist.linear.x, msg.twist.twist.angular.z

    def on_localized(self, msg):
        self.localized = msg.data

    def on_fork(self, msg):
        self.fork_h = float(msg.data)

    def on_planned_path(self, msg):
        if not msg.poses:
            self.path_failed = True

    def on_map(self, msg):
        info = msg.info
        self.grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.map_msg = msg
        self.update_nav_map()

    def on_detections(self, msg):
        ids = [d.id for d in msg.detections]
        frames = [(d.id, f'{d.family or self.family}:{d.id}') for d in msg.detections
                  if ids.count(d.id) == 1 and tag_info(d.id) is not None]
        if frames:
            self.det_queue.append((msg.header.stamp, self.now_s(), frames))

    def process_detections(self):
        """Tag poses in the base frame at processing time (odometry carries the
        detection-time pose forward), stored with the odometry pose of that moment so
        they can be re-expressed in the base frame of any later time (tag_lines)."""
        keep = deque()
        op = self.odom_pose()
        while self.det_queue:
            stamp_msg, received, frames = self.det_queue.popleft()
            stamp = Time.from_msg(stamp_msg)
            pending = []
            for tid, frame in frames:
                try:
                    t = self.tf_buffer.lookup_transform_full(
                        self.base_frame, Time(), frame, stamp, self.odom_frame).transform
                except TransformException:
                    pending.append((tid, frame))
                    continue
                if op is None:
                    pending.append((tid, frame))
                    continue
                self.meas.append((received, tid, t.translation.x, t.translation.y,
                                  tag_facing_yaw(t.rotation), op))
            if pending and self.now_s() - received < 1.0:
                keep.append((stamp_msg, received, pending))
        self.det_queue = keep

    # ================================================================== helpers
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self, frame=None):
        try:
            t = self.tf_buffer.lookup_transform(frame or self.map_frame, self.base_frame,
                                                Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw_from_quat(t.rotation)

    def odom_pose(self):
        return self.pose(self.odom_frame)

    def stopped(self):
        return abs(self.v) < 0.02 and abs(self.w) < 0.05

    def set_status(self, s):
        self.status = s
        elapsed = '' if self.t_start is None else f'[{self.now_s() - self.t_start:5.1f} s] '
        self.get_logger().info(elapsed + s)

    def cmd(self, v=0.0, w=0.0):
        self.cmd_pub.publish(Twist(linear=Vector3(x=float(v)), angular=Vector3(z=float(w))))

    def controller(self, on):
        self.enable_pub.publish(Bool(data=on))

    # ------------------------------------------------------------------ planning map
    def update_nav_map(self):
        """/map_nav = map + crates (not the carried one), every obstacle grown by
        extra_inflation. Also the clearance / reachability grids used to pick standoffs."""
        if self.map_msg is None:
            return
        info = self.map_msg.info
        res = info.resolution
        nav = nav_grid(self.grid, info, [c for c in self.crates if c['state'] != 'carried'],
                       self.extra_inflation, self.occ_thresh)
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_msg.header.frame_id or self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = info
        msg.data = nav.astype(np.int8).ravel().tolist()
        self.nav_map_pub.publish(msg)
        blocked = (nav >= self.occ_thresh) | (nav < 0)
        self.nav_clear = distance_transform_edt(~blocked) * res
        self.wall_clear = distance_transform_edt(self.grid < self.occ_thresh) * res   # map walls only
        self.reach = None      # recomputed from the robot's position on demand

    def cell(self, x, y):
        info = self.map_msg.info
        return (int(math.floor((y - info.origin.position.y) / info.resolution)),
                int(math.floor((x - info.origin.position.x) / info.resolution)))

    def clear_at(self, x, y):
        r, c = self.cell(x, y)
        H, W = self.nav_clear.shape
        return float(self.nav_clear[r, c]) if 0 <= r < H and 0 <= c < W else 0.0

    def wall_clear_at(self, x, y):
        r, c = self.cell(x, y)
        H, W = self.wall_clear.shape
        return float(self.wall_clear[r, c]) if 0 <= r < H and 0 <= c < W else 0.0

    @staticmethod
    def crate_dist(c, x, y):
        """Distance from (x, y) to crate c's square footprint (0 inside)."""
        dx, dy = x - c['x'], y - c['y']
        cs, sn = math.cos(c['yaw']), math.sin(c['yaw'])
        h = c['size'] / 2
        u, v = abs(cs * dx + sn * dy) - h, abs(-sn * dx + cs * dy) - h
        return math.hypot(max(u, 0.0), max(v, 0.0))

    def approach_clear(self, c, phi, d_out):
        """Closest wall / other crate (not c, not the carried one) to the axle's path
        straight in to face phi of crate c: from d_out (the standoff) to the end of the
        insert (tag stop_x ahead of the axle). Distances from c's centre."""
        d_in = c['size'] / 2 + TAG_OFFSET + self.stop_x
        others = [o for o in self.crates if o is not c and o['state'] != 'carried']
        ux, uy = math.cos(phi), math.sin(phi)
        best = float('inf')
        for s in np.linspace(d_in, d_out, 15):
            px, py = c['x'] + s * ux, c['y'] + s * uy
            best = min(best, self.wall_clear_at(px, py),
                       min((self.crate_dist(o, px, py) for o in others), default=float('inf')))
        return best

    def reachable(self, x, y):
        """Is (x, y) in the same free region (for the planner) as the robot?"""
        p = self.pose()
        if p is None or self.nav_clear is None:
            return False
        free = self.nav_clear >= self.planner_inflation + 0.01
        if self.reach is None or self.reach[0] != self.cell(p[0], p[1]):
            labels, _ = label(free)
            r, c = self.cell(p[0], p[1])
            lab = 0
            # the robot itself may sit inside the inflation (next to a crate): nearest free cell
            for rad in range(0, 25):
                win = labels[max(0, r - rad):r + rad + 1, max(0, c - rad):c + rad + 1]
                vals = win[win > 0]
                if vals.size:
                    lab = int(np.bincount(vals).argmax())
                    break
            self.reach = ((r, c), labels, lab)
        _, labels, lab = self.reach
        r, c = self.cell(x, y)
        H, W = labels.shape
        return lab > 0 and 0 <= r < H and 0 <= c < W and labels[r, c] == lab

    # ------------------------------------------------------------------ crate geometry
    def pair_of(self, c, color):
        for d in self.crates:
            if d['pair'] == c['pair'] and d['color'] == color and d['state'] != 'lost':
                return d
        return None

    @staticmethod
    def face_point(c, phi):
        d = c['size'] / 2 + TAG_OFFSET
        return c['x'] + d * math.cos(phi), c['y'] + d * math.sin(phi)

    def standoffs(self, c, faces, front, gaps):
        """Usable (x, y, heading, face, gap, approach clearance) spots `front` + gap out
        from each face (the first gap that passes, per face)."""
        out = []
        for phi in faces:
            for gap in gaps:
                d = c['size'] / 2 + front + gap
                x, y = c['x'] + d * math.cos(phi), c['y'] + d * math.sin(phi)
                fx, fy = self.face_point(c, phi)
                if (self.clear_at(x, y) >= self.planner_inflation + 0.015 and self.reachable(x, y)
                        and self.line_of_sight(x, y, fx, fy)):
                    out.append((x, y, wrap(phi + math.pi), phi, gap, self.approach_clear(c, phi, d)))
                    break
        return out

    def line_of_sight(self, ox, oy, tx, ty):
        """No wall (map, not crates) between (ox, oy) and the crate face (tx, ty)."""
        res = self.map_msg.info.resolution
        d = math.hypot(tx - ox, ty - oy)
        n = max(2, int(d / (0.5 * res)))
        H, W = self.grid.shape
        for k in range(n):
            s = k / (n - 1)
            r, c = self.cell(ox + (tx - ox) * s, oy + (ty - oy) * s)
            if not (0 <= r < H and 0 <= c < W) or self.grid[r, c] >= self.occ_thresh:
                return False
        return True

    # ================================================================== motion primitives (generators)
    def wait(self, seconds):
        end = self.now_s() + seconds
        while self.now_s() < end:
            yield

    def send_goal(self, x, y, th):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        self.path_failed = False
        self.goal_pub.publish(msg)

    def drive_to(self, x, y, th):
        self.target = (x, y, th)
        self.controller(True)
        yield from self.wait(0.2)
        self.send_goal(x, y, th)
        start, arrived = self.now_s(), None
        while True:
            yield
            if self.path_failed or self.now_s() - start > self.goal_timeout:
                return False
            p = self.pose()
            if p and math.hypot(p[0] - x, p[1] - y) < 0.06 and self.stopped():
                arrived = arrived or self.now_s()
                if self.now_s() - arrived > 0.4:
                    break
            else:
                arrived = None
        yield from self.turn_to(th)
        return True

    def turn_to(self, heading, tol=math.radians(3), timeout=10.0):
        p = self.pose()
        if p is None:
            return False
        msg = Pose2DArray()
        msg.poses = [Pose2D(x=p[0], y=p[1], theta=heading)]
        self.waypoints_pub.publish(msg)
        start = self.now_s()
        while self.now_s() - start < timeout:
            yield
            p = self.pose()
            if p and abs(wrap(p[2] - heading)) < tol and self.stopped():
                return True
        return False

    def fork_to(self, h, timeout=8.0):
        self.fork_target = h
        start = self.now_s()
        while self.now_s() - start < timeout:
            self.fork_pub.publish(Float32(data=float(h)))
            yield
            if self.fork_h is not None and abs(self.fork_h - h) < 0.0015:
                yield from self.wait(0.2)
                return True
        self.get_logger().warn(f'Fork did not reach {h * 1000:.0f} mm '
                               f'(at {(self.fork_h or 0) * 1000:.0f} mm)')
        return False

    def odom_turn_to(self, yaw, tol=math.radians(0.7), timeout=8.0):
        start = self.now_s()
        while self.now_s() - start < timeout:
            p = self.odom_pose()
            if p is None:
                yield
                continue
            err = wrap(yaw - p[2])
            if abs(err) < tol:
                break
            w = max(0.12, min(0.6, 2.0 * abs(err)))
            self.cmd(0.0, math.copysign(w, err))
            yield
        self.cmd()
        yield from self.wait(0.25)

    def odom_drive(self, dist, yaw=None, speed=0.06, stop_fn=None, timeout=15.0):
        """Drive `dist` m (signed) straight, holding odometry heading `yaw`."""
        p0 = self.odom_pose()
        while p0 is None:
            yield
            p0 = self.odom_pose()
        yaw = p0[2] if yaw is None else yaw
        start = self.now_s()
        while self.now_s() - start < timeout:
            p = self.odom_pose()
            if p is None:
                yield
                continue
            done = math.hypot(p[0] - p0[0], p[1] - p0[1])
            if done >= abs(dist) - 0.002 or (stop_fn and stop_fn()):
                break
            left = abs(dist) - done
            v = math.copysign(max(0.02, min(speed, 1.5 * left)), dist)
            self.cmd(v, max(-0.3, min(0.3, 2.5 * wrap(yaw - p[2]))))
            yield
        self.cmd()
        yield from self.wait(0.25)

    # ------------------------------------------------------------------ tag measurements
    def tag_lines(self, ids, expect, since):
        """Measurements of `ids` near `expect` (map x, y of the face) since time `since`,
        as (x_tag, lateral, heading_err, along, id, tag x / y in odom) in the current base frame:
          lateral   = robot's offset from the tag's normal line (+ = robot left of it)
          heading   = heading error (turn by this to face along the line)
          along     = distance from the robot to the tag along the line"""
        p = self.pose()
        on = self.odom_pose()
        out = []
        for t, tid, tx, ty, facing, op in self.meas:
            if t < since or tid not in ids or on is None:
                continue
            # tag in the odom frame, then in the current base frame
            ox = op[0] + math.cos(op[2]) * tx - math.sin(op[2]) * ty
            oy = op[1] + math.sin(op[2]) * tx + math.cos(op[2]) * ty
            dx, dy = ox - on[0], oy - on[1]
            tx = math.cos(on[2]) * dx + math.sin(on[2]) * dy
            ty = -math.sin(on[2]) * dx + math.cos(on[2]) * dy
            facing = wrap(facing + op[2] - on[2])
            if p is not None and expect is not None:
                mx = p[0] + math.cos(p[2]) * tx - math.sin(p[2]) * ty
                my = p[1] + math.sin(p[2]) * tx + math.cos(p[2]) * ty
                if math.hypot(mx - expect[0], my - expect[1]) > 0.18:
                    continue          # the other crate with these ids
            d = facing + math.pi                      # line direction, into the tag
            ux, uy = math.cos(d), math.sin(d)
            lateral = ux * (-ty) - uy * (-tx)
            along = tx * ux + ty * uy
            out.append((tx, lateral, wrap(d), along, tid, ox, oy))
        return out

    def measure(self, ids, expect, duration=None):
        """Stand still and average the tag line. Returns (lateral, heading, along, n) or None.
        Looks for at least `duration` (measure_time), then until measure_min_detections
        are in or measure_max_time has passed."""
        self.cmd()
        yield from self.wait(0.3)
        t0 = self.now_s()
        yield from self.wait(duration or self.measure_time)
        m = self.tag_lines(ids, expect, t0)
        while len(m) < self.measure_min_dets and self.now_s() - t0 < self.measure_max_time:
            self.cmd()
            yield
            m = self.tag_lines(ids, expect, t0)
        if not m:
            return None
        # prefer the small nested tag when it is seen (closer = more precise per pixel)
        small = [x for x in m if x[4] >= 10]
        use = small if len(small) >= 3 else m
        a = np.array([x[:4] for x in use])
        return (float(np.median(a[:, 1])), float(np.median(a[:, 2])), float(np.median(a[:, 3])),
                len(use))

    @staticmethod
    def fork_error(lateral, heading):
        """Worst lateral offset of the tines from the line (m): the tines run from
        x = 0.065 to TINE_TIP; the robot's heading off the line is -heading."""
        return max(abs(lateral + x * math.sin(-heading)) for x in (0.065, TINE_TIP))

    def align(self, ids, expect, stand_along, deliver=False):
        """Turn-drive-turn onto the tag's normal line, ending `stand_along` m from the tag.
        deliver: use the looser drop-off tolerances. Returns (lateral, heading, along) of
        the last measurement, or None."""
        if deliver:
            tol_err, tol_head, tol_along = self.deliver_fork_error, self.deliver_heading, self.deliver_along_tol
        else:
            tol_err, tol_head, tol_along = self.align_fork_error, self.align_heading, self.align_along_tol
        last = None
        for k in range(self.align_tries):
            m = yield from self.measure(ids, expect)
            if m is None:
                self.get_logger().warn('Align: tag not visible')
                return None
            lat, head, along, n = m
            last = (lat, head, along)
            err = self.fork_error(lat, head)
            self.get_logger().info(
                f'Align {k + 1}: lateral {lat * 1000:+.1f} mm, heading {math.degrees(head):+.2f} deg, '
                f'{along:.3f} m from the tag, fork error {err * 1000:.1f} mm ({n} detections)')
            if err <= tol_err and abs(head) <= tol_head and abs(along - stand_along) < tol_along:
                return last
            o = self.odom_pose()
            if o is None:
                return None
            # The line in the odometry frame: through the tag, direction (line yaw)
            line_yaw = wrap(o[2] + head)
            # Target: the point on the line stand_along before the tag (base frame)
            d = head                                   # line direction in the base frame
            # robot-relative tag position from (lateral, along): robot = tag - along*u + lat*n
            ux, uy = math.cos(d), math.sin(d)
            nx, ny = -uy, ux                           # left normal of the line
            tag_x = along * ux - lat * nx
            tag_y = along * uy - lat * ny
            px, py = tag_x - stand_along * ux, tag_y - stand_along * uy
            dist = math.hypot(px, py)
            if dist > 0.004:
                beta = math.atan2(py, px)
                sign = 1.0
                if abs(beta) > math.pi / 2:            # behind: back up to it
                    beta = wrap(beta + math.pi)
                    sign = -1.0
                yield from self.odom_turn_to(wrap(o[2] + beta))
                o2 = self.odom_pose()
                yield from self.odom_drive(sign * dist, yaw=o2[2] if o2 else None, speed=0.05)
            yield from self.odom_turn_to(line_yaw)
        return last

    def insert(self, ids, expect, line_yaw, start, deliver=False):
        """Drive along the line (odometry heading line_yaw, fixed by the averaged align)
        until the tag is stop_x ahead of the axle. The tag POSITION (odometry frame) is
        tracked from the detections while it is visible; its rotation is not used here
        (one frame's rotation is too noisy at the tine tips). `start` = (lat, head, along)
        from the align."""
        lat0, head0, along0 = start
        max_err = self.deliver_max_fork_error if deliver else self.max_fork_error
        o = self.odom_pose()
        while o is None:
            yield
            o = self.odom_pose()
        ux, uy = math.cos(line_yaw), math.sin(line_yaw)
        nx, ny = -uy, ux
        # robot = tag - along*u + lat*n  ->  tag = robot + along*u - lat*n
        pts = deque(maxlen=7)
        pts.append((o[0] + along0 * ux - lat0 * nx, o[1] + along0 * uy - lat0 * ny))
        t_last = self.now_s()
        t0 = self.now_s()
        while self.now_s() - t0 < 20.0:
            o = self.odom_pose()
            if o is None:
                yield
                continue
            fresh = self.tag_lines(ids, expect, t_last)
            t_last = self.now_s()
            for m in fresh:
                pts.append((m[5], m[6]))
            a = np.array(pts)
            tag = (float(np.median(a[:, 0])), float(np.median(a[:, 1])))
            rx, ry = tag[0] - o[0], tag[1] - o[1]
            along = rx * ux + ry * uy
            lat = -(rx * nx + ry * ny)
            head = wrap(line_yaw - o[2])
            err = self.fork_error(lat, head)
            if fresh and len(pts) >= 4 and 0.10 < along < TINE_TIP + 0.05 and err > max_err:
                self.cmd()
                self.get_logger().warn(f'Insert: fork error {err * 1000:.1f} mm (lateral '
                                       f'{lat * 1000:+.1f} mm) at {along:.3f} m, backing out to re-align')
                return False
            left = along - self.stop_x
            if left <= 0.0:
                break
            target = wrap(line_yaw - math.atan2(lat, max(0.15, along)))
            v = max(0.015, min(self.insert_speed, 1.2 * left))
            self.cmd(v, max(-0.2, min(0.2, 2.0 * wrap(target - o[2]))))
            yield
        self.cmd()
        yield from self.wait(0.3)
        self.get_logger().info(f'Insert done: tag {along:.3f} m ahead, lateral {lat * 1000:+.1f} mm, '
                               f'heading {math.degrees(head):+.2f} deg (fork error {err * 1000:.1f} mm)')
        return True

    # ================================================================== mission
    def pick_test(self):
        """Align + insert + lift on the crate in front of the robot (no map; see docstring)."""
        tid = 2 * self.test_pick - 1
        ids = {tid, 10 * tid}
        while self.odom_pose() is None:
            self.status = 'pick test: waiting for odom -> base_footprint'
            yield
        self.t_start = self.now_s()
        self.set_status(f'PICK TEST pair {self.test_pick} (tags {tid} / {10 * tid}), '
                        f'insert {"on" if self.test_insert else "off"}')
        self.controller(False)
        yield from self.fork_to(FORK_DOWN)
        yield from self.fork_to(FORK_ENTRY)
        place = None
        if self.test_place:
            place = yield from self.find_face(self.test_place)
            if place is None:
                self.set_status(f'PICK TEST DONE: FAILED: crate {self.test_place} (tags '
                                f'{2 * self.test_place - 1} / {2 * self.test_place}) not visible from the start')
                yield from self.fork_to(FORK_DOWN)
                while True:
                    yield
        stand = TINE_TIP + 0.09            # same as pick(): tips ~9 cm from the face
        result = 'FAILED'
        for attempt in range(3):
            res = yield from self.align(ids, None, stand)
            if res is None:
                result = 'FAILED: tag not visible (is the robot facing tag ' + str(tid) + '?)'
                break
            if not self.test_insert:
                lat, head, along = res
                result = (f'ALIGNED: lateral {lat * 1000:+.1f} mm, heading {math.degrees(head):+.2f} deg, '
                          f'{along:.3f} m from the tag, fork error {self.fork_error(lat, head) * 1000:.1f} mm')
                break
            o = self.odom_pose()
            ok = yield from self.insert(ids, None, wrap(o[2] + res[1]), res)
            if ok:
                yield from self.fork_to(FORK_CARRY)
                yield from self.odom_drive(-0.15)
                if place is not None:
                    ok = yield from self.place_test(place)
                    result = (f'PICKED UP on attempt {attempt + 1}, '
                              + ('STACKED on crate ' if ok else 'FAILED to stack on crate ')
                              + str(self.test_place))
                    break
                self.set_status(f'  lifted; holding {self.test_hold:.0f} s')
                yield from self.wait(self.test_hold)
                if self.test_put_down:
                    yield from self.fork_to(FORK_ENTRY)
                    yield from self.odom_drive(-0.15)
                result = f'PICKED UP on attempt {attempt + 1}'
                break
            self.set_status(f'  insert attempt {attempt + 1} aborted; backing off to re-align')
            yield from self.odom_drive(-0.08)
        if not result.startswith('ALIGNED'):
            yield from self.fork_to(FORK_DOWN)
        self.set_status(f'PICK TEST DONE: {result} ({self.now_s() - self.t_start:.1f} s)')
        while True:
            yield

    def find_face(self, pair, duration=1.5):
        """Pick-and-place test: stand still and locate the most-seen face of crate `pair`.
        Returns (x, y, normal yaw, tag id) in the odometry frame, or None."""
        tags = (2 * pair - 1, 2 * pair)
        ids = {t for tag in tags for t in (tag, 10 * tag)}
        self.cmd()
        yield from self.wait(0.3)
        t0 = self.now_s()
        yield from self.wait(duration)
        m = self.tag_lines(ids, None, t0)
        on = self.odom_pose()
        if not m or on is None:
            return None
        # One face only: the tag (odd or even) seen most often
        counts = {tag: sum(1 for x in m if x[4] in (tag, 10 * tag)) for tag in tags}
        tag = max(counts, key=counts.get)
        use = [x for x in m if x[4] in (tag, 10 * tag)]
        fx = float(np.median([x[5] for x in use]))
        fy = float(np.median([x[6] for x in use]))
        d = np.array([x[2] for x in use])                       # line direction (base), into the tag
        d = math.atan2(float(np.mean(np.sin(d))), float(np.mean(np.cos(d))))
        normal = wrap(on[2] + d + math.pi)                      # face normal in odom
        self.get_logger().info(f'Place target: crate {pair}, tag {tag} face at odom ({fx:.3f}, {fy:.3f}), '
                               f'facing {math.degrees(normal):.0f} deg ({len(use)} detections)')
        return fx, fy, normal, tag

    def place_test(self, place):
        """Pick-and-place test: carry the lifted crate to the recorded face and stack it."""
        fx, fy, normal, tag = place
        ids = {tag, 10 * tag}
        stand = BODY_FRONT + CRATE_SIZE + 0.10       # same as deliver()
        nx, ny = math.cos(normal), math.sin(normal)
        sx, sy = fx + (stand + 0.05) * nx, fy + (stand + 0.05) * ny      # standoff, facing the face
        cx, cy = fx - CRATE_SIZE / 2 * nx, fy - CRATE_SIZE / 2 * ny      # target crate centre
        o = self.odom_pose()
        legs = [(sx, sy)]
        # The straight line must keep the robot (and the carried crate) clear of the target
        ax, ay = sx - o[0], sy - o[1]
        L2 = max(ax * ax + ay * ay, 1e-9)
        t = max(0.0, min(1.0, ((cx - o[0]) * ax + (cy - o[1]) * ay) / L2))
        if math.hypot(o[0] + t * ax - cx, o[1] + t * ay - cy) < 0.30:
            far = stand + 0.35
            legs.insert(0, (fx + far * nx, fy + far * ny))
        self.set_status(f'PLACE on crate {self.test_place}: driving to ({sx:.2f}, {sy:.2f}) in odom'
                        + (' via a point farther out' if len(legs) > 1 else ''))
        for x, y in legs:
            o = self.odom_pose()
            dist = math.hypot(x - o[0], y - o[1])
            if dist > 0.01:
                yield from self.odom_turn_to(math.atan2(y - o[1], x - o[0]), tol=math.radians(1.5))
                o2 = self.odom_pose()
                yield from self.odom_drive(dist, yaw=o2[2], speed=0.08, timeout=30.0)
        yield from self.odom_turn_to(wrap(normal + math.pi))
        yield from self.fork_to(FORK_STACK)
        for attempt in range(3):
            res = yield from self.align(ids, None, stand, deliver=True)
            if res is None:
                self.set_status(f'  tag {tag} not visible at the standoff')
                break
            o = self.odom_pose()
            ok = yield from self.insert(ids, None, wrap(o[2] + res[1]), res, deliver=True)
            if ok:
                yield from self.fork_to(FORK_RELEASE)
                yield from self.odom_drive(-0.20)
                yield from self.fork_to(FORK_DOWN)
                self.set_status(f'  STACKED on crate {self.test_place} (attempt {attempt + 1})')
                return True
            yield from self.odom_drive(-0.08)
        # Could not stack: put the crate down here
        yield from self.fork_to(FORK_CARRY)
        yield from self.odom_drive(-0.10)
        yield from self.fork_to(FORK_ENTRY)
        yield from self.odom_drive(-0.15)
        return False

    def mission(self):
        if self.test_pick:
            yield from self.pick_test()
        while self.grid is None:
            self.status = 'waiting for /map'
            yield
        if self.set_initial_pose:
            self.set_status('Setting the initial pose at home')
            while not self.localized:
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = self.map_frame
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.pose.pose.position.x, msg.pose.pose.position.y = self.home[0], self.home[1]
                msg.pose.pose.orientation.z = math.sin(self.home[2] / 2)
                msg.pose.pose.orientation.w = math.cos(self.home[2] / 2)
                msg.pose.covariance[0] = msg.pose.covariance[7] = 0.0025
                msg.pose.covariance[35] = 0.003
                self.init_pub.publish(msg)
                yield from self.wait(2.0)
            yield from self.wait(1.0)
        while self.pose() is None:
            self.status = 'waiting for map -> base_footprint'
            yield
        self.t_start = self.now_s()
        self.set_status('START')
        yield from self.fork_to(FORK_DOWN)
        while self.now_s() - self.t_start < self.time_limit:
            job = self.choose()
            if job is None:
                self.explain_no_job()
                break
            green, spot = job
            ok = yield from self.pick(green, spot)
            if not ok:
                continue
            ok = yield from self.deliver(green)
            if not ok:
                self.set_status(f"Could not deliver {green['name']}: putting it down here")
                self.controller(False)
                yield from self.fork_to(FORK_ENTRY)
                p = self.pose()
                if p is not None:     # crate centre ~12 cm ahead of the axle: keep it as an obstacle
                    green['x'] = p[0] + (BODY_FRONT + 0.055) * math.cos(p[2])
                    green['y'] = p[1] + (BODY_FRONT + 0.055) * math.sin(p[2])
                yield from self.odom_drive(-0.15)
                yield from self.fork_to(FORK_DOWN)
                green['state'] = 'lost'
                self.update_nav_map()
                self.controller(True)
        left = [c['name'] for c in self.crates if c['color'] == 'green' and c['state'] == 'ground']
        self.set_status(f'WAREHOUSE DONE: stacked pairs {self.done_pairs}'
                        + (f', not done: {left}' if left else ''))
        self.controller(True)
        while True:
            yield

    def choose(self):
        p = self.pose()
        best = None
        for g in self.crates:
            if g['color'] != 'green' or g['state'] != 'ground' or g['fails'] >= 3:
                continue
            r = self.pair_of(g, 'red')
            if r is None or r['state'] != 'ground':
                continue
            faces = [f for f in (g['yaw'], wrap(g['yaw'] + math.pi))
                     if round(math.degrees(f)) not in g['bad_faces']]
            for spot in self.standoffs(g, faces, TINE_TIP, self.standoff_gaps):
                cost = math.hypot(spot[0] - p[0], spot[1] - p[1]) + 0.5 * math.hypot(g['x'] - r['x'], g['y'] - r['y'])
                if spot[5] < self.approach_clearance:
                    cost += self.tight_face_penalty
                if best is None or cost < best[0]:
                    best = (cost, g, spot)
        if best is None:
            return None
        return best[1], best[2]

    def explain_no_job(self):
        """Log why choose() found nothing for each green still on the ground
        (same checks, in the same order, as choose() and standoffs())."""
        need = self.planner_inflation + 0.015
        for g in self.crates:
            if g['color'] != 'green' or g['state'] != 'ground':
                continue
            r = self.pair_of(g, 'red')
            if g['fails'] >= 3:
                why = f"gave up after {g['fails']} failed picks"
            elif r is None:
                why = 'its red crate is lost'
            elif r['state'] != 'ground':
                why = f"its red crate {r['name']} is {r['state']}"
            else:
                parts = []
                for phi in (g['yaw'], wrap(g['yaw'] + math.pi)):
                    deg = round(math.degrees(phi))
                    if deg in g['bad_faces']:
                        parts.append(f'face {deg} deg: marked bad (no path earlier)')
                        continue
                    gaps = []
                    for gap in self.standoff_gaps:
                        d = g['size'] / 2 + TINE_TIP + gap
                        x, y = g['x'] + d * math.cos(phi), g['y'] + d * math.sin(phi)
                        fx, fy = self.face_point(g, phi)
                        clr = self.clear_at(x, y)
                        if clr < need:
                            gaps.append(f'{gap:.2f} clearance {clr:.3f}<{need:.3f}')
                        elif not self.reachable(x, y):
                            gaps.append(f'{gap:.2f} not connected to the robot')
                        elif not self.line_of_sight(x, y, fx, fy):
                            gaps.append(f'{gap:.2f} wall between standoff and face')
                        else:
                            gaps.append(f'{gap:.2f} ok?')
                    parts.append(f'face {deg} deg: ' + ', '.join(gaps))
                why = '; '.join(parts)
            self.get_logger().warn(f"No job for {g['name']}: {why}")

    def pick(self, g, spot):
        x, y, th, phi, gap, room = spot
        ids = {g['pair'] * 2 - 1, 10 * (g['pair'] * 2 - 1)}
        expect = self.face_point(g, phi)
        self.set_status(f"PICK {g['name']} (pair {g['pair']}): standoff ({x:.2f}, {y:.2f}), "
                        f"face {math.degrees(phi):.0f} deg, gap {gap:.2f} m, approach room {room:.3f} m")
        ok = yield from self.drive_to(x, y, th)
        if not ok:
            self.set_status(f"  no path to the standoff of {g['name']}")
            g['bad_faces'].add(round(math.degrees(phi)))
            return False
        self.controller(False)
        yield from self.fork_to(FORK_ENTRY)
        stand = TINE_TIP + 0.09            # tips ~9 cm from the face, then insert
        for attempt in range(3):
            res = yield from self.align(ids, expect, stand)
            if res is None:
                break
            lat, head, along = res
            o = self.odom_pose()
            ok = yield from self.insert(ids, expect, wrap(o[2] + head), res)
            if ok:
                yield from self.fork_to(FORK_CARRY)
                g['state'] = 'carried'
                self.update_nav_map()
                yield from self.odom_drive(-0.15)
                self.set_status(f"  lifted {g['name']}")
                return True
            yield from self.odom_drive(-0.08)
        self.set_status(f"  pickup of {g['name']} failed")
        g['fails'] += 1
        yield from self.fork_to(FORK_DOWN)
        yield from self.odom_drive(-0.10)
        self.controller(True)
        return False

    def deliver(self, g):
        r = self.pair_of(g, 'red')
        faces = [wrap(r['yaw'] + k * math.pi / 2) for k in range(4)]
        # carried crate: its front face is ~BODY_FRONT + crate size ahead of the axle
        spots = self.standoffs(r, faces, BODY_FRONT + g['size'] + 0.005, self.deliver_gaps)
        p = self.pose()
        # Sides with approach_clearance of room first, nearest first; then the rest, most room first
        roomy = lambda s: s[5] >= self.approach_clearance
        spots.sort(key=lambda s: (not roomy(s), math.hypot(s[0] - p[0], s[1] - p[1]) if roomy(s) else -s[5]))
        for x, y, th, phi, gap, room in spots:
            self.set_status(f"DELIVER {g['name']} -> {r['name']}: standoff ({x:.2f}, {y:.2f}), "
                            f"side {math.degrees(phi):.0f} deg, approach room {room:.3f} m")
            ok = yield from self.drive_to(x, y, th)
            if not ok:
                continue
            self.controller(False)
            yield from self.fork_to(FORK_STACK)
            odd_face = abs(wrap(phi - r['yaw'])) < 0.3 or abs(wrap(phi - r['yaw'] - math.pi)) < 0.3
            tid = 2 * r['pair'] - (1 if odd_face else 0)
            ids = {tid, 10 * tid}
            expect = self.face_point(r, phi)
            stand = BODY_FRONT + g['size'] + 0.10
            for attempt in range(3):
                res = yield from self.align(ids, expect, stand, deliver=True)
                if res is None:
                    break
                lat, head, along = res
                o = self.odom_pose()
                ok = yield from self.insert(ids, expect, wrap(o[2] + head), res, deliver=True)
                if ok:
                    yield from self.fork_to(FORK_RELEASE)
                    yield from self.odom_drive(-0.20)
                    yield from self.fork_to(FORK_DOWN)
                    g['state'] = 'stacked'
                    g['x'], g['y'] = r['x'], r['y']
                    r['state'] = 'stacked'
                    self.done_pairs.append(g['pair'])
                    self.update_nav_map()
                    self.set_status(f"  STACKED pair {g['pair']} ({g['name']} on {r['name']})")
                    self.controller(True)
                    return True
                yield from self.odom_drive(-0.08)
            yield from self.fork_to(FORK_CARRY)
            yield from self.odom_drive(-0.10)
            self.controller(True)
        return False

    # ================================================================== loop / output
    def tick(self):
        self.process_detections()
        try:
            next(self.mission_gen)
        except StopIteration:
            pass

    def publish_status(self):
        el = '' if self.t_start is None else f' | {self.now_s() - self.t_start:.0f} s'
        self.status_pub.publish(String(data=f'{self.status} | stacked {self.done_pairs}{el}'))
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for k, c in enumerate(self.crates):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.ns, m.id, m.type = 'warehouse_crates', k, Marker.TEXT_VIEW_FACING
            m.pose.position.x, m.pose.position.y, m.pose.position.z = c['x'], c['y'], 0.42
            m.pose.orientation.w = 1.0
            m.scale.z = 0.07
            m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 1.0, 0.3, 1.0)
            m.text = f"{c['name']} {c['state']}"
            arr.markers.append(m)
        g = Marker()
        g.header.frame_id, g.header.stamp = self.map_frame, stamp
        g.ns, g.id, g.type = 'warehouse_goal', 0, Marker.ARROW
        if self.target:
            x, y, th = self.target
            g.pose.position.x, g.pose.position.y = x, y
            g.pose.orientation.z, g.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            g.scale.x, g.scale.y, g.scale.z = 0.2, 0.04, 0.04
            g.color.r, g.color.g, g.color.b, g.color.a = 1.0, 0.8, 0.0, 1.0
        else:
            g.action = Marker.DELETE
        arr.markers.append(g)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = Warehouse()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.cmd()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
