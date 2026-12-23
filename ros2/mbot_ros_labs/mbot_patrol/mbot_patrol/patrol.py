#!/usr/bin/env python3
"""Event 2 Levels 2 & 3: worksite patrol.

Visits every AprilTag from the Level 1 tag file in ascending ID order: drive to a spot
in front of it, confirm the camera sees it within 50 cm, turn 360 deg, continue.
Then return to the start pose.

Level 2 (start_mode:=initial_pose): the robot starts at the Level 1 start. The node
  publishes /initialpose there for localization_node, then patrols.
Level 3 (start_mode:=global): localization_node runs with global_localization:=true.
  The node looks all around (6 stops 60 deg apart, pausing at each), then drives a
  short way into open space (raw lidar + odometry, controller disabled), and repeats
  until /localized is true. Then it
  patrols (still in ascending order, wherever it woke up).
start_mode:=none: don't touch localization (e.g. keep SLAM running from Level 1).

Crate mode (crate_mode:=true): the tags are on crates (Event 3 style: tag 2p-1 on two
opposite faces, 2p on the other two, plus the nested 10x tags). Tags 2p-1 and 2p are
then ONE patrol target, crate 2p-1. The node takes the crate centre and orientation from
the tag file (recorded in crate mode, or merged from plain tag entries), goes to the
face with the most free space in front of it, and accepts any tag of that crate within
50 cm. The lidar does not see crates, so they are painted into the planning map,
published as /map_nav (navigation_node runs on /map_nav in crate mode). The tag check
only verifies the localization in crate mode (it never re-seeds). Level 3 seeding works
differently for crates (below), since a crate tag does not say which face was seen.

Crate seeding (Level 3, crate mode): a crate looks the same after a 180 deg turn, so a
sighting of tag 2p-1 gives two candidate robot poses, one in front of each face with
that tag (four if the tag file has no odd_yaw_deg: then any face). A candidate is
dropped if the robot could not be there: not free in the map (crates painted in) with
seed_clearance, or a wall / crate between it and the face. Candidates are compared as
map -> odom offsets, so sightings from a turning / driving robot still line up; each
needs tag_check_count sightings within crate_seed_window s that agree. Then:
  - one place left: seed /initialpose there (no need to wait for the particle filter);
  - several: once the particle cloud is tight (< 0.10 m) and the filter's pose matches
    exactly one of them (tag_check_dist, 20 deg), seed there;
  - none: warn (map or tag file wrong) and keep turning / driving.
Sightings are collected from the start (also before the filter initializes); seeding
waits for the filter's first /particle_cloud.

Tag seeding (Level 3): while turning/driving to localize, any known tag within
tag_check_range gives the robot pose directly (tag file pose + the tag's pose relative to
the robot). As soon as tag_check_count detections within 1.5 s agree, that pose goes to
/initialpose and localization is done, without waiting for the particle filter.

Tag check (safety net): once localized, every detection of a known tag within
tag_check_range is compared with where the Level 1 tag file says it is. Agreement
within tag_check_dist confirms the localization. If tag_check_count detections in a
row (within 1.5 s) are all farther off, the localization is wrong: the robot pose is
computed from the tag instead (tag file pose + the tag's pose relative to the robot,
which does not depend on the map estimate) and sent to /initialpose.

Inputs:   tags_file (Level 1 recorder output), /map (map_server), TF map -> base_footprint,
          /detections + TF map/camera -> <family>:<id>, /localized, /gyrodom
Outputs:  /goal_pose (travel, via navigation_node), /waypoints (turns, via controller_node),
          /initialpose (Level 2), /patrol/status (std_msgs/String), /patrol/markers
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Pose2D, PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from mbot_interfaces.msg import Pose2DArray
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from mbot_patrol.tag_file import (crate_cells, crate_faces, crates_from_tags, is_odd_face, load_tags,
                                  tag_key)

PATROL_DIST = 0.50      # competition rule: tag within 50 cm of the camera


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def se2_compose(a, b):
    """a * b for 2D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def se2_inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2])


def tag_facing_yaw(q):
    """Yaw of a tag's z axis (out of its face) from its orientation quaternion."""
    zx = 2.0 * (q.x * q.z + q.w * q.y)
    zy = 2.0 * (q.y * q.z - q.w * q.x)
    return math.atan2(zy, zx)


class Patrol(Node):
    def __init__(self):
        super().__init__('patrol')
        p = self.declare_parameter
        self.tags_file = p('tags_file', '').value
        self.start_mode = p('start_mode', 'initial_pose').value     # initial_pose | global | none
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.camera_frame = p('camera_frame', 'camera').value
        self.home = (p('home_x', 0.0).value, p('home_y', 0.0).value, p('home_theta', 0.0).value)
        # m, robot centre to tag. Same as crate_standoff (was 0.35, measured from 3 cm in
        # front of the tag, so ~0.38 m). Lower limit: planner inflation 0.13 and
        # robot_clearance 0.14 from the tag's wall.
        self.standoff = p('standoff', 0.22).value
        self.robot_clearance = p('robot_clearance', 0.14).value
        self.goal_timeout = p('goal_timeout', 60.0).value
        self.localize_timeout = p('localize_timeout', 90.0).value
        self.occ_thresh = p('occupied_thresh', 65).value
        # Tag check / re-seed (see docstring)
        self.tag_check = p('tag_check', True).value
        self.tag_check_range = p('tag_check_range', 1.2).value      # m, camera -> tag
        self.tag_check_dist = p('tag_check_dist', 0.35).value       # m, agree / disagree
        self.tag_check_count = p('tag_check_count', 3).value
        # Level 3 localization moves (driven directly on /cmd_vel, controller disabled)
        self.spin_speed = p('localize_spin_speed', 0.5).value       # rad/s
        # The look-around is stepped like the Level 1 exploration spin: pause, turn a step,
        # pause, ... Tag seeding needs tag_check_count detections within 1.5 s, so the
        # camera needs to hold still on each view.
        self.spin_step = math.radians(p('localize_spin_step_deg', 60.0).value)
        self.spin_pause = p('localize_spin_pause', 1.5).value       # s at each stop
        self.explore_step = p('localize_drive_step', 0.3).value     # m per cycle
        self.explore_speed = p('localize_drive_speed', 0.12).value  # m/s
        self.front_clearance = p('localize_front_clearance', 0.25).value  # m

        if not self.tags_file:
            raise RuntimeError("Parameter 'tags_file' is required (Level 1 tag recorder output)")
        # Nested tags: the inner tag 10*N counts as tag N (same centre and facing)
        self.merge_nested = p('merge_nested', True).value
        self.family, tags = load_tags(self.tags_file, self.merge_nested)
        # Crate mode (see docstring): targets are crates, keyed by their odd tag ID
        self.crate_mode = p('crate_mode', False).value
        self.crate_size = p('crate_size', 0.10).value
        self.crate_grow = p('crate_grow', 0.02).value       # m added around crates in the map
        self.crate_clear_cap = p('crate_clearance_cap', 1.0).value   # m, face clearance scored up to
        # m, robot centre to crate face where the 360 deg turn happens. Lower limit: the
        # planner's inflation (0.13) + crate_grow (0.02) and robot_clearance (0.14 + 0.02).
        self.crate_standoff = p('crate_standoff', 0.22).value
        # Crate seeding (Level 3, see docstring)
        self.seed_clearance = p('seed_clearance', 0.08).value     # m, candidate pose to obstacles
        self.crate_seed_window = p('crate_seed_window', 3.0).value  # s, sightings that must agree
        if self.crate_mode:
            tags = crates_from_tags(tags, self.crate_size, self.merge_nested)
            for c in tags.values():
                self.get_logger().info(
                    f'Crate {c["id"]}/{c["id"] + 1}: centre ({c["cx"]:.2f}, {c["cy"]:.2f}), '
                    f'turned {c["axis_deg"]:.0f} deg')
        elif any(t.get('crate') for t in tags.values()):
            self.get_logger().warn('The tag file was recorded in crate mode; pass crate_mode:=true '
                                   '(otherwise each crate is treated as a single tag)')
        self.tags = {tid: dict(t) for tid, t in tags.items()}           # navigation targets (refined live)
        self.tag_ref = {tid: dict(t) for tid, t in tags.items()}        # Level 1 poses, never modified
        self.order = sorted(self.tags)

        self.grid = self.map_info = self.clearance = None
        self.v = self.w = 0.0
        self.localized = False
        self.path_failed = False
        self.det_queue = deque()      # (stamp, receive_time, [frames])
        self.live = {}                # tag id -> latest live detection (map frame + camera dist)
        self.surveyed = []
        self.loc_ready = self.start_mode == 'none'   # tag check only once localized
        self.mismatches = deque()      # (time, error m, seed pose (x, y, yaw), stamp msg, tag id)
        self.check_pause_until = 0.0
        self.verified = False
        self.global_phase = False      # Level 3 localization in progress: seed from tags
        self.seed_samples = deque()    # (time, (x, y, yaw), stamp msg, tag id)
        # Crate seeding: (time, (crate, face), map->odom, ok, stamp msg, odom->base)
        self.crate_samples = deque()
        self.crate_seeded = False
        self.cloud_std = None          # particle position spread (m), during global localization
        self.status = 'starting'
        self.scan = None
        self.cloud_count = 0      # /particle_cloud messages seen (first = global init done)
        self.lidar_yaw = math.pi    # lidar is mounted backwards; refined from TF

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Odometry, '/gyrodom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/localized', self.on_localized, latched)
        self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections, 10)
        self.create_subscription(Path, '/planned_path', self.on_planned_path, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/particle_cloud', self.on_cloud, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.waypoints_pub = self.create_publisher(Pose2DArray, '/waypoints', latched)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.status_pub = self.create_publisher(String, '/patrol/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/patrol/markers', 10)
        self.map_nav_pub = self.create_publisher(OccupancyGrid, '/map_nav', latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.enable_pub = self.create_publisher(Bool, '/controller/enable', latched)

        self.mission_gen = self.mission()
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(
            f'Patrol: tags {self.order} from {self.tags_file}, start_mode={self.start_mode}, '
            f'home ({self.home[0]:.2f}, {self.home[1]:.2f}, {math.degrees(self.home[2]):.0f} deg)')

    # ================================================================== inputs
    def on_odom(self, msg):
        self.v, self.w = msg.twist.twist.linear.x, msg.twist.twist.angular.z

    def on_localized(self, msg):
        self.localized = msg.data

    def on_scan(self, msg):
        if self.scan is None:
            try:
                q = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id,
                                                    Time()).transform.rotation
                self.lidar_yaw = yaw_from_quat(q)
            except TransformException:
                pass
        self.scan = msg

    def on_cloud(self, msg):
        self.cloud_count += 1
        if self.crate_mode and self.start_mode == 'global' and not self.localized:
            try:
                xy = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
            except Exception:       # noqa: BLE001 (malformed cloud: just no tie-break)
                return
            if len(xy):
                self.cloud_std = float(np.sqrt(xy[:, 0].var() + xy[:, 1].var()))

    def on_planned_path(self, msg):
        if not msg.poses:
            self.path_failed = True

    def on_detections(self, msg):
        if msg.detections:
            # One detection per tag per frame (the tag checks count detections), preferring
            # the big outer tag over its nested inner one.
            by_key = {}
            for d in sorted(msg.detections, key=lambda d: d.id):
                by_key.setdefault(tag_key(d.id, self.merge_nested, self.crate_mode), d)
            # (key, TF frame, odd: tag 2p-1 rather than 2p (crate mode: which faces))
            frames = [(key, f'{d.family or self.family}:{d.id}',
                       tag_key(d.id, self.merge_nested) % 2 == 1) for key, d in by_key.items()]
            self.det_queue.append((msg.header.stamp, self.now_s(), frames))

    def on_map(self, msg):
        info = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        if self.crate_mode:
            # The lidar does not see crates: paint them in, for our own checks and for
            # navigation_node (/map_nav)
            for c in self.tags.values():
                grid[crate_cells(info, grid.shape, c['cx'], c['cy'], c['axis_deg'], c['size'],
                                 self.crate_grow)] = 100
            out = OccupancyGrid()
            out.header, out.info = msg.header, info
            out.data = grid.astype(np.int8).ravel().tolist()
            self.map_nav_pub.publish(out)
        blocked = (grid >= self.occ_thresh) | (grid < 0)
        self.clearance = (distance_transform_edt(~blocked) * info.resolution
                          if blocked.any() else np.full(grid.shape, np.inf))
        self.grid, self.map_info = grid, info

    def face_clearance(self, fx, fy, yaw):
        """Free distance (m) in front of a crate face along its normal, up to
        crate_clearance_cap (walls, unknown space and other crates block)."""
        if self.grid is None:
            return 0.0
        res = self.map_info.resolution
        H, W = self.grid.shape
        d = self.crate_grow + res
        while d < self.crate_clear_cap:
            r = int(math.floor((fy + d * math.sin(yaw) - self.map_info.origin.position.y) / res))
            c = int(math.floor((fx + d * math.cos(yaw) - self.map_info.origin.position.x) / res))
            if not (0 <= r < H and 0 <= c < W):
                break
            v = self.grid[r, c]
            if v >= self.occ_thresh or v < 0:
                break
            d += res / 2
        return d

    def process_detections(self):
        """Turn queued detections into map-frame tag poses once their TF is available."""
        now = self.now_s()
        keep = deque()
        while self.det_queue:
            stamp_msg, received, frames = self.det_queue.popleft()
            stamp = Time.from_msg(stamp_msg)
            pending = []
            for tid, frame, odd in frames:
                # The map frame only exists once localization_node runs; crate seeding
                # needs only the robot-relative pose, so it starts before that
                has_map = self.tf_buffer.can_transform(self.map_frame, frame, stamp)
                if not has_map and not (self.crate_mode and self.start_mode == 'global'
                                        and self.tf_buffer.can_transform('odom', frame, stamp)):
                    pending.append((tid, frame, odd))
                    continue
                try:
                    c = self.tf_buffer.lookup_transform(self.camera_frame, frame, stamp).transform
                    b = self.tf_buffer.lookup_transform(self.base_frame, frame, stamp).transform
                except TransformException:
                    continue
                dist = math.sqrt(c.translation.x ** 2 + c.translation.y ** 2 + c.translation.z ** 2)
                self.seed_from_crate(tid, odd, b, dist, stamp_msg)
                if not has_map:
                    continue
                try:
                    m = self.tf_buffer.lookup_transform(self.map_frame, frame, stamp).transform
                except TransformException:
                    continue
                self.live[tid] = {'t': received, 'x': m.translation.x, 'y': m.translation.y,
                                  'yaw': tag_facing_yaw(m.rotation), 'dist': dist}
                self.check_tag(tid, m, b, dist, stamp_msg)
                self.seed_from_tag(tid, b, dist, stamp_msg)
            if pending and now - received < 1.5:
                keep.append((stamp_msg, received, pending))
        self.det_queue = keep

    def check_tag(self, tid, m, b, dist, stamp_msg):
        """Compare a live detection with the Level 1 tag file; re-seed if they disagree."""
        ref = self.tag_ref.get(tid)
        now = self.now_s()
        if (not self.tag_check or not self.loc_ready or ref is None or
                dist > self.tag_check_range or now < self.check_pause_until):
            return
        if self.crate_mode:
            # Which face was seen is ambiguous: compare with the nearest face, verify only
            err = min(math.hypot(m.translation.x - fx, m.translation.y - fy)
                      for fx, fy, _ in crate_faces(ref['cx'], ref['cy'], ref['axis_deg'], ref['size']))
            if err <= self.tag_check_dist and not self.verified:
                self.verified = True
                self.get_logger().info(f'Localization verified by crate {tid} (off by {err*100:.0f} cm)')
            elif err > self.tag_check_dist:
                self.get_logger().warn(f'Crate {tid} seen {err*100:.0f} cm from its Level 1 position',
                                       throttle_duration_sec=3.0)
            return
        err = math.hypot(m.translation.x - float(ref['x']), m.translation.y - float(ref['y']))
        if err <= self.tag_check_dist:
            self.mismatches.clear()
            if not self.verified:
                self.verified = True
                self.get_logger().info(f'Localization verified by tag {tid} (off by {err*100:.0f} cm)')
            return
        self.mismatches.append((now, err, self.pose_from_tag(ref, b), stamp_msg, tid))
        while self.mismatches and now - self.mismatches[0][0] > 1.5:
            self.mismatches.popleft()
        if len(self.mismatches) < self.tag_check_count:
            return
        xs = np.array([s[2][0] for s in self.mismatches]); ys = np.array([s[2][1] for s in self.mismatches])
        ths = np.array([s[2][2] for s in self.mismatches])
        sx, sy = float(np.median(xs)), float(np.median(ys))
        sth = math.atan2(float(np.mean(np.sin(ths))), float(np.mean(np.cos(ths))))
        last_stamp = self.mismatches[-1][3]
        self.get_logger().warn(
            f'LOCALIZATION MISMATCH: tag {tid} is {err*100:.0f} cm from its Level 1 position '
            f'({len(self.mismatches)} detections). Re-seeding from the tag at '
            f'({sx:.2f}, {sy:.2f}, {math.degrees(sth):.0f} deg)')
        self.publish_initial_pose(sx, sy, sth, last_stamp)
        self.mismatches.clear()
        self.verified = False
        self.check_pause_until = now + 5.0       # let the particle filter settle

    @staticmethod
    def pose_from_tag(ref, b):
        """Robot pose in the map from a tag's Level 1 pose (ref) and its pose relative to
        the robot (b, base_footprint -> tag): independent of the current map estimate."""
        th = wrap(math.radians(float(ref['yaw_deg'])) - tag_facing_yaw(b.rotation))
        rx, ry = b.translation.x, b.translation.y
        x = float(ref['x']) - (math.cos(th) * rx - math.sin(th) * ry)
        y = float(ref['y']) - (math.sin(th) * rx + math.cos(th) * ry)
        return x, y, th

    def publish_initial_pose(self, x, y, th, stamp_msg):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp_msg           # odometry baseline at the detection time
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.01
        self.init_pub.publish(msg)

    def seed_from_tag(self, tid, b, dist, stamp_msg):
        """Level 3: localize directly from consistent detections of a known tag."""
        ref = self.tag_ref.get(tid)
        if (self.crate_mode or not self.global_phase or self.localized or ref is None
                or dist > self.tag_check_range):
            return                              # already localized (e.g. by the particle filter)
        now = self.now_s()
        self.seed_samples.append((now, self.pose_from_tag(ref, b), stamp_msg, tid))
        while self.seed_samples and now - self.seed_samples[0][0] > 1.5:
            self.seed_samples.popleft()
        if len(self.seed_samples) < self.tag_check_count:
            return
        xs = np.array([s[1][0] for s in self.seed_samples]); ys = np.array([s[1][1] for s in self.seed_samples])
        ths = np.array([s[1][2] for s in self.seed_samples])
        mx, my = float(np.median(xs)), float(np.median(ys))
        mth = math.atan2(float(np.mean(np.sin(ths))), float(np.mean(np.cos(ths))))
        spread = float(np.max(np.hypot(xs - mx, ys - my)))
        yaw_spread = float(np.max(np.abs(np.angle(np.exp(1j * (ths - mth))))))
        if spread > 0.15 or yaw_spread > math.radians(10):
            return                              # not consistent yet; keep collecting
        ids = sorted({s[3] for s in self.seed_samples})
        self.get_logger().info(
            f'Localized from tag(s) {ids}: ({mx:.2f}, {my:.2f}, {math.degrees(mth):.0f} deg) '
            f'from {len(self.seed_samples)} detections (spread {spread*100:.0f} cm)')
        self.publish_initial_pose(mx, my, mth, self.seed_samples[-1][2])
        self.seed_samples.clear()
        self.global_phase = False               # localization_node now publishes /localized

    def seed_from_crate(self, key, odd, b, dist, stamp_msg):
        """Level 3, crate mode: candidate robot poses from a crate sighting (see docstring)."""
        ref = self.tag_ref.get(key)
        if (not self.crate_mode or self.start_mode != 'global' or self.localized
                or self.crate_seeded or ref is None or dist > self.tag_check_range):
            return
        try:
            t = self.tf_buffer.lookup_transform('odom', self.base_frame,
                                                Time.from_msg(stamp_msg)).transform
        except TransformException:
            return
        odom_base = (t.translation.x, t.translation.y, yaw_from_quat(t.rotation))
        now = self.now_s()
        odd_yaw = ref.get('odd_yaw_deg')
        for k, (fx, fy, fyaw) in enumerate(crate_faces(ref['cx'], ref['cy'], ref['axis_deg'],
                                                       ref['size'])):
            if odd_yaw is not None and is_odd_face(fyaw, odd_yaw) != odd:
                continue                        # the other tag is on this face
            x, y, th = self.pose_from_tag({'x': fx, 'y': fy, 'yaw_deg': fyaw}, b)
            ok = (self.seed_spot_ok(x, y)
                  and self.line_of_sight(x, y, fx, fy, end_skip=self.crate_los_skip()))
            map_odom = se2_compose((x, y, th), se2_inverse(odom_base))
            self.crate_samples.append((now, (key, k), map_odom, ok, stamp_msg, odom_base))
        self.decide_crate_seed()

    def decide_crate_seed(self):
        """Called on each sighting and each tick (the particle cloud may tighten while no
        crate is in view)."""
        if not self.crate_mode or self.localized or self.crate_seeded:
            return
        now = self.now_s()
        while self.crate_samples and now - self.crate_samples[0][0] > self.crate_seed_window:
            self.crate_samples.popleft()
        if self.cloud_count == 0 or not self.crate_samples:
            return                              # filter not initialized yet: keep collecting
        odom_now = self.crate_samples[-1][5]    # compare candidates at the latest odom pose
        groups = {}
        for smp in self.crate_samples:
            groups.setdefault(smp[1], []).append(smp)
        cands = []                              # (robot pose now, ok, (crate, face), n)
        for gk, ss in groups.items():
            if len(ss) < self.tag_check_count:
                continue
            poses = np.array([se2_compose(smp[2], odom_now) for smp in ss])
            mx, my = float(np.median(poses[:, 0])), float(np.median(poses[:, 1]))
            mth = math.atan2(float(np.mean(np.sin(poses[:, 2]))), float(np.mean(np.cos(poses[:, 2]))))
            if (np.max(np.hypot(poses[:, 0] - mx, poses[:, 1] - my)) > 0.15 or
                    np.max(np.abs(np.angle(np.exp(1j * (poses[:, 2] - mth))))) > math.radians(10)):
                continue                        # not consistent (yet)
            ok = sum(smp[3] for smp in ss) * 2 > len(ss)
            cands.append(((mx, my, mth), ok, gk, len(ss)))
        if not cands:
            return

        def same(a, b, d=0.15, yaw=math.radians(10)):
            return math.hypot(a[0] - b[0], a[1] - b[1]) <= d and abs(wrap(a[2] - b[2])) <= yaw

        # Places the robot could be (two crates seen at once give the same place)
        places = []
        for c in (c for c in cands if c[1]):
            for pl in places:
                if same(pl[0][0], c[0]):
                    pl.append(c)
                    break
            else:
                places.append([c])
        desc = ', '.join(f'crate {gk[0]} face {gk[1]} -> ({p[0]:.2f}, {p[1]:.2f}, '
                         f'{math.degrees(p[2]):.0f} deg) {"ok" if ok else "rejected"}'
                         for p, ok, gk, _ in cands)
        if not places:
            self.get_logger().warn(f'Crate seeding: every candidate pose is blocked in the map '
                                   f'({desc}); map or tag file off?', throttle_duration_sec=5.0)
            return
        if len(places) == 1:
            chosen, why = places[0][0], 'the only candidate in free space'
        else:
            if self.cloud_std is None or self.cloud_std > 0.10:
                self.get_logger().info(f'Crate seeding: {len(places)} possible places ({desc}); '
                                       'waiting for the particle filter to pick one',
                                       throttle_duration_sec=5.0)
                return
            try:
                t = self.tf_buffer.lookup_transform(self.map_frame, 'odom', Time()).transform
            except TransformException:
                return
            filt = se2_compose((t.translation.x, t.translation.y, yaw_from_quat(t.rotation)), odom_now)
            match = [pl for pl in places if same(pl[0][0], filt, self.tag_check_dist, math.radians(20))]
            if len(match) != 1:
                self.get_logger().info(
                    f'Crate seeding: {len(places)} possible places ({desc}); the particle filter '
                    f'at ({filt[0]:.2f}, {filt[1]:.2f}, {math.degrees(filt[2]):.0f} deg) matches '
                    f'{len(match)} of them', throttle_duration_sec=5.0)
                return
            chosen, why = match[0][0], 'the candidate the particle filter agrees with'
        # chosen[0] is the robot pose at the latest sighting's time (its odometry baseline)
        last = self.crate_samples[-1]
        x, y, th = chosen[0]
        self.get_logger().info(
            f'Localized from crate {chosen[2][0]}: ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg), '
            f'{why} ({desc})')
        self.publish_initial_pose(x, y, th, last[4])
        self.crate_seeded = True
        self.crate_samples.clear()

    def seed_spot_ok(self, x, y):
        """A crate seeding candidate: the robot could physically be at (x, y)."""
        if self.grid is None:
            return True
        r = int(math.floor((y - self.map_info.origin.position.y) / self.map_info.resolution))
        c = int(math.floor((x - self.map_info.origin.position.x) / self.map_info.resolution))
        H, W = self.grid.shape
        return 0 <= r < H and 0 <= c < W and self.clearance[r, c] >= self.seed_clearance

    def crate_los_skip(self):
        """Line of sight to a crate face: ignore the crate's own painted cells."""
        res = self.map_info.resolution if self.map_info else 0.05
        return self.crate_grow + 2.0 * res

    def seen(self, tid, max_age=0.6):
        d = self.live.get(tid)
        return d if d and self.now_s() - d['t'] <= max_age else None

    # ================================================================== helpers
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw_from_quat(t.rotation)

    def stopped(self):
        return abs(self.v) < 0.02 and abs(self.w) < 0.05

    def set_status(self, s):
        self.status = s
        self.get_logger().info(s)

    def free_spot(self, x, y):
        if self.grid is None:
            return True
        r = int(math.floor((y - self.map_info.origin.position.y) / self.map_info.resolution))
        c = int(math.floor((x - self.map_info.origin.position.x) / self.map_info.resolution))
        H, W = self.grid.shape
        return 0 <= r < H and 0 <= c < W and self.clearance[r, c] >= self.robot_clearance

    def line_of_sight(self, ox, oy, tx, ty, end_skip=None):
        """No wall between (ox, oy) and (tx, ty), ignoring the last end_skip m (default
        1.5 cells: the tag's own wall; crates: crate_los_skip())."""
        if self.grid is None:
            return True
        res = self.map_info.resolution
        end_skip = 1.5 * res if end_skip is None else end_skip
        d = math.hypot(tx - ox, ty - oy)
        n = max(2, int(d / (0.5 * res)))
        H, W = self.grid.shape
        for k in range(n):
            s = k / (n - 1)
            if (1 - s) * d <= end_skip:        # ignore the last cells (the tag's own wall)
                break
            r = int(math.floor((oy + (ty - oy) * s - self.map_info.origin.position.y) / res))
            c = int(math.floor((ox + (tx - ox) * s - self.map_info.origin.position.x) / res))
            if not (0 <= r < H and 0 <= c < W):
                return False
            v = self.grid[r, c]
            if v >= self.occ_thresh or v < 0:
                return False
        return True

    def standoff_spots(self, tx, ty, yaw):
        """Reachable spots in front of a tag facing it, best first."""
        if self.crate_mode:
            # (tx, ty) is the crate face; get close, fall back to farther spots only
            fx, fy = tx, ty
            dists = (self.crate_standoff, self.crate_standoff + 0.05, self.crate_standoff + 0.12)
        else:
            # Same distances as crate mode, measured from the tag itself. The line of
            # sight is checked to a point 3 cm in front of the tag (off its wall cell).
            fx, fy = tx + 0.03 * math.cos(yaw), ty + 0.03 * math.sin(yaw)
            dists = (self.standoff, self.standoff + 0.05, self.standoff + 0.12)
        spots = []
        for s in dists:
            for a in (0.0, 0.3, -0.3, 0.6, -0.6):
                px, py = tx + s * math.cos(yaw + a), ty + s * math.sin(yaw + a)
                skip = self.crate_los_skip() if self.crate_mode else None
                if self.free_spot(px, py) and self.line_of_sight(px, py, fx, fy, skip):
                    spots.append((px, py, math.atan2(fy - py, fx - px)))
        return spots

    def send_goal(self, x, y, theta):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
        self.path_failed = False
        self.goal_pub.publish(msg)

    def send_turn(self, heading):
        p = self.pose()
        if p is None:
            return
        msg = Pose2DArray()
        msg.poses = [Pose2D(x=p[0], y=p[1], theta=heading)]
        self.waypoints_pub.publish(msg)

    # ================================================================== primitives (generators)
    def wait(self, seconds):
        end = self.now_s() + seconds
        while self.now_s() < end:
            yield

    def drive_to(self, x, y, theta, timeout=None):
        """Returns True on arrival, False on no path / timeout."""
        timeout = timeout or self.goal_timeout
        self.send_goal(x, y, theta)
        start, arrived = self.now_s(), None
        while True:
            yield
            if self.path_failed:
                return False
            if self.now_s() - start > timeout:
                return False
            p = self.pose()
            if p and math.hypot(p[0] - x, p[1] - y) < 0.08 and self.stopped():
                arrived = arrived or self.now_s()
                if self.now_s() - arrived > 0.4:
                    return True
            else:
                arrived = None

    def turn_to(self, heading, tol=math.radians(4), timeout=10.0):
        self.send_turn(heading)
        start = self.now_s()
        while self.now_s() - start < timeout:
            yield
            p = self.pose()
            if p and abs(wrap(p[2] - heading)) < tol and self.stopped():
                return True
        return False

    # ================================================================== mission
    def mission(self):
        while self.grid is None or self.pose() is None and self.start_mode == 'none':
            self.status = 'waiting for map / pose'
            yield
        yield from self.localize()
        self.loc_ready = True
        self.check_pause_until = self.now_s() + 1.0
        for tid in self.order:
            yield from self.survey(tid)
        yield from self.go_home()
        missing = [t for t in self.order if t not in self.surveyed]
        self.set_status(f'PATROL DONE: surveyed {self.surveyed}'
                        + (f', missed {missing}' if missing else ''))
        while True:
            yield

    def localize(self):
        if self.start_mode == 'none':
            return
        if self.start_mode == 'initial_pose':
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
            return
        yield from self.localize_global()

    # ------------------------------------------------------------------ Level 3 localization
    def localize_global(self):
        """Look all around (stepped, see stepped_spin), then drive a short way into open
        space, repeat until /localized.

        A 360 deg lidar sees nearly the same thing from every heading, so turning alone
        adds little; moving to a new spot does. Before convergence the map pose jumps
        around, so this drives directly on /cmd_vel using odometry (odom -> base) and the
        raw /scan, with the controller disabled (/controller/enable false)."""
        self.enable_pub.publish(Bool(data=False))
        # Hold still until localization_node has done its global init: its first
        # /particle_cloud comes right after it scored the big starting pool on a scan.
        self.set_status('Global localization: waiting for the particle filter to initialize')
        start = self.now_s()
        while self.cloud_count == 0 and self.now_s() - start < 15.0:
            self.cmd_pub.publish(Twist())
            yield
        if self.cloud_count == 0:
            self.get_logger().warn('No /particle_cloud after 15 s; starting to move anyway')
        yield from self.wait(1.0)
        self.global_phase = True                # seed straight from a tag if one is seen
        self.set_status('Global localization: turn, then drive into open space, until localized '
                        '(or until a known tag is seen)')
        start = self.now_s()
        cycle = 0
        while not self.localized and self.now_s() - start < self.localize_timeout:
            cycle += 1
            # 1. look all around, pausing at each stop
            yield from self.stepped_spin()
            if self.localized:
                break
            # 2. head for the most open direction and drive a little
            rel = self.open_direction()
            if rel is None:
                self.get_logger().warn('Localization: no scan yet / no open direction')
                yield from self.wait(0.5)
                continue
            self.get_logger().info(f'Localization cycle {cycle}: not converged; driving '
                                   f'{self.explore_step:.2f} m toward {math.degrees(rel):.0f} deg')
            yield from self.odom_turn(rel, 0.6)
            if self.localized:
                break
            yield from self.odom_drive(self.explore_step)
        self.global_phase = False
        self.cmd_pub.publish(Twist())
        if not self.localized:
            self.set_status('Localization timed out; continuing with the current estimate')
        self.enable_pub.publish(Bool(data=True))
        yield from self.wait(1.0)
        p = self.pose()
        if p:
            self.set_status(f'Localized at ({p[0]:.2f}, {p[1]:.2f}, {math.degrees(p[2]):.0f} deg)')

    def odom_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('odom', self.base_frame, Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw_from_quat(t.rotation)

    def odom_turn(self, angle, speed):
        """Turn by `angle` (rad, signed) on odometry; stops early once localized."""
        p = self.odom_pose()
        while p is None:
            yield
            p = self.odom_pose()
        last, turned, start = p[2], 0.0, self.now_s()
        while abs(turned) < abs(angle) - 0.03 and self.now_s() - start < 30.0:
            if self.localized:
                break
            remaining = abs(angle) - abs(turned)
            w = math.copysign(min(speed, max(0.25, 1.5 * remaining)), angle)
            self.cmd_pub.publish(Twist(angular=Vector3(z=w)))
            yield
            p = self.odom_pose()
            if p:
                turned += wrap(p[2] - last)
                last = p[2]
        self.cmd_pub.publish(Twist())
        yield from self.wait(0.3)

    def stepped_spin(self):
        """Look all around in place: pause at the current heading, then turn spin_step
        (CCW) and pause, until every stop has had its pause (6 stops for 60 deg; the
        last step back to the start is skipped). Stop headings are measured from the
        start, so small shortfalls don't add up. Stops early once localized."""
        p = self.odom_pose()
        while p is None:
            yield
            p = self.odom_pose()
        h0 = p[2]
        views = max(1, math.ceil(2 * math.pi / self.spin_step - 1e-6))
        for k in range(views):
            if k > 0:
                p = self.odom_pose()
                if p is not None:
                    yield from self.odom_turn(wrap(h0 + k * self.spin_step - p[2]), self.spin_speed)
            if self.localized:
                return
            end = self.now_s() + self.spin_pause
            while self.now_s() < end and not self.localized:
                self.cmd_pub.publish(Twist())
                yield
            if self.localized:
                return

    def odom_drive(self, dist):
        """Drive straight forward up to `dist` m on odometry, stopping for obstacles."""
        p0 = self.odom_pose()
        start = self.now_s()
        while p0 is not None and self.now_s() - start < 15.0:
            if self.localized:
                break
            p = self.odom_pose()
            if p and math.hypot(p[0] - p0[0], p[1] - p0[1]) >= dist:
                break
            front = self.scan_clearance(0.0, math.radians(25))
            if front is not None and front < self.front_clearance:
                self.get_logger().info(f'Localization: obstacle {front:.2f} m ahead, stopping')
                break
            self.cmd_pub.publish(Twist(linear=Vector3(x=self.explore_speed)))
            yield
        self.cmd_pub.publish(Twist())
        yield from self.wait(0.5)

    def scan_clearance(self, direction, half_width):
        """Closest lidar return within +-half_width of `direction` (rad, robot frame)."""
        sc = self.scan
        if sc is None:
            return None
        r = np.asarray(sc.ranges, dtype=np.float64)
        ang = sc.angle_min + np.arange(r.size) * sc.angle_increment + self.lidar_yaw
        ang = np.angle(np.exp(1j * (ang - direction)))
        valid = np.isfinite(r) & (r >= sc.range_min)
        sel = valid & (np.abs(ang) <= half_width)
        return float(r[sel].min()) if sel.any() else sc.range_max

    def open_direction(self):
        """Robot-frame direction with the most free space (scored up to 1.5 m)."""
        if self.scan is None:
            return None
        best, best_score = None, -1.0
        for k in range(36):
            d = wrap(k * math.radians(10))
            c = self.scan_clearance(d, math.radians(20))
            score = min(c, 1.5) - 0.05 * abs(d)        # mild preference for straight ahead
            if score > best_score:
                best, best_score = d, score
        return best     # odom_drive still stops early if something is close ahead

    def survey(self, tid):
        t = self.tags[tid]
        if self.crate_mode:
            # Crate faces, the one with the most free space in front first
            faces = []
            for fx, fy, fyaw in crate_faces(t['cx'], t['cy'], t['axis_deg'], t['size']):
                yaw = math.radians(fyaw)
                faces.append((self.face_clearance(fx, fy, yaw), fx, fy, yaw))
            faces.sort(key=lambda f: -f[0])
            self.get_logger().info(f'Crate {tid}: face clearances ' + ', '.join(
                f'{math.degrees(f[3]):.0f} deg: {f[0]:.2f} m' for f in faces))
            targets = [f[1:] for f in faces]
            name = f'Crate {tid}'
        else:
            targets = [(float(t['x']), float(t['y']), math.radians(float(t['yaw_deg'])))]
            name = f'Tag {tid}'
        tx, ty, tyaw = targets[0]
        self.set_status(f'{name}: heading to ({tx:.2f}, {ty:.2f})')
        self.current = (tid, None)

        # 1. Drive to a spot in front of the tag (try alternatives if unreachable)
        reached = None
        for tx, ty, tyaw in targets:
            for spot in self.standoff_spots(tx, ty, tyaw)[:6]:
                self.current = (tid, spot)
                ok = yield from self.drive_to(*spot)
                if ok:
                    reached = spot
                    break
                self.get_logger().warn(f'{name}: spot ({spot[0]:.2f}, {spot[1]:.2f}) unreachable, trying another')
            if reached is not None:
                break
        if reached is None:
            self.set_status(f'{name}: no reachable spot in front of it; SKIPPING')
            return

        # 2. Face it and confirm it is detected within 50 cm; re-aim from the live
        #    detection if the stored pose was off.
        for attempt in range(2):
            p = self.pose()
            yield from self.turn_to(math.atan2(ty - p[1], tx - p[0]))
            det = None
            for _ in range(25):                     # up to 2.5 s
                yield
                det = self.seen(tid)
                if det:
                    break
            if det is None:
                for off in (0.6, -0.6):             # look a bit left / right
                    yield from self.turn_to(wrap(math.atan2(ty - p[1], tx - p[0]) + off))
                    yield from self.wait(0.8)
                    det = self.seen(tid, max_age=1.0)
                    if det:
                        break
            if det is None:
                self.get_logger().warn(f'{name}: not detected here (stored pose may be off)')
                break
            # Update the tag pose from the live detection (better than the Level 1 estimate)
            tx, ty, tyaw = det['x'], det['y'], det['yaw']
            if not self.crate_mode:        # a crate keeps its centre; tx, ty = the face seen
                self.tags[tid].update({'x': tx, 'y': ty, 'yaw_deg': math.degrees(tyaw)})
            if det['dist'] <= PATROL_DIST - 0.05:
                self.get_logger().info(f'{name}: detected at {det["dist"]*100:.0f} cm')
                break
            self.get_logger().info(f'{name}: detected at {det["dist"]*100:.0f} cm, moving closer')
            spots = self.standoff_spots(tx, ty, tyaw)
            if not spots:
                break
            yield from self.drive_to(*spots[0])

        # 3. Turn 360 deg in four 90 deg steps (always the same direction)
        self.set_status(f'{name}: 360 deg turn')
        p = self.pose()
        h0 = p[2]
        for k in range(1, 5):
            yield from self.turn_to(wrap(h0 + k * math.pi / 2), tol=math.radians(6), timeout=8.0)
        self.surveyed.append(tid)
        self.set_status(f'{name}: surveyed ({len(self.surveyed)}/{len(self.order)})')

    def go_home(self):
        hx, hy, ht = self.home
        self.set_status('Returning home')
        self.current = (None, (hx, hy, ht))
        ok = yield from self.drive_to(hx, hy, ht, timeout=90.0)
        if not ok:
            self.get_logger().warn('Could not reach home exactly; trying nearby spots')
            for r in (0.1, 0.2, 0.3):
                for a in np.linspace(0, 2 * np.pi, 8, endpoint=False):
                    x, y = hx + r * math.cos(a), hy + r * math.sin(a)
                    if self.free_spot(x, y):
                        ok = yield from self.drive_to(x, y, ht, timeout=40.0)
                        if ok:
                            break
                if ok:
                    break
        yield from self.turn_to(ht, tol=math.radians(3))
        p = self.pose()
        if p:
            self.get_logger().info(f'Home: final pose ({p[0]:.3f}, {p[1]:.3f}, '
                                   f'{math.degrees(p[2]):.1f} deg)')

    # ================================================================== loop / output
    def tick(self):
        self.process_detections()
        self.decide_crate_seed()
        try:
            next(self.mission_gen)
        except StopIteration:
            pass

    def publish_status(self):
        self.status_pub.publish(String(data=f'{self.status} | surveyed {self.surveyed} of {self.order}'))
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for k, tid in enumerate(self.order):
            t = self.tags[tid]
            m = Marker()
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.ns, m.id, m.type = 'patrol_tags', k, Marker.TEXT_VIEW_FACING
            m.pose.position.x, m.pose.position.y = float(t.get('cx', t['x'])), float(t.get('cy', t['y']))
            m.pose.position.z = 0.45
            m.pose.orientation.w = 1.0
            m.scale.z = 0.12
            done = tid in self.surveyed
            m.color.r, m.color.g, m.color.b, m.color.a = (0.2, 1.0, 0.2, 1.0) if done else (1.0, 1.0, 1.0, 1.0)
            m.text = (f'#{k + 1}: ' + (f'crate {tid}/{tid + 1}' if self.crate_mode else f'tag {tid}')
                      + (' done' if done else ''))
            arr.markers.append(m)
        cur = getattr(self, 'current', None)
        g = Marker()
        g.header.frame_id, g.header.stamp = self.map_frame, stamp
        g.ns, g.id, g.type = 'patrol_goal', 0, Marker.ARROW
        if cur and cur[1]:
            x, y, th = cur[1]
            g.pose.position.x, g.pose.position.y = x, y
            g.pose.orientation.z, g.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            g.scale.x, g.scale.y, g.scale.z = 0.25, 0.05, 0.05
            g.color.r, g.color.g, g.color.b, g.color.a = 1.0, 0.8, 0.0, 1.0
        else:
            g.action = Marker.DELETE
        arr.markers.append(g)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = Patrol()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
