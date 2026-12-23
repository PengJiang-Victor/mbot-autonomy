#!/usr/bin/env python3
"""Lightweight 2D simulator for the MBot Classic.

Stands in for the robot (firmware + lidar driver + robot_state_publisher) so the
rest of the stack (SLAM, localization, planning, control, exploration) runs
unchanged:

  subscribes  /cmd_vel            geometry_msgs/Twist
  publishes   /odom               nav_msgs/Odometry   wheel odometry (odom -> base_footprint)
              /gyrodom            nav_msgs/Odometry   wheel + gyro odometry
              /scan               sensor_msgs/LaserScan  frame lidar_link (mounted backwards)
              TF odom -> base_footprint   from gyrodom, like the firmware
              TF (static) base_footprint -> base_link -> lidar_link / camera

  ground truth (for debugging / scoring, never used by the robot stack):
              /sim/world_map           nav_msgs/OccupancyGrid  the world, frame sim_world
              /sim/ground_truth        nav_msgs/Odometry       true pose, frame sim_world
              /sim/ground_truth_path   nav_msgs/Path
              /sim/pose_error          geometry_msgs/Vector3   estimate - truth in the map frame
                                                               (x, y in m; z = yaw in deg)
              TF (static) map -> sim_world,  sim_world -> sim_ground_truth

  Event 3 (crates_yaml set, see crates.py): forklift + crates
  subscribes  /fork/target_height std_msgs/Float32    fork height command (m above "down")
  publishes   /fork/height        std_msgs/Float32    current fork height (m), like fork_node
              /sim/crates         visualization_msgs/MarkerArray  true crates, frame sim_world
              /sim/judge          std_msgs/String     warehouse score

Frames: with slam_mode:=true the map frame is where the robot started (what
slam_node does), so map -> sim_world is the inverse of the start pose. With
slam_mode:=false the map frame is the world map's own frame (localization on a
saved copy of the world map), so map -> sim_world is the identity.
"""
import math
import os
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped, Twist, Vector3, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener
from tf2_ros import TransformException

from mbot_sim.world import World
from mbot_sim.tags import Camera, load_tags, make_tf, rot_rpy, rot_z, quat_from_rot
from mbot_sim.judge import PatrolJudge
from mbot_sim.crates import CrateWorld, ray_box, CRATE_HEIGHT


def wrap_to_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,   # x
            cr * sp * cy + sr * cp * sy,   # y
            cr * cp * sy - sr * sp * cy,   # z
            cr * cp * cy + sr * sp * sy)   # w


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Pose2D:
    __slots__ = ('x', 'y', 'theta')

    def __init__(self, x=0.0, y=0.0, theta=0.0):
        self.x, self.y, self.theta = x, y, theta

    def integrate(self, v, w, dt):
        # Midpoint integration of unicycle kinematics
        mid = self.theta + 0.5 * w * dt
        self.x += v * dt * math.cos(mid)
        self.y += v * dt * math.sin(mid)
        self.theta = wrap_to_pi(self.theta + w * dt)


class MBotSim(Node):
    # Static robot geometry, from mbot_description/urdf/mbot_classic.urdf.xacro
    BASE_LINK_Z = 0.042
    LIDAR_Z = 0.14179
    LIDAR_YAW_URDF = 3.14            # what the real robot publishes on /tf_static
    CAMERA_XYZ = (0.05751, 0.0, 0.02936)
    CAMERA_RPY = (-1.57, 0.0, -1.57)

    def __init__(self):
        super().__init__('mbot_sim')

        p = self.declare_parameter
        world_yaml           = p('world_yaml', '').value
        start                = Pose2D(p('start_x', 0.0).value, p('start_y', 0.0).value,
                                      wrap_to_pi(p('start_theta', 0.0).value))
        self.slam_mode       = p('slam_mode', True).value
        unknown_is_obstacle  = p('unknown_is_obstacle', False).value
        self.robot_radius    = p('robot_radius', 0.09).value

        self.physics_rate    = p('physics_rate', 100.0).value
        self.odom_rate       = p('odom_rate', 50.0).value
        self.scan_rate       = p('scan_rate', 10.0).value
        self.cmd_timeout     = p('cmd_timeout', 0.5).value

        # Motors: first-order lag toward the command, then accel / speed limits
        self.tau_lin         = p('motor_tau_lin', 0.10).value
        self.tau_ang         = p('motor_tau_ang', 0.08).value
        self.max_lin_accel   = p('max_lin_accel', 2.0).value
        self.max_ang_accel   = p('max_ang_accel', 8.0).value
        self.max_lin_vel     = p('max_lin_vel', 0.8).value
        self.max_ang_vel     = p('max_ang_vel', 4.0).value

        # Odometry errors (only applied while the wheels are turning).
        # *_scale_err are fixed calibration errors (fraction), *_noise are std-devs.
        self.odom_lin_scale_err = p('odom_lin_scale_err', 0.01).value
        self.odom_ang_scale_err = p('odom_ang_scale_err', 0.03).value
        self.odom_lin_noise     = p('odom_lin_noise', 0.01).value   # m/s
        self.odom_ang_noise     = p('odom_ang_noise', 0.03).value   # rad/s
        self.gyro_bias          = p('gyro_bias', 0.002).value       # rad/s
        self.gyro_noise         = p('gyro_noise', 0.005).value      # rad/s

        # Lidar
        self.num_rays        = p('scan_num_rays', 1080).value
        self.range_min       = p('scan_range_min', 0.05).value
        self.range_max       = p('scan_range_max', 12.0).value
        self.range_noise     = p('scan_range_noise', 0.01).value    # m
        self.dropout_prob    = p('scan_dropout_prob', 0.01).value

        # AprilTags + camera. tags_yaml '' = use '<world>_tags.yaml' next to the world
        # if it exists; 'none' = no tags.
        tags_yaml            = p('tags_yaml', '').value
        self.camera_rate     = p('camera_rate', 10.0).value
        cam_hfov             = math.radians(p('camera_hfov_deg', 62.2).value)
        cam_vfov             = math.radians(p('camera_vfov_deg', 48.8).value)
        cam_min_range        = p('tag_min_range', 0.04).value
        cam_max_range        = p('tag_max_range', 2.0).value      # measure on the robot!
        cam_max_incidence    = math.radians(p('tag_max_incidence_deg', 60.0).value)
        self.tag_detect_prob = p('tag_detect_prob', 0.95).value
        self.tag_pos_noise   = p('tag_pos_noise', 0.01).value          # m
        self.tag_rot_noise   = math.radians(p('tag_rot_noise_deg', 2.0).value)
        # true: tag_pos_noise is the std-dev at 1 m and scales with distance (min 1 mm),
        # closer to a real detector than a constant (Event 3 servoing is at 10-30 cm)
        self.tag_noise_scales = p('tag_noise_scales_with_distance', False).value

        # Event 2 judge (scores the patrol from ground truth). Home defaults to the start pose.
        judge_enabled        = p('judge', True).value
        home_x               = p('home_x', float('nan')).value
        home_y               = p('home_y', float('nan')).value
        home_theta           = p('home_theta', float('nan')).value

        # Event 3: crates + forklift. crates_yaml 'none' = no crates.
        crates_yaml          = p('crates_yaml', 'none').value
        crate_jitter_pos     = p('crate_jitter_pos', 0.0).value              # m, uniform +-
        crate_jitter_yaw     = math.radians(p('crate_jitter_yaw_deg', 0.0).value)
        shuffle_pairs        = p('shuffle_pairs', False).value
        self.fork_speed      = p('fork_speed', 0.04).value                   # m/s
        self.fork_max        = p('fork_max', 0.14).value                     # m

        seed                 = p('seed', -1).value
        publish_static_tf    = p('publish_static_tf', True).value

        if not world_yaml:
            raise RuntimeError("Parameter 'world_yaml' is required (path to a map .yaml)")
        self.world = World(world_yaml, unknown_is_obstacle)
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        if tags_yaml == '':
            auto = os.path.splitext(world_yaml)[0] + '_tags.yaml'
            tags_yaml = auto if os.path.exists(auto) else 'none'
        if tags_yaml != 'none':
            self.tag_family, self.tags = load_tags(tags_yaml)
            self.world.add_boxes(b for b in (t.box_obstacle() for t in self.tags) if b)
        else:
            self.tag_family, self.tags = 'tagCustom48h12', []
        self.crates = None
        if crates_yaml not in ('', 'none'):
            self.crates = CrateWorld.load(crates_yaml, self.rng, crate_jitter_pos, crate_jitter_yaw,
                                          shuffle_pairs, log=self.get_logger().info)
            for c in self.crates.crates:
                self.get_logger().info(
                    f'Crate {c.name}: pair {c.pair} (tags {c.odd_id}/{c.even_id}), {c.color}, '
                    f'({c.x:.3f}, {c.y:.3f}), forkable faces {math.degrees(c.yaw):.0f} / '
                    f'{math.degrees(wrap_to_pi(c.yaw + math.pi)):.0f} deg')
        self.fork_h = 0.0
        self.fork_target = 0.0
        self.camera = Camera(640, 480, cam_hfov, cam_vfov, cam_min_range, cam_max_range,
                             cam_max_incidence)
        # base_footprint -> camera (optical frame), same as the static TFs below
        self.T_base_cam = (make_tf(np.eye(3), np.array([0.0, 0.0, self.BASE_LINK_Z])) @
                           make_tf(rot_rpy(*self.CAMERA_RPY), np.array(self.CAMERA_XYZ)))

        home = (start.x if math.isnan(home_x) else home_x,
                start.y if math.isnan(home_y) else home_y,
                start.theta if math.isnan(home_theta) else wrap_to_pi(home_theta))
        self.judge = (PatrolJudge([t.id for t in self.tags], home, self.get_logger().info)
                      if judge_enabled and self.tags else None)

        # --- state
        self.true_pose = Pose2D(start.x, start.y, start.theta)
        self.v = 0.0          # true body velocities
        self.w = 0.0
        self.odom_pose = Pose2D()     # wheel odometry, odom frame (starts at 0)
        self.gyro_pose = Pose2D()     # gyrodometry,    odom frame (starts at 0)
        self.v_meas = 0.0
        self.w_meas_wheel = 0.0
        self.w_meas_gyro = 0.0
        self.cmd = Twist()
        self.cmd_time = None
        self.colliding = False
        self.last_collision_log = -1e9

        now = self.now_s()
        self.last_step = now
        self.last_odom_pub = now
        self.next_scan_end = now + 1.0 / self.scan_rate
        self.last_path_pub = now
        self.last_err_pub = now
        self.last_err_log = now
        self.history = deque()        # (t, x, y, theta) true poses for scan timing
        self.history.append((now, start.x, start.y, start.theta))

        # --- ROS interfaces
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.gyrodom_pub = self.create_publisher(Odometry, '/gyrodom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.gt_pub = self.create_publisher(Odometry, '/sim/ground_truth', 10)
        self.gt_path_pub = self.create_publisher(Path, '/sim/ground_truth_path', 10)
        self.err_pub = self.create_publisher(Vector3, '/sim/pose_error', 10)
        self.det_pub = self.create_publisher(AprilTagDetectionArray, '/detections', 10)
        self.judge_pub = self.create_publisher(String, '/sim/judge', 10)
        self.fork_pub = self.create_publisher(Float32, '/fork/height', 10)
        self.crates_pub = self.create_publisher(MarkerArray, '/sim/crates', 10)
        self.create_subscription(Float32, '/fork/target_height', self.on_fork_target, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.world_pub = self.create_publisher(OccupancyGrid, '/sim/world_map', latched)
        self.tags_pub = self.create_publisher(MarkerArray, '/sim/tags', latched)

        self.tf_pub = TransformBroadcaster(self)
        self.static_tf_pub = StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.gt_path = Path()
        self.gt_path.header.frame_id = 'sim_world'

        self.publish_static_tfs(start, publish_static_tf)
        self.publish_world_map()
        self.publish_tag_markers()

        c = self.world.clearance(start.x, start.y)
        if c < self.robot_radius:
            self.get_logger().warn(
                f'Start pose ({start.x:.2f}, {start.y:.2f}) is {c:.3f} m from a wall, '
                f'inside the robot radius ({self.robot_radius} m)')

        self.create_timer(1.0 / self.physics_rate, self.step)
        self.create_timer(1.0 / self.camera_rate, self.camera_step)
        self.create_timer(0.05, self.publish_fork)
        if self.crates is not None:
            self.create_timer(0.2, self.publish_crates)
        if self.tags:
            self.get_logger().info(
                f'AprilTags from {tags_yaml}: ids {[t.id for t in self.tags]}'
                + (f'; judge home ({home[0]:.2f}, {home[1]:.2f}, {math.degrees(home[2]):.0f} deg)'
                   if self.judge else ''))
        self.get_logger().info(
            f'MBot sim: world {world_yaml} ({self.world.width}x{self.world.height} @ '
            f'{self.world.resolution} m), start ({start.x:.2f}, {start.y:.2f}, '
            f'{math.degrees(start.theta):.0f} deg), slam_mode={self.slam_mode}')

    # ------------------------------------------------------------------ helpers
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def stamp(t):
        sec = int(math.floor(t))
        return TimeMsg(sec=sec, nanosec=min(int((t - sec) * 1e9), 999_999_999))

    def make_tf(self, parent, child, t, x, y, z, qx, qy, qz, qw):
        tf = TransformStamped()
        tf.header.stamp = self.stamp(t)
        tf.header.frame_id = parent
        tf.child_frame_id = child
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = z
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        return tf

    def make_tf2d(self, parent, child, t, pose):
        return self.make_tf(parent, child, t, pose.x, pose.y, 0.0,
                            0.0, 0.0, math.sin(pose.theta / 2), math.cos(pose.theta / 2))

    def publish_static_tfs(self, start, robot_frames):
        t = self.now_s()
        tfs = []
        if robot_frames:
            tfs.append(self.make_tf('base_footprint', 'base_link', t, 0.0, 0.0, self.BASE_LINK_Z,
                                    0.0, 0.0, 0.0, 1.0))
            tfs.append(self.make_tf('base_link', 'lidar_link', t, 0.0, 0.0, self.LIDAR_Z,
                                    *quat_from_rpy(0.0, 0.0, self.LIDAR_YAW_URDF)))
            tfs.append(self.make_tf('base_link', 'camera', t, *self.CAMERA_XYZ,
                                    *quat_from_rpy(*self.CAMERA_RPY)))

        # map -> sim_world
        if self.slam_mode:
            # map frame = start pose; sim_world expressed in it = inverse(start)
            c, s = math.cos(start.theta), math.sin(start.theta)
            inv = Pose2D(-(c * start.x + s * start.y), -(-s * start.x + c * start.y), -start.theta)
        else:
            inv = Pose2D()
        tfs.append(self.make_tf2d('map', 'sim_world', t, inv))
        self.static_tf_pub.sendTransform(tfs)

    def publish_world_map(self):
        msg = OccupancyGrid()
        msg.header.frame_id = 'sim_world'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.world.resolution
        msg.info.width = self.world.width
        msg.info.height = self.world.height
        msg.info.origin.position.x = self.world.origin_x
        msg.info.origin.position.y = self.world.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = self.world.occupancy_data().tolist()
        self.world_pub.publish(msg)

    def publish_tag_markers(self):
        """True tag positions (arrow = facing direction) for RViz, frame sim_world."""
        arr = MarkerArray()
        for k, tag in enumerate(self.tags):
            arrow = Marker()
            arrow.header.frame_id = 'sim_world'
            arrow.ns, arrow.id, arrow.type = 'tags', 2 * k, Marker.ARROW
            arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = tag.x, tag.y, tag.z
            arrow.pose.orientation.z = math.sin(tag.yaw / 2)
            arrow.pose.orientation.w = math.cos(tag.yaw / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.15, 0.03, 0.03
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.2, 0.8, 1.0
            text = Marker()
            text.header.frame_id = 'sim_world'
            text.ns, text.id, text.type = 'tags', 2 * k + 1, Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y, text.pose.position.z = tag.x, tag.y, 0.25
            text.pose.orientation.w = 1.0
            text.scale.z = 0.12
            text.color.r, text.color.g, text.color.b, text.color.a = 1.0, 0.2, 0.8, 1.0
            text.text = f'tag {tag.id}'
            arr.markers += [arrow, text]
        if arr.markers:
            self.tags_pub.publish(arr)

    # ------------------------------------------------------------------ callbacks
    def on_fork_target(self, msg: Float32):
        self.fork_target = float(np.clip(msg.data, 0.0, self.fork_max))

    def publish_fork(self):
        self.fork_pub.publish(Float32(data=float(self.fork_h)))

    def step_fork(self, dt):
        if self.fork_h == self.fork_target:
            return
        h_old = self.fork_h
        step = self.fork_speed * dt
        self.fork_h = (min(self.fork_target, h_old + step) if self.fork_target > h_old
                       else max(self.fork_target, h_old - step))
        if self.crates is not None:
            tp = self.true_pose
            for e in self.crates.fork_moved((tp.x, tp.y, tp.theta), h_old, self.fork_h):
                self.get_logger().info(e)

    def on_cmd_vel(self, msg: Twist):
        self.cmd = msg
        self.cmd_time = self.now_s()

    def step(self):
        now = self.now_s()
        dt = now - self.last_step
        self.last_step = now
        if dt <= 0.0:
            return
        dt = min(dt, 0.05)   # don't take giant steps after a stall

        self.step_motors(dt, now)
        self.step_pose(dt)
        self.step_fork(dt)
        self.step_odometry(dt)

        self.history.append((now, self.true_pose.x, self.true_pose.y, self.true_pose.theta))
        while len(self.history) > 2 and now - self.history[0][0] > 1.0:
            self.history.popleft()

        # TF every step (like the firmware): odom -> base_footprint from gyrodom,
        # plus the ground-truth pose for visualization / scoring.
        self.tf_pub.sendTransform([
            self.make_tf2d('odom', 'base_footprint', now, self.gyro_pose),
            self.make_tf2d('sim_world', 'sim_ground_truth', now, self.true_pose),
        ])

        if now - self.last_odom_pub >= 1.0 / self.odom_rate:
            self.last_odom_pub = now
            self.publish_odometry(now)

        if now >= self.next_scan_end:
            self.publish_scan(now)
            self.next_scan_end += 1.0 / self.scan_rate
            if self.next_scan_end < now:          # fell behind: resync
                self.next_scan_end = now + 1.0 / self.scan_rate

        if now - self.last_err_pub >= 0.5:
            self.last_err_pub = now
            self.publish_pose_error()

    def step_motors(self, dt, now):
        if self.cmd_time is None or now - self.cmd_time > self.cmd_timeout:
            v_cmd, w_cmd = 0.0, 0.0
        else:
            v_cmd = float(np.clip(self.cmd.linear.x, -self.max_lin_vel, self.max_lin_vel))
            w_cmd = float(np.clip(self.cmd.angular.z, -self.max_ang_vel, self.max_ang_vel))

        dv = (v_cmd - self.v) * min(1.0, dt / self.tau_lin)
        dw = (w_cmd - self.w) * min(1.0, dt / self.tau_ang)
        self.v += float(np.clip(dv, -self.max_lin_accel * dt, self.max_lin_accel * dt))
        self.w += float(np.clip(dw, -self.max_ang_accel * dt, self.max_ang_accel * dt))

    def step_pose(self, dt):
        nxt = Pose2D(self.true_pose.x, self.true_pose.y, self.true_pose.theta)
        nxt.integrate(self.v, self.w, dt)

        c_new = self.world.clearance(nxt.x, nxt.y)
        c_old = self.world.clearance(self.true_pose.x, self.true_pose.y)
        # Blocked if the move ends inside the robot radius AND doesn't move away
        # from the wall (so a robot that touched a wall can still back off).
        blocked = c_new < self.robot_radius and c_new < c_old
        crate_block = None
        if not blocked and self.crates is not None:
            cur = self.true_pose
            crate_block = self.crates.move_blocked((cur.x, cur.y, cur.theta), (nxt.x, nxt.y, nxt.theta),
                                                   self.fork_h, self.world)
        if crate_block is not None:
            # Fork / crate contact: nothing moves (not even turning); the wheels slip.
            now = self.now_s()
            if not self.colliding and now - self.last_collision_log > 2.0:
                self.last_collision_log = now
                self.get_logger().warn(
                    f'COLLISION at ({self.true_pose.x:.2f}, {self.true_pose.y:.2f}): {crate_block}')
            self.colliding = True
        elif blocked:
            # The body stops; the wheels keep turning (slip), so odometry still counts.
            self.true_pose.theta = nxt.theta
            now = self.now_s()
            if not self.colliding and now - self.last_collision_log > 2.0:
                self.last_collision_log = now
                self.get_logger().warn(
                    f'COLLISION at ({self.true_pose.x:.2f}, {self.true_pose.y:.2f}) '
                    f'(clearance {c_new:.3f} m < robot radius {self.robot_radius} m)')
            self.colliding = True
        else:
            self.true_pose = nxt
            self.colliding = False
        if self.crates is not None:
            tp = self.true_pose
            self.crates.update_carried_pose(tp.x, tp.y, tp.theta)

    def step_odometry(self, dt):
        moving = abs(self.v) > 1e-3 or abs(self.w) > 1e-3
        if moving:
            v_meas = self.v * (1.0 + self.odom_lin_scale_err) + self.rng.normal(0.0, self.odom_lin_noise)
            w_wheel = self.w * (1.0 + self.odom_ang_scale_err) + self.rng.normal(0.0, self.odom_ang_noise)
            w_gyro = self.w + self.gyro_bias + self.rng.normal(0.0, self.gyro_noise)
        else:
            v_meas = w_wheel = w_gyro = 0.0

        self.odom_pose.integrate(v_meas, w_wheel, dt)
        self.gyro_pose.integrate(v_meas, w_gyro, dt)
        self.v_meas, self.w_meas_wheel, self.w_meas_gyro = v_meas, w_wheel, w_gyro

    # ------------------------------------------------------------------ camera / tags
    def camera_step(self):
        """Simulated apriltag_ros: /detections every frame + TF camera -> tag<family>:<id>."""
        now = self.now_s()
        stamp = self.stamp(now)
        tp = self.true_pose
        T_world_base = make_tf(rot_z(tp.theta), np.array([tp.x, tp.y, 0.0]))
        T_world_cam = T_world_base @ self.T_base_cam

        msg = AprilTagDetectionArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera'
        tfs = []
        visible = {}
        tags = self.tags + (self.crates.camera_tags() if self.crates is not None else [])
        cam_xyz = T_world_cam[:3, 3]
        for tag in tags:
            seen = self.camera.visible(tag, T_world_cam, self.world)
            if seen is None:
                continue
            T_cam_tag, dist = seen
            if getattr(tag, 'crate', None) is not None:
                h = tag.size / 2
                corners = [(tag.T_world_tag @ np.array([cx, cy, 0.0, 1.0]))[:3]
                           for cx, cy in ((-h, -h), (h, -h), (h, h), (-h, h))]
                if self.crates.occluded(cam_xyz, tag, corners):
                    continue
            visible[tag.id] = dist
            if self.rng.random() > self.tag_detect_prob:
                continue          # missed this frame

            # Pose noise: small random rotation + translation
            axis = self.rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            ang = self.rng.normal(0.0, self.tag_rot_noise)
            K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            R_noise = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)
            T = T_cam_tag.copy()
            T[:3, :3] = T[:3, :3] @ R_noise
            pos_sigma = (max(0.001, self.tag_pos_noise * dist) if self.tag_noise_scales
                         else self.tag_pos_noise)
            T[:3, 3] += self.rng.normal(0.0, pos_sigma, 3)

            det = AprilTagDetection()
            det.family = self.tag_family
            det.id = tag.id
            det.hamming = 0
            det.goodness = 0.0
            det.decision_margin = 50.0
            centre, corners = self.camera.pixels(tag, T)
            det.centre.x, det.centre.y = centre
            for k, (u, v) in enumerate(corners):
                det.corners[k].x, det.corners[k].y = u, v
            msg.detections.append(det)

            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'camera'
            tf.child_frame_id = f'{self.tag_family}:{tag.id}'
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = \
                (float(c) for c in T[:3, 3])
            q = quat_from_rot(T[:3, :3])
            tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, \
                tf.transform.rotation.w = (float(c) for c in q)
            tfs.append(tf)

        self.det_pub.publish(msg)
        if tfs:
            self.tf_pub.sendTransform(tfs)

        if self.judge is not None:
            self.judge.update(now, tp.x, tp.y, tp.theta, self.v, self.w, visible)
            self.judge_pub.publish(String(data=self.judge.status()))
        elif self.crates is not None:
            self.judge_pub.publish(String(data=self.crates.status()))

    # ------------------------------------------------------------------ publishers
    def odom_msg(self, t, pose, v, w):
        msg = Odometry()
        msg.header.stamp = self.stamp(t)
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.orientation.z = math.sin(pose.theta / 2)
        msg.pose.pose.orientation.w = math.cos(pose.theta / 2)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        return msg

    def publish_odometry(self, t):
        self.odom_pub.publish(self.odom_msg(t, self.odom_pose, self.v_meas, self.w_meas_wheel))
        self.gyrodom_pub.publish(self.odom_msg(t, self.gyro_pose, self.v_meas, self.w_meas_gyro))

        gt = self.odom_msg(t, self.true_pose, self.v, self.w)
        gt.header.frame_id = 'sim_world'
        gt.child_frame_id = 'sim_ground_truth'
        self.gt_pub.publish(gt)

        if t - self.last_path_pub >= 0.2:
            self.last_path_pub = t
            ps = PoseStamped()
            ps.header = gt.header
            ps.pose = gt.pose.pose
            self.gt_path.header.stamp = gt.header.stamp
            self.gt_path.poses.append(ps)
            if len(self.gt_path.poses) > 5000:
                self.gt_path.poses = self.gt_path.poses[-5000:]
            self.gt_path_pub.publish(self.gt_path)

    def publish_scan(self, t_end):
        n = self.num_rays
        scan_time = 1.0 / self.scan_rate
        t_start = t_end - scan_time

        # Ray i is measured at t_end - (i / (n-1)) * scan_time: ray 0 last, ray n-1
        # first. This matches the deskew convention in mbot_slam's MovingLaserScan.
        frac = np.arange(n) / (n - 1)
        t_ray = t_end - frac * scan_time
        hist = np.array(self.history)
        th_unwrapped = np.unwrap(hist[:, 3])
        x = np.interp(t_ray, hist[:, 0], hist[:, 1])
        y = np.interp(t_ray, hist[:, 0], hist[:, 2])
        th = np.interp(t_ray, hist[:, 0], th_unwrapped)

        angle_min, angle_max = -math.pi, math.pi
        inc = (angle_max - angle_min) / (n - 1)
        beam = angle_min + np.arange(n) * inc
        # Lidar is mounted backwards: lidar_link yaw = base yaw + pi
        ranges = self.world.raycast(x, y, th + math.pi + beam, self.range_max)
        if self.crates is not None:
            for box in self.crates.lidar_boxes():
                ranges = np.minimum(ranges, ray_box(x, y, th + math.pi + beam, *box))
            ranges[self.crates.lidar_blocked(math.pi + beam, self.fork_h)] = np.inf

        valid = np.isfinite(ranges)
        ranges[valid] += self.rng.normal(0.0, self.range_noise, int(valid.sum()))
        ranges[self.rng.random(n) < self.dropout_prob] = np.inf
        ranges[(ranges < self.range_min) | (ranges > self.range_max)] = np.inf

        msg = LaserScan()
        msg.header.stamp = self.stamp(t_start)
        msg.header.frame_id = 'lidar_link'
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = inc
        msg.time_increment = scan_time / (n - 1)
        msg.scan_time = scan_time
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges.astype(np.float32).tolist()
        msg.intensities = np.where(np.isfinite(ranges), 47.0, 0.0).astype(np.float32).tolist()
        self.scan_pub.publish(msg)

    def publish_crates(self):
        """True crates for RViz (frame sim_world): a cube per crate + a label."""
        arr = MarkerArray()
        for k, c in enumerate(self.crates.crates):
            m = Marker()
            m.header.frame_id = 'sim_world'
            m.ns, m.id, m.type = 'crates', 2 * k, Marker.CUBE
            m.pose.position.x, m.pose.position.y = c.x, c.y
            m.pose.position.z = c.z + CRATE_HEIGHT / 2
            m.pose.orientation.z, m.pose.orientation.w = math.sin(c.yaw / 2), math.cos(c.yaw / 2)
            m.scale.x = m.scale.y = c.size
            m.scale.z = CRATE_HEIGHT
            m.color.r, m.color.g, m.color.b = ((0.9, 0.15, 0.15) if c.color == 'red'
                                               else (0.15, 0.8, 0.2))
            m.color.a = 0.8
            t = Marker()
            t.header.frame_id = 'sim_world'
            t.ns, t.id, t.type = 'crates', 2 * k + 1, Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y = c.x, c.y
            t.pose.position.z = c.z + CRATE_HEIGHT + 0.08
            t.pose.orientation.w = 1.0
            t.scale.z = 0.08
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f'{c.name} ({c.odd_id}/{c.even_id})' + ('' if c.state == 'ground' else f' {c.state}')
            arr.markers += [m, t]
        self.crates_pub.publish(arr)

    def publish_pose_error(self):
        """Estimated pose (map -> base_footprint) minus true pose (map -> sim_ground_truth)."""
        try:
            est = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            gt = self.tf_buffer.lookup_transform('map', 'sim_ground_truth', Time())
        except TransformException:
            return   # no localization / SLAM running yet
        ex = est.transform.translation.x - gt.transform.translation.x
        ey = est.transform.translation.y - gt.transform.translation.y
        eth = wrap_to_pi(yaw_from_quat(est.transform.rotation) - yaw_from_quat(gt.transform.rotation))
        self.err_pub.publish(Vector3(x=ex, y=ey, z=math.degrees(eth)))

        now = self.now_s()
        if now - self.last_err_log >= 5.0:
            self.last_err_log = now
            self.get_logger().info(
                f'Pose error (estimate - truth): dx {ex*100:+.1f} cm, dy {ey*100:+.1f} cm, '
                f'dtheta {math.degrees(eth):+.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = MBotSim()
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
