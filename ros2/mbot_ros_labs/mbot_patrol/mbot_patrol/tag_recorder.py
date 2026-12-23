#!/usr/bin/env python3
"""Level 1 AprilTag recorder.

Runs alongside mapping (exploration + slam_node). Every AprilTag detection is turned
into a pose in the map frame through TF (map -> odom -> base -> camera -> tag), and
the recorder keeps a robust estimate per tag. The estimates are written to a YAML
file (see tag_file.py), rewritten about once a second, so the file is always valid
whenever you stop the node.

Inputs:   /detections   apriltag_msgs/AprilTagDetectionArray
          TF map -> <family>:<id>, camera -> <family>:<id>  (at the detection stamp)
          /gyrodom      nav_msgs/Odometry (turn rate, to skip blurry / badly-synced frames)
Outputs:  <output_file> (YAML)
          /recorded_tags  visualization_msgs/MarkerArray (map frame)

Parameters:
  output_file         path of the tag file to write (default: tags.yaml in the cwd)
  map_frame           'map'
  camera_frame        'camera'
  max_range           ignore detections farther than this from the camera (m)        [2.5]
  precise_range       detections within this are 'precise'; when a tag has >= 3 of   [1.0]
                      them, only those are used for its estimate. Otherwise the tag
                      is still recorded from far detections (precise: false), good
                      enough to know it exists and roughly where. Level 2 refines it
                      on approach anyway.
  max_turn_rate       ignore detections while turning faster than this (rad/s)       [0.6]
  max_incidence_deg   ignore tags seen more than this far off their normal (deg)     [60]
  min_observations    a tag is written once it has this many accepted detections     [3]
  max_observations    keep the most recent N per tag                                 [400]
  load_existing       start from the tags already in output_file                      [false]
  merge_nested        record the inner tag 10*N as tag N (same centre and facing), so [true]
                      a nested pair is one tag in the file and in tag_sweep's count
  crate_mode          tags are on crates: tags 2p-1 / 2p (and 10x) are the faces of     [false]
                      one crate. Writes one entry per crate (key = odd ID) with the
                      crate centre (cx, cy), orientation and best-seen face (x, y, yaw)
  crate_size          crate edge (m)                                                  [0.10]
  crate_grow          crate mode: margin (m) added around crates in /map_nav           [0.03]

Crate mode also publishes /map_nav (latched): the SLAM /map with the crates recorded so
far painted in. The lidar does not see crates, so Level 1 plans on /map_nav.
"""
import math
import os
from collections import defaultdict, deque

import numpy as np
import yaml
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from apriltag_msgs.msg import AprilTagDetectionArray
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from mbot_patrol.tag_file import (TAG_OFFSET, crate_axis, crate_cells, crate_faces, load_tags,
                                  odd_face_yaw, save_tags, tag_key)


def rot_from_quat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class TagRecorder(Node):
    PENDING_TIMEOUT = 2.0   # s: give up on a detection whose TF never became available

    def __init__(self):
        super().__init__('tag_recorder')
        p = self.declare_parameter
        self.output_file = os.path.abspath(os.path.expanduser(p('output_file', 'tags.yaml').value))
        self.map_frame = p('map_frame', 'map').value
        self.camera_frame = p('camera_frame', 'camera').value
        self.max_range = p('max_range', 2.5).value
        self.precise_range = p('precise_range', 1.0).value
        self.max_turn_rate = p('max_turn_rate', 0.6).value
        self.max_incidence = math.radians(p('max_incidence_deg', 60.0).value)
        self.min_obs = p('min_observations', 3).value
        max_obs = p('max_observations', 400).value
        load_existing = p('load_existing', False).value
        self.merge_nested = p('merge_nested', True).value
        self.crate_mode = p('crate_mode', False).value
        self.crate_size = p('crate_size', 0.10).value
        self.crate_grow = p('crate_grow', 0.03).value
        self.map_msg = None
        self.map_dirty = False

        self.family = 'tagCustom48h12'
        self.obs = defaultdict(lambda: deque(maxlen=max_obs))   # id -> deque of (x, y, z, yaw, dist[, odd])
        self.seeded = {}                                          # id -> dict from an existing file
        self.announced = set()
        self.pending = deque()        # (stamp_msg, receive_time, turn_rate, [(family, id), ...])
        self.turn_rate = 0.0
        self.dirty = False
        self.rejected = defaultdict(int)

        if load_existing and os.path.exists(self.output_file):
            self.family, self.seeded = load_tags(self.output_file, self.merge_nested)
            self.announced |= set(self.seeded)
            self.get_logger().info(f'Loaded {len(self.seeded)} tags from {self.output_file}')

        self.tf_buffer = Buffer(cache_time=Duration(seconds=20.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections, 10)
        self.create_subscription(Odometry, '/gyrodom', self.on_odom, qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(MarkerArray, '/recorded_tags', 10)
        # Same content as the file (YAML), for other nodes (e.g. tag_sweep's refine step)
        self.list_pub = self.create_publisher(String, '/recorded_tags/list', 10)

        self.create_timer(0.05, self.process_pending)
        self.create_timer(1.0, self.write_and_publish)
        if self.crate_mode:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.map_nav_pub = self.create_publisher(OccupancyGrid, '/map_nav', latched)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
            self.create_timer(0.5, self.publish_map_nav)
        self.create_timer(10.0, self.log_summary)
        self.get_logger().info(f'Recording AprilTags to {self.output_file}'
                               + (' (crate mode: one entry per crate)' if self.crate_mode else ''))

    # ------------------------------------------------------------------ input
    def on_map(self, msg):
        self.map_msg = msg
        self.map_dirty = True

    def publish_map_nav(self):
        """Crate mode: /map with the crates recorded so far painted in."""
        if self.map_msg is None or not self.map_dirty:
            return
        info = self.map_msg.info
        grid = np.array(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width)
        for t in self.current_tags().values():
            if t.get('crate'):
                grid[crate_cells(info, grid.shape, t['cx'], t['cy'], t['crate_yaw_deg'],
                                 t.get('crate_size', self.crate_size), self.crate_grow)] = 100
        out = OccupancyGrid()
        out.header, out.info = self.map_msg.header, info
        out.data = grid.ravel().tolist()
        self.map_nav_pub.publish(out)
        self.map_dirty = False

    def on_odom(self, msg):
        self.turn_rate = msg.twist.twist.angular.z

    def on_detections(self, msg):
        if not msg.detections:
            return
        ids = [(d.family or self.family, d.id) for d in msg.detections]
        self.pending.append((msg.header.stamp, self.get_clock().now(), self.turn_rate, ids))

    # ------------------------------------------------------------------ processing
    def process_pending(self):
        now = self.get_clock().now()
        keep = deque()
        while self.pending:
            stamp_msg, received, turn_rate, ids = self.pending.popleft()
            stamp = Time.from_msg(stamp_msg)
            remaining = []
            for family, tid in ids:
                frame = f'{family}:{tid}'
                if not self.tf_buffer.can_transform(self.map_frame, frame, stamp):
                    remaining.append((family, tid))
                    continue
                self.add_observation(family, tid, frame, stamp, turn_rate)
            if remaining:
                if (now - received).nanoseconds * 1e-9 < self.PENDING_TIMEOUT:
                    keep.append((stamp_msg, received, turn_rate, remaining))
                else:
                    self.rejected['no_tf'] += len(remaining)
        self.pending = keep

    def add_observation(self, family, tid, frame, stamp, turn_rate):
        try:
            map_tag = self.tf_buffer.lookup_transform(self.map_frame, frame, stamp)
            cam_tag = self.tf_buffer.lookup_transform(self.camera_frame, frame, stamp)
        except TransformException:
            self.rejected['no_tf'] += 1
            return

        if abs(turn_rate) > self.max_turn_rate:
            self.rejected['turning'] += 1
            return
        t_ct = cam_tag.transform.translation
        dist = math.sqrt(t_ct.x ** 2 + t_ct.y ** 2 + t_ct.z ** 2)
        if dist > self.max_range:
            self.rejected['too_far'] += 1
            return
        # Incidence: the tag's z axis (out of the face) vs the direction to the camera
        R_ct = rot_from_quat(cam_tag.transform.rotation)
        to_cam = -np.array([t_ct.x, t_ct.y, t_ct.z]) / max(dist, 1e-9)
        if float(np.dot(R_ct[:, 2], to_cam)) < math.cos(self.max_incidence):
            self.rejected['oblique'] += 1
            return

        t = map_tag.transform.translation
        normal = rot_from_quat(map_tag.transform.rotation)[:, 2]   # tag z axis = facing direction
        yaw = math.atan2(normal[1], normal[0])
        self.family = family
        key = tag_key(tid, self.merge_nested, self.crate_mode)
        if self.crate_mode:
            # Store the crate centre: half a crate behind the tag, along its normal
            d = self.crate_size / 2 + TAG_OFFSET
            odd = float(tag_key(tid, self.merge_nested) % 2 == 1)    # which tag of the pair
            self.obs[key].append((t.x - d * math.cos(yaw), t.y - d * math.sin(yaw), t.z, yaw, dist, odd))
        else:
            self.obs[key].append((t.x, t.y, t.z, yaw, dist))
        self.dirty = True
        self.map_dirty = True          # crate mode: repaint /map_nav

    def estimate(self, tid):
        a = np.array(self.obs[tid])
        close = a[a[:, 4] <= self.precise_range]
        precise = len(close) >= 3
        if precise:
            a = close            # close-up detections only: far ones are noisier
        x, y, z = (float(np.median(a[:, k])) for k in range(3))
        spread = float(np.median(np.hypot(a[:, 0] - x, a[:, 1] - y)))
        closest = float(np.min(np.array(self.obs[tid])[:, 4]))
        if self.crate_mode:
            # (x, y) is the crate centre. Report the most-seen face as the tag pose, so
            # tag_sweep's refine step and the markers still get a real tag to look at.
            axis = crate_axis(np.degrees(a[:, 3]))
            k = np.round((np.degrees(a[:, 3]) - axis) / 90.0).astype(int) % 4
            best = int(np.bincount(k, minlength=4).argmax())
            fx, fy, fyaw = crate_faces(x, y, axis, self.crate_size)[best]
            # Which pair of faces has the odd tag (all sightings: far ones still tell the face)
            allobs = np.array(self.obs[tid])
            odd_yaw = odd_face_yaw(axis, np.degrees(allobs[:, 3]), allobs[:, 5] > 0.5)
            return {'id': int(tid), 'x': fx, 'y': fy, 'z': z, 'yaw_deg': fyaw,
                    'crate': True, 'cx': x, 'cy': y, 'crate_yaw_deg': axis,
                    'odd_yaw_deg': odd_yaw,
                    'crate_size': self.crate_size, 'ids': [int(tid), int(tid) + 1],
                    'n': int(len(a)), 'spread_m': spread, 'precise': bool(precise),
                    'closest_m': closest}
        yaw = math.atan2(float(np.mean(np.sin(a[:, 3]))), float(np.mean(np.cos(a[:, 3]))))
        return {'id': int(tid), 'x': x, 'y': y, 'z': z, 'yaw_deg': math.degrees(yaw),
                'n': int(len(a)), 'spread_m': spread, 'precise': bool(precise),
                'closest_m': closest}

    def current_tags(self):
        tags = {tid: dict(t) for tid, t in self.seeded.items()}
        for tid, obs in self.obs.items():
            if len(obs) >= self.min_obs:
                tags[tid] = self.estimate(tid)
        return tags

    # ------------------------------------------------------------------ output
    def write_and_publish(self):
        tags = self.current_tags()
        for tid in sorted(set(tags) - self.announced):
            t = tags[tid]
            self.announced.add(tid)
            if t.get('crate'):
                self.get_logger().info(f'New crate {tid}/{tid + 1}: centre ({t["cx"]:.2f}, {t["cy"]:.2f}) m, '
                                       f'turned {t["crate_yaw_deg"]:.0f} deg ({t["n"]} detections)')
            else:
                self.get_logger().info(f'New tag {tid}: ({t["x"]:.2f}, {t["y"]:.2f}) m, '
                                       f'facing {t["yaw_deg"]:.0f} deg ({t.get("n", "?")} detections)')
        if self.dirty and tags:
            save_tags(self.output_file, list(tags.values()), family=self.family, frame=self.map_frame)
            self.dirty = False
        self.publish_markers(tags)
        self.list_pub.publish(String(data=yaml.safe_dump(
            {'frame': self.map_frame, 'family': self.family,
             'tags': [tags[k] for k in sorted(tags)]}, sort_keys=False)))

    def publish_markers(self, tags):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for k, (tid, t) in enumerate(sorted(tags.items())):
            yaw = math.radians(t['yaw_deg'])
            arrow = Marker()
            arrow.header.frame_id, arrow.header.stamp = self.map_frame, stamp
            arrow.ns, arrow.id, arrow.type = 'recorded_tags', 2 * k, Marker.ARROW
            arrow.pose.position.x, arrow.pose.position.y = t['x'], t['y']
            arrow.pose.position.z = t.get('z', 0.06)
            arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.15, 0.03, 0.03
            # green = precise (seen up close), orange = far detections only
            col = (0.1, 0.9, 0.1, 1.0) if t.get('precise', True) else (1.0, 0.6, 0.0, 1.0)
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = col
            text = Marker()
            text.header.frame_id, text.header.stamp = self.map_frame, stamp
            text.ns, text.id, text.type = 'recorded_tags', 2 * k + 1, Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y, text.pose.position.z = t['x'], t['y'], 0.35
            text.pose.orientation.w = 1.0
            text.scale.z = 0.10
            text.color.r, text.color.g, text.color.b, text.color.a = col
            text.text = f'rec crate {tid}/{tid + 1}' if t.get('crate') else f'rec {tid}'
            arr.markers += [arrow, text]
        if arr.markers:
            self.marker_pub.publish(arr)

    def log_summary(self):
        tags = self.current_tags()
        building = {tid: len(o) for tid, o in self.obs.items() if len(o) < self.min_obs}
        parts = [f'{tid}: n={t.get("n", "?")} spread={t.get("spread_m", 0) * 100:.1f}cm'
                 f'{"" if t.get("precise", True) else " (far only)"}'
                 for tid, t in sorted(tags.items())]
        msg = 'Tags: ' + (', '.join(parts) if parts else 'none yet')
        if building:
            msg += f' | still collecting: {building}'
        if self.rejected:
            msg += f' | rejected: {dict(self.rejected)}'
        self.get_logger().info(msg)

    def shutdown(self):
        tags = self.current_tags()
        if tags:
            save_tags(self.output_file, list(tags.values()), family=self.family, frame=self.map_frame)
            self.get_logger().info(f'Saved {len(tags)} tags to {self.output_file}')


def main(args=None):
    rclpy.init(args=args)
    node = TagRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:     # a second Ctrl-C / SIGINT while shutting down
            pass


if __name__ == '__main__':
    main()
