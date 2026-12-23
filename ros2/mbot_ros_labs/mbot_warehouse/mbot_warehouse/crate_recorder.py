#!/usr/bin/env python3
"""Event 3 crate recorder: turns AprilTag detections into crate poses.

Run it during the mapping run (SLAM), and optionally during the mission. Every
detection of a crate tag (1-8 big, 10-80 small) is turned into a pose in the map
frame through TF; one tag gives the whole crate:
  centre  = tag position pushed back half a crate along the tag's normal
  axis    = forkable axis: the tag normal for an odd tag, normal + 90 deg for an even one
  pair    = (id + 1) // 2 of the big id
Detections are grouped into crates per pair (two crates per pair, green and red): a
detection joins the crate of its pair whose centre is within assoc_dist, or starts a
new one. Every crate is recorded with color UK (unknown); set the real colors by hand
in the file afterwards.

If the same id appears twice in one camera frame (both crates of a pair in view), that
id is skipped for the frame: apriltag_ros publishes one TF per id, so it is ambiguous.

Inputs:   /detections, TF map -> <family>:<id> and camera -> <family>:<id>, /gyrodom
Outputs:  <output_file> (see common.py), rewritten every second
          /crates (visualization_msgs/MarkerArray, map frame), /crates/list (String, YAML)

Parameters:
  output_file        crates.yaml
  max_range          1.5   m, camera -> tag
  precise_range      0.8   m; a crate with >= 3 detections this close uses only those
  max_turn_rate      0.6   rad/s
  max_incidence_deg  65
  assoc_dist         0.20  m
  min_observations   3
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
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from mbot_warehouse.common import (CRATE_SIZE, CRATE_HEIGHT, axis_mod_pi, crate_from_tag,
                                   save_crates, tag_info)


def rot_from_quat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class CrateTrack:
    def __init__(self, pair, max_obs):
        self.pair = pair
        self.obs = deque(maxlen=max_obs)     # (cx, cy, axis, dist, tag id)
        self.x = self.y = self.axis = None

    def add(self, cx, cy, axis, dist, tid, precise_range):
        self.obs.append((cx, cy, axis, dist, tid))
        self.update(precise_range)

    def update(self, precise_range=0.8):
        a = np.array([o[:4] for o in self.obs])
        close = a[a[:, 3] <= precise_range]
        self.precise = len(close) >= 3
        if self.precise:
            a = close
        self.x, self.y = float(np.median(a[:, 0])), float(np.median(a[:, 1]))
        # axis is only defined mod 180 deg: average the doubled angle
        self.axis = axis_mod_pi(0.5 * math.atan2(float(np.mean(np.sin(2 * a[:, 2]))),
                                                 float(np.mean(np.cos(2 * a[:, 2])))))
        self.spread = float(np.median(np.hypot(a[:, 0] - self.x, a[:, 1] - self.y)))


class CrateRecorder(Node):
    PENDING_TIMEOUT = 2.0

    def __init__(self):
        super().__init__('crate_recorder')
        p = self.declare_parameter
        self.output_file = os.path.abspath(os.path.expanduser(p('output_file', 'crates.yaml').value))
        self.map_frame = p('map_frame', 'map').value
        self.camera_frame = p('camera_frame', 'camera').value
        self.max_range = p('max_range', 1.5).value
        self.precise_range = p('precise_range', 0.8).value
        self.max_turn_rate = p('max_turn_rate', 0.6).value
        self.max_incidence = math.radians(p('max_incidence_deg', 65.0).value)
        self.assoc_dist = p('assoc_dist', 0.20).value
        self.min_obs = p('min_observations', 3).value
        self.max_obs = p('max_observations', 300).value
        self.family = 'tagCustom48h12'

        self.tracks = []
        self.pending = deque()
        self.turn_rate = 0.0
        self.dirty = False
        self.announced = set()
        self.rejected = defaultdict(int)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=20.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections, 10)
        self.create_subscription(Odometry, '/gyrodom', self.on_odom, qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(MarkerArray, '/crates', 10)
        self.list_pub = self.create_publisher(String, '/crates/list', 10)
        self.create_timer(0.05, self.process_pending)
        self.create_timer(1.0, self.write_and_publish)
        self.create_timer(10.0, self.log_summary)
        self.get_logger().info(f'Recording crates to {self.output_file} (color UK)')

    def on_odom(self, msg):
        self.turn_rate = msg.twist.twist.angular.z

    def on_detections(self, msg):
        ids = [d.id for d in msg.detections]
        dup = {i for i in ids if ids.count(i) > 1}
        if dup:
            self.rejected['duplicate_id'] += len(dup)
        keep = [(d.family or self.family, d.id) for d in msg.detections
                if d.id not in dup and tag_info(d.id) is not None]
        if keep:
            self.pending.append((msg.header.stamp, self.get_clock().now(), self.turn_rate, keep))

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
                self.add_observation(tid, frame, stamp, turn_rate)
            if remaining:
                if (now - received).nanoseconds * 1e-9 < self.PENDING_TIMEOUT:
                    keep.append((stamp_msg, received, turn_rate, remaining))
                else:
                    self.rejected['no_tf'] += len(remaining)
        self.pending = keep

    def add_observation(self, tid, frame, stamp, turn_rate):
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
        R_ct = rot_from_quat(cam_tag.transform.rotation)
        to_cam = -np.array([t_ct.x, t_ct.y, t_ct.z]) / max(dist, 1e-9)
        if float(np.dot(R_ct[:, 2], to_cam)) < math.cos(self.max_incidence):
            self.rejected['oblique'] += 1
            return
        pair, odd, _ = tag_info(tid)
        t = map_tag.transform.translation
        n = rot_from_quat(map_tag.transform.rotation)[:, 2]
        cx, cy, axis = crate_from_tag(t.x, t.y, math.atan2(n[1], n[0]), odd)
        best, best_d = None, self.assoc_dist
        for tr in self.tracks:
            if tr.pair != pair:
                continue
            d = math.hypot(tr.x - cx, tr.y - cy)
            if d < best_d:
                best, best_d = tr, d
        if best is None:
            best = CrateTrack(pair, self.max_obs)
            self.tracks.append(best)
        best.add(cx, cy, axis, dist, tid, self.precise_range)
        self.dirty = True

    def crates(self):
        out = []
        for tr in self.tracks:
            if len(tr.obs) < self.min_obs:
                continue
            out.append({'name': f'UK{tr.pair}', 'pair': tr.pair, 'color': 'UK',
                        'x': tr.x, 'y': tr.y, 'yaw': tr.axis,
                        'observations': len(tr.obs), 'precise': bool(tr.precise), '_track': tr})
        # Two crates per pair: keep the two best-supported ones (named a, b) and mark the
        # rest as extra (a ghost from a bad pose while the robot was stuck). Extras stay in
        # /crates/list (the planner avoids them) but are not written to the crate file.
        groups = defaultdict(list)
        for c in out:
            groups[c['pair']].append(c)
        for group in groups.values():
            group.sort(key=lambda c: -c['observations'])
            for k, c in enumerate(group):
                c['extra'] = k > 1
                c['name'] += 'ab'[k] if k < 2 else f'_extra{k - 1}'
        return out

    def write_and_publish(self):
        crates = self.crates()
        for c in crates:
            key = id(c['_track'])
            if key not in self.announced:
                self.announced.add(key)
                self.get_logger().info(
                    f"New crate {c['name']}: pair {c['pair']} (tags {2 * c['pair'] - 1}/{2 * c['pair']}), "
                    f"{c['color']}, ({c['x']:.2f}, {c['y']:.2f}), forkable axis "
                    f"{math.degrees(c['yaw']):.0f} deg")
        if self.dirty and crates:
            save_crates(self.output_file, [c for c in crates if not c['extra']],
                        self.map_frame)
            self.dirty = False
        self.publish_markers(crates)
        self.list_pub.publish(String(data=yaml.safe_dump(
            {'frame': self.map_frame,
             'crates': [{k: (round(v, 4) if isinstance(v, float) else v) for k, v in c.items()
                         if not k.startswith('_')} for c in crates]}, sort_keys=False)))

    def publish_markers(self, crates):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for k, c in enumerate(crates):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.ns, m.id, m.type = 'crates', 3 * k, Marker.CUBE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = c['x'], c['y'], CRATE_HEIGHT / 2
            m.pose.orientation.z, m.pose.orientation.w = math.sin(c['yaw'] / 2), math.cos(c['yaw'] / 2)
            m.scale.x = m.scale.y = CRATE_SIZE
            m.scale.z = CRATE_HEIGHT
            col = (1.0, 0.8, 0.3)     # color unknown
            m.color.r, m.color.g, m.color.b, m.color.a = (*col, 0.5)
            a = Marker()       # forkable axis
            a.header = m.header
            a.ns, a.id, a.type = 'crates', 3 * k + 1, Marker.LINE_LIST
            a.scale.x = 0.01
            a.color.r = a.color.g = a.color.b = a.color.a = 1.0
            d = CRATE_SIZE * 0.8
            a.points = [Point(x=c['x'] - d * math.cos(c['yaw']), y=c['y'] - d * math.sin(c['yaw']), z=0.02),
                        Point(x=c['x'] + d * math.cos(c['yaw']), y=c['y'] + d * math.sin(c['yaw']), z=0.02)]
            t = Marker()
            t.header = m.header
            t.ns, t.id, t.type = 'crates', 3 * k + 2, Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = c['x'], c['y'], 0.3
            t.pose.orientation.w = 1.0
            t.scale.z = 0.08
            t.color.r, t.color.g, t.color.b, t.color.a = (*col, 1.0)
            t.text = f"{c['name']}" + ('' if c['precise'] else ' (far)')
            if c['extra']:
                m.color.a = 0.15
            arr.markers += [m, a, t]
        if arr.markers:
            self.marker_pub.publish(arr)

    def log_summary(self):
        crates = self.crates()
        parts = [f"{c['name']} ({c['x']:.2f}, {c['y']:.2f}) n={c['observations']}"
                 f"{'' if c['precise'] else ' far'}" for c in sorted(crates, key=lambda c: c['name'])]
        msg = f'Crates ({len(crates)}): ' + (', '.join(parts) if parts else 'none yet')
        extra = [c['name'] for c in crates if c['extra']]
        if extra:
            msg += (f' | WARNING: extra crates (not written; a pair should have two '
                    f'crates): {extra}')
        if self.rejected:
            msg += f' | rejected: {dict(self.rejected)}'
        self.get_logger().info(msg)

    def shutdown(self):
        crates = [c for c in self.crates() if not c['extra']]
        if crates:
            save_crates(self.output_file, crates, self.map_frame)
            self.get_logger().info(f'Saved {len(crates)} crates to {self.output_file}')


def main(args=None):
    rclpy.init(args=args)
    node = CrateRecorder()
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
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
