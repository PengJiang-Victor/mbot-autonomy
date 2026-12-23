#!/usr/bin/env python3
"""Planning map with the crates painted in, for the mapping run.

The lidar's scan plane (184 mm) is above the crates (117 mm), so SLAM never maps them
and the planner would drive straight into them. This node takes the crates the camera
has found so far (crate_recorder's /crates/list) and paints them into the SLAM map:

  subscribes  /map (nav_msgs/OccupancyGrid), /crates/list (std_msgs/String, YAML)
  publishes   /map_nav  (latched) = map + crates (+ crate_grow), all obstacles grown by
              extra_inflation; run navigation_node with /map remapped to /map_nav

Parameters: extra_inflation 0.03 m, crate_grow 0.02 m (crate poses from far
detections are a few cm off), min_period 1.0 s between republishes.
"""
import math

import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

from mbot_warehouse.common import CRATE_SIZE, nav_grid


class CrateMap(Node):
    def __init__(self):
        super().__init__('crate_map')
        p = self.declare_parameter
        self.extra_inflation = p('extra_inflation', 0.03).value
        self.crate_grow = p('crate_grow', 0.02).value
        self.min_period = p('min_period', 1.0).value
        self.map = None
        self.crates = []
        self.dirty = False
        self.last_pub = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, '/map_nav', latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(String, '/crates/list', self.on_crates, 10)
        self.create_timer(0.2, self.maybe_publish)

    def on_map(self, msg):
        self.map = msg
        self.dirty = True

    def on_crates(self, msg):
        data = yaml.safe_load(msg.data) or {}
        crates = [{'x': float(c['x']), 'y': float(c['y']), 'yaw': float(c['yaw']),
                   'size': CRATE_SIZE} for c in data.get('crates', []) or []]
        key = [(round(c['x'], 2), round(c['y'], 2)) for c in crates]
        if key != [(round(c['x'], 2), round(c['y'], 2)) for c in self.crates]:
            if len(crates) != len(self.crates):
                self.get_logger().info(f'{len(crates)} crates in the planning map')
            self.crates = crates
            self.dirty = True

    def maybe_publish(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.dirty or self.map is None or now - self.last_pub < self.min_period:
            return
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        nav = nav_grid(grid, info, self.crates, self.extra_inflation, crate_grow=self.crate_grow)
        msg = OccupancyGrid()
        msg.header = self.map.header
        msg.info = info
        msg.data = nav.astype(np.int8).ravel().tolist()
        self.pub.publish(msg)
        self.dirty = False
        self.last_pub = now


def main(args=None):
    rclpy.init(args=args)
    node = CrateMap()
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
