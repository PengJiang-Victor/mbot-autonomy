#!/usr/bin/env python3
"""Lidar mask for the forklift: republishes /scan as /scan_masked with the beams the
fork can block set to inf (no return), so localization ignores them.

  * Rack bars: once the fork is up (height > fork_up), the two rack bars cross the scan
    plane 55-65 mm ahead of the lidar, 37-52 mm to each side: beams at
    |angle| in [rack_min_deg, rack_max_deg] (robot frame) are dropped.
  * Carried crate: above crate_block_height its top passes the scan plane (184 mm) and
    it covers the front: |angle| <= front_half_deg is dropped.

Run localization_node with /scan remapped to /scan_masked (warehouse.launch.py does).

  subscribes  /scan (sensor_msgs/LaserScan), /fork/height (std_msgs/Float32, m)
  publishes   /scan_masked

Parameters:
  lidar_yaw            pi     lidar_link yaw in base_footprint (the lidar is mounted backwards)
  fork_up              0.002  m
  rack_min_deg         26     29 deg from the CAD, minus a margin
  rack_max_deg         47     44 deg from the CAD, plus a margin
  crate_block_height   0.065  m (crate top reaches the scan plane at ~0.072)
  front_half_deg       45     carried crate spans about +-36 deg
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class ScanMask(Node):
    def __init__(self):
        super().__init__('scan_mask')
        p = self.declare_parameter
        self.lidar_yaw = p('lidar_yaw', math.pi).value
        self.fork_up = p('fork_up', 0.002).value
        self.rack = (math.radians(p('rack_min_deg', 26.0).value),
                     math.radians(p('rack_max_deg', 47.0).value))
        self.crate_block = p('crate_block_height', 0.065).value
        self.front_half = math.radians(p('front_half_deg', 45.0).value)
        self.fork_h = 0.0
        self.angles_key = None
        self.base_angles = None
        self.pub = self.create_publisher(LaserScan, '/scan_masked', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/fork/height', self.on_fork, 10)
        self.last_state = None

    def on_fork(self, msg):
        self.fork_h = float(msg.data)

    def on_scan(self, msg):
        n = len(msg.ranges)
        key = (n, msg.angle_min, msg.angle_increment)
        if key != self.angles_key:
            a = msg.angle_min + np.arange(n) * msg.angle_increment + self.lidar_yaw
            self.base_angles = np.abs(np.angle(np.exp(1j * a)))
            self.angles_key = key
        mask = np.zeros(n, dtype=bool)
        rack = self.fork_h > self.fork_up
        crate = self.fork_h > self.crate_block
        if rack:
            mask |= (self.base_angles >= self.rack[0]) & (self.base_angles <= self.rack[1])
        if crate:
            mask |= self.base_angles <= self.front_half
        state = (rack, crate)
        if state != self.last_state:
            self.last_state = state
            self.get_logger().info(f'Fork {self.fork_h * 1000:.0f} mm: masking '
                                   + ('rack sectors' if rack else 'nothing')
                                   + (' + front (carried crate)' if crate else '')
                                   + f' ({int(mask.sum())} of {n} beams)')
        if mask.any():
            r = np.asarray(msg.ranges, dtype=np.float32)
            r[mask] = np.inf
            msg.ranges = r.tolist()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanMask()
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
