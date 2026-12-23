#!/usr/bin/env python3
"""Forklift driver: Dynamixel XL330 on the rack and pinion, through mbot_servo_lib.

Runs on the robot (the servo is on the Pi's UART, /dev/ttyAMA0). In the simulator
mbot_sim provides the same two topics instead, so the mission code is the same.

  subscribes  /fork/target_height  std_msgs/Float32   m above fully down (clamped to [0, max_height])
  publishes   /fork/height         std_msgs/Float32   m above fully down (measured), at `rate`
  service     /set_servo_base_height  std_srvs/Trigger  the current position becomes 0 (fully down)
  service     /set_servo_torque       std_srvs/SetBool  false = torque off (move by hand), true = hold

Height <-> servo counts: 16-tooth pinion, 4.712 mm circular pitch (module 1.5), so
75.4 mm of rack per turn = 54.33 counts/mm at 4096 counts/turn. Extended position
mode (multi-turn): the lift needs ~1.7 turns.

ZERO: the multi-turn count is lost when the servo powers up, so by default the zero is
the position at startup: START THE NODE WITH THE FORK FULLY DOWN. Or set zero_count.

Parameters:
  port            '/dev/ttyAMA0'
  servo_id        1
  counts_per_mm   54.33      (4096 / (16 * 4.712))
  direction       1          +1 if increasing counts raise the fork, else -1
  zero_count      -1e9       servo count with the fork fully down; < -1e8 = read at startup
  max_height      0.135      m; measure the real rack travel and set this below it
  speed           200        profile velocity (0.229 rpm units; 200 = ~57 mm/s). XL330: <= 500
  rate            20.0       Hz, /fork/height
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger


class ForkNode(Node):
    def __init__(self):
        super().__init__('fork_node')
        p = self.declare_parameter
        self.port_name = p('port', '/dev/ttyAMA0').value
        self.servo_id = p('servo_id', 1).value
        self.counts_per_m = p('counts_per_mm', 4096.0 / (16 * 4.712)).value * 1000.0
        self.direction = 1 if p('direction', 1).value >= 0 else -1
        zero = p('zero_count', -1e9).value
        self.max_height = p('max_height', 0.135).value
        speed = p('speed', 200).value
        rate = p('rate', 20.0).value

        # Imported here so the package also loads on machines without the servo library
        from mbot_servo_library import initialize_GPIO, GPIOPacketHandler
        from mbot_servo_library.xseries_wrapper import BAUDRATE, PortHandler, Servo, LED_ON
        self._close_gpio = None
        initialize_GPIO()
        from mbot_servo_library import close_GPIO
        self._close_gpio = close_GPIO
        self.port = PortHandler(self.port_name)
        if not self.port.openPort():
            raise RuntimeError(f'Could not open {self.port_name}')
        self.port.setBaudRate(BAUDRATE)
        self.servo = Servo(self.servo_id, self.port, GPIOPacketHandler())
        self.servo.led_switch(LED_ON)
        self.servo.disable_torque()
        self.servo.set_control_mode('extended_position')   # torque must be off to change mode
        self.servo.enable_torque()
        self.servo.set_pos_ctl_speed(speed)

        now = self.servo.get_position()
        self.zero = now if zero < -1e8 else int(zero)
        self.target = self.height_from_counts(now)
        self.get_logger().info(
            f'Fork servo {self.servo_id} on {self.port_name}: count {now}, zero {self.zero} '
            f'({self.counts_per_m / 1000:.2f} counts/mm, direction {self.direction:+d}), '
            f'height now {self.target * 1000:.1f} mm, max {self.max_height * 1000:.0f} mm')

        self.pub = self.create_publisher(Float32, '/fork/height', 10)
        self.create_subscription(Float32, '/fork/target_height', self.on_target, 10)
        self.create_service(Trigger, '/set_servo_base_height', self.on_set_base)
        self.create_service(SetBool, '/set_servo_torque', self.on_set_torque)
        self.torque_on = True
        self.create_timer(1.0 / rate, self.publish_height)

    def counts_from_height(self, h):
        return int(round(self.zero + self.direction * h * self.counts_per_m))

    def height_from_counts(self, c):
        return self.direction * (c - self.zero) / self.counts_per_m

    def on_target(self, msg):
        h = float(msg.data)
        if not math.isfinite(h):
            return
        h = min(max(h, 0.0), self.max_height)
        if not self.torque_on:
            self.get_logger().warn(f'Fork torque is off: ignoring target {h * 1000:.1f} mm '
                                   '(call /set_servo_torque true first)')
            return
        if abs(h - self.target) < 1e-4:
            return
        self.target = h
        self.servo.set_position(self.counts_from_height(h))
        self.get_logger().info(f'Fork -> {h * 1000:.1f} mm')

    def on_set_base(self, request, response):
        """Make the fork's current position the new 0 (fully down)."""
        now = self.servo.get_position()
        old_zero = self.zero
        self.zero = now
        self.target = 0.0
        self.servo.set_position(now)    # hold here, not at a target set under the old zero
        response.success = True
        response.message = (f'base set to count {now} (was {old_zero}, '
                            f'{self.direction * (now - old_zero) / self.counts_per_m * 1000:+.1f} mm)')
        self.get_logger().info(f'Fork {response.message}')
        return response

    def on_set_torque(self, request, response):
        """true: torque on, holding the current position. false: torque off (fork moves
        freely by hand, and drops if loaded)."""
        now = self.servo.get_position()
        if request.data:
            # Goal = where the fork is now, before and after enabling, so it doesn't jump
            # back to the last target if it was moved by hand while the torque was off
            self.servo.set_position(now)
            self.servo.enable_torque()
            self.servo.set_position(now)
            self.target = self.height_from_counts(now)
        else:
            self.servo.disable_torque()
        self.torque_on = bool(request.data)
        response.success = True
        response.message = (f"torque {'on' if request.data else 'off'} at "
                            f'{self.height_from_counts(now) * 1000:.1f} mm (count {now})')
        self.get_logger().info(f'Fork {response.message}')
        return response

    def publish_height(self):
        c = self.servo.get_position()
        self.pub.publish(Float32(data=float(self.height_from_counts(c))))

    def close(self):
        try:
            self.port.closePort()
        finally:
            if self._close_gpio:
                self._close_gpio()


def main(args=None):
    rclpy.init(args=args)
    node = ForkNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.close()            # torque stays on: a lifted crate is held
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
