#!/usr/bin/env python3
"""Mapping-only manual input adapter. simple_mux owns the E-stop latch and reset."""

import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Joy


TIMEOUT = 0.2


def stick(value, deadzone):
    return math.copysign(max(0.0, abs(value) - deadzone) / (1.0 - deadzone), value)


def manual_frame(msg, deadzone):
    """Translate only the two sticks. Never forward an autonomy request."""
    if len(msg.axes) < 4 or not msg.buttons or msg.buttons[0]:
        return None
    speed, steer = msg.axes[1], msg.axes[3]
    if not all(math.isfinite(x) and abs(x) <= 1.0 for x in (speed, steer)):
        return None
    speed, steer = stick(speed, deadzone), stick(steer, deadzone)
    out = Joy()
    out.header = msg.header
    out.axes = [0.0, speed, 0.0, steer]
    # The gate requires every button released for reset. A deflected stick
    # requests manual mode, and any physical button also inhibits reset.
    out.buttons = [0, int(any(msg.buttons)), 0, 0, int(bool(speed or steer)), 0]
    return out


class MappingJoyNode(Node):
    def __init__(self):
        super().__init__('mapping_joy')
        self.deadzone = self.declare_parameter('deadzone', 0.10).value
        if not 0.0 <= self.deadzone < 1.0:
            raise ValueError('deadzone must be in [0, 1)')
        self.last_joy = self.last_odom = -math.inf
        self.pub = self.create_publisher(Joy, '/joy_mapping', 10)
        self.create_subscription(Joy, '/joy', self._joy_cb, 10)
        self.create_subscription(Odometry, '/vesc/odom', self._odom_cb, 10)
        self.create_timer(0.02, self._watchdog)
        self.get_logger().info('Mapping: center sticks, release buttons and reset /simple_mux/reset_estop')

    def _fresh(self, msg):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return 0 <= age < TIMEOUT

    def _stop(self):
        # A zero-speed manual command alone would allow an automatic restart.
        out = Joy()
        out.header.stamp = self.get_clock().now().to_msg()
        out.axes = [0.0] * 4
        out.buttons = [1, 0, 0, 0, 0, 0]
        self.pub.publish(out)

    def _watchdog(self):
        if time.monotonic() - min(self.last_joy, self.last_odom) >= TIMEOUT:
            self._stop()

    def _odom_cb(self, msg):
        if not self._fresh(msg) or not math.isfinite(msg.twist.twist.linear.x):
            self.last_odom = -math.inf
            self._stop()
            return
        now = time.monotonic()
        if now - self.last_odom >= TIMEOUT:
            self._stop()
        self.last_odom = now

    def _joy_cb(self, msg):
        now = time.monotonic()
        frame = manual_frame(msg, self.deadzone)
        # Check gaps here too, in case a reconnect precedes the timer callback.
        gap = now - self.last_joy
        self.last_joy = now
        if (frame is None or not self._fresh(msg) or gap >= TIMEOUT
                or now - self.last_odom >= TIMEOUT):
            self._stop()
            return
        self.pub.publish(frame)


def main(args=None):
    rclpy.init(args=args)
    node = MappingJoyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
