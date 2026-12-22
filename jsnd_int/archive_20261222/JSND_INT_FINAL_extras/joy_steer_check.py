#!/usr/bin/env python3
"""Read-only monitor for the manual steering check (wheels lifted). Publishes nothing.
Run: source /opt/ros/jazzy/setup.bash; ROS_DOMAIN_ID=173 python3 ~/JSND_INT_FINAL/joy_steer_check.py"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String, Float64
from ackermann_msgs.msg import AckermannDriveStamped

class Check(Node):
    def __init__(self):
        super().__init__('joy_steer_check')
        self.ax0 = self.ax1 = self.steer = self.speed = self.servo = float('nan')
        self.host = self.estop = '?'
        self.create_subscription(Joy, '/joy', self._joy, 10)
        self.create_subscription(AckermannDriveStamped, '/vesc/ackermann_cmd', self._cmd, 10)
        self.create_subscription(Float64, '/vesc/commands/servo/position', lambda m: setattr(self, 'servo', m.data), 10)
        self.create_subscription(String, '/simple_mux/active_host', lambda m: setattr(self, 'host', m.data), 10)
        self.create_subscription(String, '/simple_mux/estop_state', lambda m: setattr(self, 'estop', m.data), 10)
        self.create_timer(0.2, self._print)

    def _joy(self, m):
        self.ax0 = m.axes[0] if m.axes else float('nan')
        self.ax1 = m.axes[1] if len(m.axes) > 1 else float('nan')

    def _cmd(self, m):
        self.steer, self.speed = m.drive.steering_angle, m.drive.speed

    def _print(self):
        turn = 'STRAIGHT' if abs(self.steer) < 0.01 else ('LEFT' if self.steer > 0 else 'RIGHT')
        print(f'host={self.host:10s} estop="{self.estop}"  axes0={self.ax0:+.2f} axes1={self.ax1:+.2f}  '
              f'steer={self.steer:+.3f} rad ({turn:8s}) speed={self.speed:+.2f}  servo={self.servo:.3f}', flush=True)

rclpy.init(); n = Check()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
