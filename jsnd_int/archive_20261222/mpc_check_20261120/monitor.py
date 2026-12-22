#!/usr/bin/env python3
"""READ-ONLY bench monitor. Publishes nothing, calls no service.
Does not subscribe to /vesc/ackermann_cmd or /mpc_vehicle/actuator/* (gate ownership check)."""
import json, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String, Float64
from nav_msgs.msg import Odometry
from vesc_msgs.msg import VescStateStamped

class M(Node):
    def __init__(self):
        super().__init__('mpc_check_monitor')
        self.s = {}
        q = QoSProfile(depth=1)
        self.create_subscription(Joy, '/joy', lambda m: self.s.update(joy=m), qos_profile_sensor_data)
        self.create_subscription(Bool, '/mpc_vehicle/estop_clear', lambda m: self.s.update(est=m.data), q)
        self.create_subscription(String, '/mpc_vehicle/gate_status', lambda m: self.s.update(g=json.loads(m.data)), q)
        self.create_subscription(Odometry, '/vesc/odom', lambda m: self.s.update(v=m.twist.twist.linear.x), qos_profile_sensor_data)
        self.create_subscription(VescStateStamped, '/vesc/sensors/core', lambda m: self.s.update(erpm=m.state.speed, cur=m.state.current_motor), qos_profile_sensor_data)
        self.create_subscription(Float64, '/vesc/sensors/servo_position_command', lambda m: self.s.update(servo=m.data), qos_profile_sensor_data)
        self.create_timer(.2, self.show)
    def show(self):
        j = self.s.get('joy'); g = self.s.get('g', {})
        b = (j.buttons[0], j.buttons[4], j.buttons[5]) if j and len(j.buttons) > 5 else ('?',)*3
        a = (j.axes[1], j.axes[3]) if j and len(j.axes) > 3 else (float('nan'),)*2
        print(f"A={b[0]} LB={b[1]} RB={b[2]} ax1={a[0]:+.2f} ax3={a[1]:+.2f} | estop_clear={self.s.get('est')} "
              f"| armed={g.get('armed')} ready={g.get('ready')} graph={g.get('graph_ok')} reason={g.get('reason')} "
              f"cmd_v={g.get('speed', 0):.3f} cmd_steer={g.get('steer', 0):+.3f} "
              f"| servo={self.s.get('servo', float('nan')):.3f} erpm={self.s.get('erpm', float('nan')):.0f} "
              f"cur={self.s.get('cur', float('nan')):.2f} odom_v={self.s.get('v', float('nan')):+.3f}", flush=True)
rclpy.init(); rclpy.spin(M())
