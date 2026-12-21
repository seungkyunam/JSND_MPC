from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import Joy
from nav_msgs.msg import Odometry
from rclpy.time import Time
from controller.safety_gate import SafetyGate

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import mapping_joy_node as mapping
from simple_mux_node import SimpleMuxNode


def pad(speed=0., steer=0., button=None):
    msg = Joy(axes=[0., speed, -1., steer], buttons=[int(i == button) for i in range(6)])
    msg.header.stamp = Time(seconds=10).to_msg()
    return msg


@pytest.mark.parametrize('speed,steer,v,delta', [
    (0., 0., 0., 0.), (0.08, -0.09, 0., 0.),
    (1., -1., 1., -0.4), (-1., 1., -1., 0.4),
    (-0.55, 0.55, -0.5, 0.2), (0.55, 0., 0.5, 0.),
])
def test_sticks_through_mux(speed, steer, v, delta):
    frame = mapping.manual_frame(pad(speed, steer, 5), 0.1)
    assert not frame.buttons[5]
    mux = SimpleNamespace(max_speed=1., max_steer=0.4, get_clock=Mock())
    mux.get_clock.return_value.now.return_value = Time()
    drive = SimpleMuxNode._joy_to_drive(mux, frame).drive
    assert drive.speed == pytest.approx(v)
    assert drive.steering_angle == pytest.approx(delta)


@pytest.mark.parametrize('fault', ['A', 'joy', 'odom', 'invalid', 'stale', 'gap'])
def test_latch_requires_neutral_and_explicit_reset(monkeypatch, fault):
    now = 10.
    monkeypatch.setattr(mapping, 'time', SimpleNamespace(monotonic=lambda: now))
    node = mapping.MappingJoyNode.__new__(mapping.MappingJoyNode)
    node.deadzone = 0.1
    node.last_joy = node.last_odom = now
    node.get_clock = Mock()
    node.get_clock.return_value.now.return_value = Time.from_msg(pad().header.stamp)
    gate = SafetyGate()
    node.pub = SimpleNamespace(publish=lambda msg: gate.on_joy(msg.buttons, now))
    gate.on_odom(0., now - 2)
    gate.on_odom(0., now)
    node._joy_cb(pad(1.))
    assert gate.host == 'estop' and not gate.request_reset(now)[0]
    node._joy_cb(pad())
    assert gate.request_reset(now)[0]
    node._joy_cb(pad(button=5))
    assert gate.host == 'none'
    node._joy_cb(pad(-1.))
    assert gate.host == 'humandrive'
    if fault in ('joy', 'odom'):
        setattr(node, 'last_' + fault, now - 0.21)
        node._watchdog()
    elif fault == 'gap':
        node.last_joy -= 0.21
        node._joy_cb(pad(1.))
    elif fault == 'stale':
        msg = pad(1.)
        msg.header.stamp.sec -= 1
        node._joy_cb(msg)
    elif fault == 'invalid':
        node._joy_cb(pad(float('nan')))
    else:
        node._joy_cb(pad(1., button=0))
    assert gate.host == 'estop'
    now += 3.
    node.last_joy = now
    node.last_odom = now
    gate.on_odom(0., now)
    for msg in (pad(-1.), pad(steer=1.), pad(button=5)):
        node._joy_cb(msg)
        assert gate.host == 'estop' and not gate.request_reset(now)[0]
    node._joy_cb(pad())
    assert gate.request_reset(now)[0] and gate.host == 'none'
    node._joy_cb(pad(1.))
    assert gate.host == 'humandrive'
    node._joy_cb(pad())
    assert gate.host == 'none'
    node._odom_cb(Odometry())
    assert gate.host == 'estop'
