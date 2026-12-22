"""12-03 corner-2 stop fix (bag step45_mpc_20261203_145528). Offline, no ROS graph.
Run: PYTHONPATH=~/JSND_INT_FINAL/src/racing_stack/controller:~/JSND_INT_FINAL/pydeps \
     python3 -m pytest -q test_c2fix.py   (uses ~/JSND_INT/tests_offline helpers)"""
import os, sys
sys.path.insert(0, os.path.expanduser('~/JSND_INT/tests_offline'))
import numpy as np
import pytest
from test_mpc_integration import DT, local_window, make_controller, pose_on_line, step


def _tracking(ctrl, v=0.3):
    pose, w = pose_on_line(0), local_window(0)
    for _ in range(40):
        cmd, steer = step(ctrl, 'GB_TRACK', pose, w, v)
    assert cmd > 0 and ctrl.mpc_result.success
    return pose, w, cmd, steer


def test_moving_stop_ramps_speed_and_steers_toward_path_rate_limited():
    ctrl = make_controller()
    pose, w, prev, steer = _tracking(ctrl)
    off = pose + np.array([[0.0, 0.3, 0.0]])          # 0.3 m off, inside soft-stop
    ctrl.lateral_mpc.solve = lambda *a, **k: ctrl.lateral_mpc._fail('deadline_exceeded', steer)
    cfg = ctrl.lateral_mpc.config
    dv, rate = cfg.max_decel * DT, cfg.max_steer_rate * DT
    target_side = None
    for _ in range(ctrl.mpc_fallback_max_ticks):
        cmd, s = step(ctrl, 'GB_TRACK', off, w, 0.3)
        assert not ctrl.mpc_result.success
        assert cmd == pytest.approx(max(0.0, prev - dv))      # deceleration ramp unchanged
        assert abs(s - steer) <= rate + 1e-9 and abs(s) <= cfg.max_steer + 1e-9
        target_side = np.sign(s - steer) if target_side is None else target_side
        steer, prev = s, cmd
    assert target_side != 0                                    # steering acts, not frozen
    cmd, _ = step(ctrl, 'GB_TRACK', off, w, 0.3)
    assert cmd == 0.0                                          # still ends in 0 setpoint


def test_standstill_stop_still_recenters():
    ctrl = make_controller()
    pose, w, _, _ = _tracking(ctrl)
    ctrl.curr_steering_angle = 0.3
    ctrl.lateral_mpc.solve = lambda *a, **k: ctrl.lateral_mpc._fail('deadline_exceeded', 0.3)
    _, s = step(ctrl, 'GB_TRACK', pose, w, 0.0)
    assert s == pytest.approx(0.3 - ctrl.lateral_mpc.config.max_steer_rate * DT)


def test_hard_stop_does_not_use_path_steering():
    ctrl = make_controller()
    pose, w, _, steer = _tracking(ctrl)
    cmd, s = step(ctrl, 'UNKNOWN_STATE', pose, w, 0.3)
    assert cmd == 0.0 and str(ctrl.mpc_result.status).startswith('unsupported_behavior')
    assert abs(s) <= abs(steer) + 1e-9                         # recenter, never steers further


@pytest.mark.parametrize('v,expect', [(0.4, True), (2.0, False)])
def test_prediction_envelope_recovery_only_at_low_speed(v, expect):
    ctrl = make_controller()
    pose, w, _, _ = _tracking(ctrl)
    ctrl.lateral_mpc.solve = lambda *a, **k: ctrl.lateral_mpc._fail('nonlinear_prediction_outside_envelope:heading', 0.)
    cmd, _ = step(ctrl, 'GB_TRACK', pose, w, v)
    assert str(ctrl.mpc_result.status).startswith('envelope_recovery:') == expect
    if expect:
        assert cmd == pytest.approx(ctrl.mpc_envelope_recovery_speed_mps)


def test_measured_tracking_envelope_still_stops():
    ctrl = make_controller()
    pose, w, _, _ = _tracking(ctrl)
    far = pose + np.array([[0.0, 2.0, 0.0]])
    step(ctrl, 'GB_TRACK', far, w, 0.0)
    cmd, _ = step(ctrl, 'GB_TRACK', far, w, 0.0)
    assert cmd == 0.0 and 'outside_tracking_envelope' in str(ctrl.mpc_result.status)
