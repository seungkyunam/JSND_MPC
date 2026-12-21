"""Runtime-baseline checks for the promoted 2026-12-03 c2fix release.

These tests intentionally do not edit the archived files under
``jsnd_int/run/c2fix_20261203``.  They verify that the active runtime tree is
the archived release and pin the intended STOP behavior after the Step57 VESC
response-model change.
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from controller.combined.src.Controller import Controller


REPO = Path(__file__).resolve().parents[2]
STACK = REPO / "jsnd_int/racing_stack"
ARCHIVE = REPO / "jsnd_int/run/c2fix_20261203/files"


def _params(path):
    return yaml.safe_load(path.read_text())["controller_manager"]["ros__parameters"]


def _effective_c2fix_params():
    values = _params(STACK / "stack_master/config/mpc_car.yaml")
    values.update(_params(STACK / "stack_master/config/mpc_profile_7p0.yaml"))
    values.update(_params(STACK / "stack_master/config/mpc_profile_obstacle_1s.yaml"))
    values.update({
        "control_loop_rate_hz": 50,
        "mpc_deadline_s": 0.020,
        "mpc_solver_time_limit_s": 0.015,
        "mpc_speed_source": "integrated",
    })
    return values


def _stopped_controller(measured=2.0, command=2.4, status="deadline_exceeded"):
    p = _effective_c2fix_params()
    controller = Controller.__new__(Controller)
    controller.mpc_result = SimpleNamespace(success=False, status=status)
    controller.mpc_stop_ticks = 1
    controller.mpc_fallback_max_ticks = round(p["mpc_fallback_max_s"] * 50)
    controller.mpc_speed_cmd = command
    controller.mpc_speed_diagnostics = {}
    controller.mpc_applied_accel = 0.0
    controller.mpc_cmd_max_lead_mps = p["mpc_cmd_max_lead_mps"]
    controller.mpc_cmd_lead = controller.mpc_cmd_max_lead_mps
    controller.lateral_mpc = SimpleNamespace(config=SimpleNamespace(
        max_decel=p["mpc_max_decel_mps2"],
        speed_response_tau_s=p["mpc_speed_response_tau_s"],
        dt=1.0 / 50.0,
        max_steer=p["mpc_max_steer_rad"],
        max_steer_rate=p["mpc_max_steer_rate_radps"],
        wheelbase=p["wheelbase"],
    ))
    return controller, measured


@pytest.mark.parametrize(
    "runtime, archived",
    [
        ("controller/controller/combined/src/Controller.py",
         "controller/controller/combined/src/Controller.py"),
        ("controller/controller/controller_manager.py",
         "controller/controller/controller_manager.py"),
        ("stack_master/config/mpc_profile_obstacle_1s.yaml",
         "stack_master/config/mpc_profile_obstacle_1s.yaml"),
        ("stack_master/launch/race.launch.xml",
         "stack_master/launch/race.launch.xml"),
    ],
)
def test_active_runtime_is_exact_c2fix_snapshot(runtime, archived):
    assert (STACK / runtime).read_bytes() == (ARCHIVE / archived).read_bytes()


def test_effective_release_parameters_are_c2fix():
    p = _effective_c2fix_params()
    assert p["mpc_lateral_plan_fraction"] == pytest.approx(0.72)
    assert p["mpc_max_decel_mps2"] == pytest.approx(2.5)
    assert p["mpc_speed_response_tau_s"] == pytest.approx(0.25)
    assert p["mpc_solver_time_limit_s"] == pytest.approx(0.015)
    assert p["mpc_deadline_s"] == pytest.approx(0.020)


def test_soft_stop_commands_the_configured_physical_deceleration():
    """Step57 intentionally targets v_cmd=v_measured-tau*D.

    Under the configured first-order VESC model this gives exactly ``-D``;
    decrementing only by ``D*dt`` was the obsolete pre-Step57 test expectation.
    """
    controller, measured = _stopped_controller()
    command = controller._mpc_speed_command(controller.mpc_result, measured)
    config = controller.lateral_mpc.config
    expected = measured - config.speed_response_tau_s * config.max_decel
    assert command == pytest.approx(expected)
    assert (command - measured) / config.speed_response_tau_s == pytest.approx(-config.max_decel)


def test_soft_stop_uses_zero_setpoint_when_physical_target_is_below_zero():
    controller, measured = _stopped_controller(measured=0.3, command=0.4)
    assert controller._mpc_speed_command(controller.mpc_result, measured) == 0.0
    # A following tick is no longer a soft stop because the command has reached zero.
    controller.mpc_stop_ticks += 1
    assert controller._mpc_speed_command(controller.mpc_result, measured) == 0.0
    assert controller.mpc_speed_cmd is None


def test_hard_stop_remains_immediate_and_clears_setpoint():
    controller, measured = _stopped_controller(status="unsupported_behavior:UNKNOWN")
    assert controller._mpc_speed_command(controller.mpc_result, measured) == 0.0
    assert controller.mpc_speed_cmd is None


def test_moving_soft_stop_steers_toward_path_with_rate_limit():
    controller, measured = _stopped_controller()
    controller.curr_applied_steering = 0.0
    controller.curr_steering_angle = 0.0
    rear = np.array([0.0, 0.3, 0.0])
    waypoints = np.column_stack((np.linspace(0.0, 3.0, 31), np.zeros(31)))
    steering = controller._mpc_stop_steering(controller.mpc_result, measured, rear, waypoints)
    rate_step = controller.lateral_mpc.config.max_steer_rate * controller.lateral_mpc.config.dt
    assert steering < 0.0
    assert abs(steering) <= rate_step + 1e-12


def test_hard_stop_recenters_instead_of_path_following():
    controller, measured = _stopped_controller(status="invalid_local_control_input:pose")
    controller.curr_applied_steering = 0.2
    controller.curr_steering_angle = 0.2
    rear = np.array([0.0, 0.3, 0.0])
    waypoints = np.column_stack((np.linspace(0.0, 3.0, 31), np.zeros(31)))
    steering = controller._mpc_stop_steering(controller.mpc_result, measured, rear, waypoints)
    expected = 0.2 - controller.lateral_mpc.config.max_steer_rate * controller.lateral_mpc.config.dt
    assert steering == pytest.approx(expected)
