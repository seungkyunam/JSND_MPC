#!/usr/bin/env python3
"""Reproduce the promoted c2fix test0 baseline without a vehicle or ROS graph.

The plant and test conditions are the ones documented in
``docs/MPC_REFACTOR_ANALYSIS_20261221.md``: one warm-up lap followed by ten
measured laps, 50 Hz, the 7p0 release profile, VESC response and steering delay.
Only temporary symlinks are created; source and configuration files are never
modified.
"""
import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np


REPO = Path(__file__).resolve().parents[2]
STACK = REPO
CAP_MPS = 23250.0 / 4614.0


def _link(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.symlink_to(source)


def _temporary_stack(directory):
    root = directory / "JSND_INT_FINAL/src/racing_stack/stack_master"
    config = root / "config"
    maps = root / "maps"
    for source in (STACK / "stack_master/config").glob("*"):
        if source.is_file():
            _link(source, config / source.name)
    # The preserved lap simulator predates the single-file runtime config. Give
    # each legacy load name the same complete c2fix parameter block.
    mpc = STACK / "stack_master/config/mpc.yaml"
    for name in ("mpc_car.yaml", "mpc_profile_7p0.yaml", "mpc_profile_obstacle_1s.yaml"):
        destination = config / name
        if destination.exists() or destination.is_symlink():
            destination.unlink()
        _link(mpc, destination)
    _link(REPO / "stack_master/maps/test0", maps / "test0")
    return directory


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run():
    with tempfile.TemporaryDirectory(prefix="jsnd-c2fix-baseline-") as temp:
        home = _temporary_stack(Path(temp))
        os.environ["HOME"] = str(home)
        os.environ["SIM_MAP"] = "test0"
        sys.path[:0] = [
            str(REPO / "controller"),
            str(REPO / "race_utils/f110_utils/libs/frenet_conversion"),
            str(REPO / "controller/test"),
            str(REPO / "jsnd_int/run/step57"),
        ]
        from offline_support import install_marker_shims
        install_marker_shims()
        lap = importlib.import_module("lap_sim_final")
        lap.REAL_DEADLINES = True
        lap.VESC_TAU = 0.28
        lap.VESC_ACC = 4.0
        lap.VESC_DEC = 2.8

        original_build = lap.build

        def release_build(controller, profile, overrides, rate):
            instance, params = original_build(controller, profile, overrides, rate)
            if controller == "mpc":
                # lap_sim_final predates these Controller constructor arguments.
                instance.mpc_cmd_accel_lead_mps = params["mpc_cmd_accel_lead_mps"]
                instance.mpc_accel_jerk_mps3 = params["mpc_accel_jerk_mps3"]
                instance.mpc_cmd_max_lead_mps = params["mpc_cmd_max_lead_mps"]
            return instance, params

        lap.build = release_build
        summary, trace = lap.simulate(
            "mpc", "7p0",
            {"mpc_max_speed_mps": CAP_MPS,
             "mpc_solver_time_limit_s": 0.015,
             "mpc_deadline_s": 0.020},
            rate=50, laps=11, t_max=180.0, servo_delay_ticks=5,
            noise_pos=0.03, seed=0,
        )

    warmup_s = summary["lap_times"][0]
    active = trace["t"] > warmup_s
    laps = summary["lap_times"][1:]
    d = trace["d"][active]
    steer = trace["steer"][active]
    actual_steer = trace["delta"][active]
    elapsed = trace["elapsed_ms"][active]
    stopped = trace["stop"][active]
    acceleration = np.diff(trace["v"], prepend=trace["v"][0]) / 0.02
    acceleration = acceleration[active]

    sources = [
        STACK / "controller/controller/combined/src/Controller.py",
        STACK / "controller/controller/controller_manager.py",
        STACK / "controller/controller/mpc/integrated_mpc.py",
        STACK / "stack_master/config/mpc.yaml",
        STACK / "stack_master/launch/race.launch.xml",
    ]
    return {
        "baseline": "c2fix-test0-10lap-v1",
        "conditions": {
            "map": "test0", "warmup_laps": 1, "measured_laps": 10,
            "control_hz": 50, "profile": "7p0", "plant_speed_cap_mps": CAP_MPS,
            "vesc_tau_s": 0.28, "plant_accel_mps2": 4.0,
            "plant_decel_mps2": 2.8, "steering_delay_ms": 100,
            "position_noise_sigma_m": 0.03, "seed": 0,
            "mpc_deadline_ms": 20, "osqp_limit_ms": 15,
        },
        "source_sha256": {str(path.relative_to(REPO)): _sha256(path) for path in sources},
        "results": {
            "lap_times_s": laps,
            "lap_mean_s": float(np.mean(laps)),
            "lap_best_s": float(np.min(laps)),
            "lap_std_s": float(np.std(laps)),
            "lateral_abs_mean_m": float(np.mean(np.abs(d))),
            "lateral_rmse_m": float(np.sqrt(np.mean(d * d))),
            "lateral_abs_max_m": float(np.max(np.abs(d))),
            "speed_mean_mps": float(np.mean(trace["v"][active])),
            "speed_max_mps": float(np.max(trace["v"][active])),
            "stop_ticks": int(np.sum(stopped)),
            "stop_events": int(np.sum(stopped & ~np.r_[False, stopped[:-1]])),
            "compute_ms": {
                "mean": float(np.mean(elapsed)),
                "p95": float(np.percentile(elapsed, 95)),
                "p99": float(np.percentile(elapsed, 99)),
                "max": float(np.max(elapsed)),
            },
            "steering_command_rad": {
                "rms": float(np.sqrt(np.mean(steer * steer))),
                "abs_p95": float(np.percentile(np.abs(steer), 95)),
                "abs_max": float(np.max(np.abs(steer))),
            },
            "steering_actual_rad": {
                "rms": float(np.sqrt(np.mean(actual_steer * actual_steer))),
                "abs_p95": float(np.percentile(np.abs(actual_steer), 95)),
                "abs_max": float(np.max(np.abs(actual_steer))),
            },
            "plant_acceleration_mps2": {
                "p05": float(np.percentile(acceleration, 5)),
                "p95": float(np.percentile(acceleration, 95)),
                "min": float(np.min(acceleration)),
                "max": float(np.max(acceleration)),
            },
            "solver_status": summary["status"],
        },
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, help="optional JSON output path")
    args = parser.parse_args()
    result = run()
    text = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text, end="")


if __name__ == "__main__":
    main()
