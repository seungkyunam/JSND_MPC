#!/usr/bin/env python3
"""Reproduce the promoted c2fix test0 baseline without a vehicle or ROS graph.

The plant and test conditions are the ones documented in
``docs/MPC_REFACTOR_ANALYSIS_20261221.md``: one warm-up lap followed by ten
measured laps, 50 Hz, the 7p0 release profile, VESC response and steering delay.
Experimental overrides stay in memory; source and configuration files are never
modified.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from importlib.metadata import version
from pathlib import Path
import sys

import numpy as np


REPO = Path(__file__).resolve().parents[2]
STACK = REPO
CAP_MPS = 23250.0 / 4614.0


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(*, rate=50, horizon=10, prediction_s=1.0, grid_power=1.5,
        measured_laps=10, seed=0, max_time_s=180.0):
    """Run a clear-track experiment without changing any ROS/vehicle settings."""
    if rate not in (25, 50, 75, 100):
        raise ValueError("rate must be 25, 50, 75 or 100 Hz")
    if not isinstance(horizon, int) or not 2 <= horizon <= 100:
        raise ValueError("horizon must be an integer in [2, 100]")
    if not math.isfinite(prediction_s) or prediction_s <= 1.0 / rate:
        raise ValueError("prediction-s must exceed 1/rate")
    if not math.isfinite(grid_power) or not 1 <= grid_power <= 3:
        raise ValueError("grid-power must be in [1, 3]")
    if not isinstance(measured_laps, int) or measured_laps < 1:
        raise ValueError("laps must be a positive integer")
    if not isinstance(seed, int) or seed < 0:
        raise ValueError("seed must be a nonnegative integer")
    if not math.isfinite(max_time_s) or max_time_s <= 0:
        raise ValueError("max-time must be finite and positive")

    dt = 1.0 / rate
    preview_dt = (prediction_s - dt) / (horizon - 1)
    # A fixed physical delay is rounded to the nearest available plant tick.
    servo_delay_ticks = round(0.1 * rate)
    deadline_s = dt
    solver_limit_s = 0.75 * dt

    for path in (REPO / "controller",
                 REPO / "race_utils/f110_utils/libs/frenet_conversion",
                 REPO / "controller/test"):
        if str(path) not in sys.path:
            sys.path.insert(0, str(path))
    from offline_support import install_marker_shims
    install_marker_shims()
    import lap_sim_c2fix as lap
    lap.REAL_DEADLINES = True
    lap.VESC_TAU = 0.28
    lap.VESC_ACC = 4.0
    lap.VESC_DEC = 2.8
    summary, trace = lap.simulate(
        "mpc", "7p0",
        {"mpc_max_speed_mps": CAP_MPS,
         "mpc_horizon": horizon,
         "mpc_preview_dt": preview_dt,
         "mpc_preview_grid_power": grid_power,
         "mpc_solver_time_limit_s": solver_limit_s,
         "mpc_deadline_s": deadline_s},
        rate=rate, laps=measured_laps+1, t_max=max_time_s,
        servo_delay_ticks=servo_delay_ticks, noise_pos=0.03, seed=seed,
    )
    conditions = {
        "map": "test0", "scenario": "clear", "warmup_laps": 1,
        "measured_laps": measured_laps, "control_hz": rate, "profile": "7p0",
        "horizon": horizon, "prediction_s": prediction_s, "preview_dt_s": preview_dt,
        "preview_grid_power": grid_power, "plant_speed_cap_mps": CAP_MPS,
        "vesc_tau_s": 0.28, "plant_accel_mps2": 4.0, "plant_decel_mps2": 2.8,
        "steering_delay_ms": 100, "steering_delay_actual_ms": 1000 * servo_delay_ticks / rate,
        "position_noise_sigma_m": 0.03, "seed": seed, "max_time_s": max_time_s,
        "mpc_deadline_ms": 1000 * deadline_s, "osqp_limit_ms": 1000 * solver_limit_s,
    }
    sources = [
        STACK / "controller/controller/mpc/controller.py",
        STACK / "controller/controller/controller_manager.py",
        STACK / "controller/controller/mpc/optimization.py",
        STACK / "stack_master/config/mpc.yaml",
        STACK / "stack_master/launch/race.launch.xml",
        REPO / "controller/test/lap_sim_c2fix.py",
        REPO / "stack_master/maps/test0/global_waypoints.json",
        REPO / "stack_master/maps/test0/speed_scaling.yaml",
    ]
    fixed = (rate, horizon, prediction_s, grid_power, measured_laps, seed, max_time_s) == (50, 10, 1.0, 1.5, 10, 0, 180.0)
    report = {
        "baseline": "c2fix-test0-10lap-v1" if fixed else "c2fix-test0-experiment-v1",
        "conditions": conditions,
        "source_sha256": {str(path.relative_to(REPO)): _sha256(path) for path in sources},
        "dependency_versions": {name: version(name) for name in ("numpy", "scipy", "osqp", "PyYAML")},
        "completed": summary["laps_done"] == measured_laps + 1,
        "laps_done_including_warmup": summary["laps_done"],
    }
    if not report["completed"]:
        report["results"] = {
            "lap_times_s": summary["lap_times"][1:],
            "sim_time_s": summary["sim_time"],
            "solver_status": summary["status"],
        }
        return report

    # At the supported rates the 0.01 s lap-time display is precise enough
    # to recover the warmup tick; use integer tick indices to avoid FP drift.
    warmup_ticks = round(summary["lap_times"][0] * rate)
    active = np.arange(len(trace["t"])) >= warmup_ticks
    laps = summary["lap_times"][1:]
    d = trace["d"][active]
    steer = trace["steer"][active]
    actual_steer = trace["delta"][active]
    elapsed = trace["elapsed_ms"][active]
    stopped = trace["stop"][active]
    acceleration = np.diff(trace["v"], prepend=trace["v"][0]) / dt
    acceleration = acceleration[active]
    measured_status = Counter(status for status, selected in zip(summary["_status_seq"], active) if selected)

    report.update({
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
            "solver_status_measured": dict(measured_status),
            "deadline_exceeded_ticks": sum(count for status, count in measured_status.items()
                                           if "deadline_exceeded" in status),
        },
    })
    return report


def main():
    parser = argparse.ArgumentParser(description="Portable test0 offline MPC benchmark (clear track only).")
    parser.add_argument("--rate", type=int, choices=(25, 50, 75, 100), default=50,
                        help="control frequency in Hz (default: 50)")
    parser.add_argument("--horizon", type=int, default=10, help="number of prediction stages (default: 10)")
    parser.add_argument("--prediction-s", type=float, default=1.0, help="total prediction time in seconds (default: 1)")
    parser.add_argument("--grid-power", type=float, default=1.5, help="nonuniform preview grid exponent (default: 1.5)")
    parser.add_argument("--laps", type=int, default=10, help="measured laps after one warmup (default: 10)")
    parser.add_argument("--seed", type=int, default=0, help="position noise seed (default: 0)")
    parser.add_argument("--max-time", type=float, default=180.0, help="simulation-time timeout in seconds (default: 180)")
    parser.add_argument("--output", type=Path, help="optional JSON output path")
    args = parser.parse_args()
    try:
        result = run(rate=args.rate, horizon=args.horizon, prediction_s=args.prediction_s,
                     grid_power=args.grid_power, measured_laps=args.laps,
                     seed=args.seed, max_time_s=args.max_time)
    except ValueError as e:
        parser.error(str(e))
    text = json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    if not result["completed"]:
        sys.exit(2)


if __name__ == "__main__":
    main()
