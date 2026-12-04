#!/usr/bin/env python3
"""Reproduce Step 26 and audit the PP speed-sector bias with a common tire limit.

This does not edit either controller.  It loads the historical controller/configuration
from git, changes PP sector speed only in memory, and optionally places the same external
friction-circle plant after both controllers.
"""
import argparse
import collections
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile

import numpy as np


COMMIT = "0c32477"
SECTORS = (slice(23, 48), slice(87, 120))


def historical_module(repo, tmp):
    paths = [
        "jsnd_int/racing_stack", "jsnd_int/tests_offline/lap_sim.py",
        "controller/controller/mpc/bicycle.py", "controller/controller/mpc/lateral_mpc.py",
        "stack_master/config/controller.yaml", "stack_master/config/dynamic_controller.yaml",
    ]
    archive = subprocess.check_output(["git", "archive", COMMIT, *paths], cwd=repo)
    with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
        tar.extractall(tmp, filter="data")
    car_root = tmp / "JSND_INT" / "src"
    car_root.mkdir(parents=True)
    (car_root / "racing_stack").symlink_to(tmp / "jsnd_int" / "racing_stack")
    stack = tmp / "jsnd_int" / "racing_stack" / "stack_master"
    (stack / "maps").symlink_to(repo / "jsnd_int" / "racing_stack" / "stack_master" / "maps")
    for name in ("controller.yaml", "dynamic_controller.yaml"):
        (stack / "config" / name).symlink_to(tmp / "stack_master" / "config" / name)
    mpc = tmp / "jsnd_int" / "racing_stack" / "controller" / "controller" / "mpc"
    for name in ("bicycle.py", "lateral_mpc.py"):
        shutil.copy2(tmp / "controller" / "controller" / "mpc" / name, mpc / name)
    sys.path[:0] = [str(tmp / "jsnd_int" / "racing_stack" / "controller"),
                    str(repo / "race_utils" / "f110_utils" / "libs" / "frenet_conversion")]
    os.environ["HOME"] = str(tmp)
    spec = importlib.util.spec_from_file_location("step26_lap_sim", tmp / paths[1])
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def set_pp_scale(sim, baseline, factor):
    sim.GB[:, 2] = baseline
    for sector in SECTORS:
        sim.GB[sector, 2] = baseline[sector] * factor / 0.6


def clean(result):
    result = dict(result)
    result.pop("_status_seq", None)
    return result


def common_plant(sim, ctrl, baseline, pp_scale, tire_accel, laps=11, rate=50):
    """Historical plant plus a shared isotropic friction circle (m/s^2)."""
    set_pp_scale(sim, baseline, pp_scale)
    overrides = {"mpc_speed_source": "integrated"} if ctrl == "mpc" else {}
    c, params = sim.build(ctrl, "5p0", overrides, rate)
    conv, dt = c.converter, 1.0 / rate
    wheelbase = params.get("wheelbase", 0.324)
    x, y, yaw = sim.FULL[0, 0], sim.FULL[0, 1], sim.FULL[0, 6]
    v = delta = t = distance = s_total = 0.0
    queue = collections.deque([0.0])
    acc_now = np.zeros(10)
    s_prev = float(conv.get_frenet([x], [y])[0][0])
    lap_marks, speeds, accels, lateral, errors = [], [], [], [], []
    saturated = boundary_ticks = stop_ticks = 0
    raw = json.loads((sim.MAP / "global_waypoints.json").read_text())["global_traj_wpnts_iqp"]["wpnts"][:-1]
    widths = np.asarray([min(p["d_left"], p["d_right"]) for p in raw])
    while t < 120.0 and len(lap_marks) < laps:
        s, d = (float(a[0]) for a in conv.get_frenet([x], [y]))
        ds = (s - s_prev + sim.TRACK_LEN / 2) % sim.TRACK_LEN - sim.TRACK_LEN / 2
        s_total += ds
        s_prev = s
        if s_total >= sim.TRACK_LEN * (len(lap_marks) + 1):
            lap_marks.append(t)
        wp = sim.local_wpnts(s)
        c.yaw_rate = v * np.tan(delta) / wheelbase
        output = c.main_loop("GB_TRACK", np.array([[x, y, yaw]]), wp, v, None,
                             np.array([s, d, v, 0.0]), acc_now, sim.TRACK_LEN)
        speed_cmd, steer = float(output[0]), float(output[3])
        if ctrl == "mpc":
            result = c.mpc_result
            if speed_cmd <= 0.0:
                c.reset_mpc_speed_command()
            c.record_applied_steering(steer)
            stop_ticks += int(not result.success)
        else:
            stop_ticks += int(speed_cmd <= 0.0)
        queue.append(float(np.clip(steer, -sim.SERVO_LIMIT, sim.SERVO_LIMIT)))
        target_delta = queue.popleft()
        delta += float(np.clip(target_delta - delta, -sim.SERVO_RATE * dt, sim.SERVO_RATE * dt))
        a_request = float(np.clip((speed_cmd - v) / sim.VESC_TAU, -sim.VESC_DEC, sim.VESC_ACC))
        curvature_request = np.tan(delta) / wheelbase
        ay_request = v * v * curvature_request
        use = np.hypot(a_request, ay_request) / tire_accel
        scale = max(1.0, use)
        saturated += int(use > 1.0)
        a = a_request / scale
        curvature = curvature_request / scale
        v_new = max(0.0, v + a * dt)
        acc_now[1:] = acc_now[:-1]
        acc_now[0] = (v_new - v) / dt
        x += dt * v * np.cos(yaw)
        y += dt * v * np.sin(yaw)
        yaw += dt * v * curvature
        distance += dt * v
        v = v_new
        t += dt
        speeds.append(v); accels.append(a); lateral.append(v*v*abs(curvature)); errors.append(abs(d))
        index = int(s / sim.WP_DIST + 0.5) % len(widths)
        boundary_ticks += int(abs(d) > widths[index])
    lap_times = [lap_marks[0]] + [b-a for a, b in zip(lap_marks, lap_marks[1:])]
    warmup = int(round(lap_marks[0] / dt)) if lap_marks else 0
    flying_v = np.asarray(speeds[warmup:] or speeds)
    flying_a = np.asarray(accels[warmup:] or accels)
    flying_laps = lap_times[1:]
    return {
        "controller": ctrl, "pp_corner_scale": pp_scale if ctrl == "pp" else None,
        "tire_accel_mps2": tire_accel, "laps_done": len(lap_marks),
        "flying_laps": [round(x, 3) for x in flying_laps],
        "lap_mean_s": round(float(np.mean(flying_laps)), 3) if flying_laps else None,
        "lap_best_s": round(float(np.min(flying_laps)), 3) if flying_laps else None,
        "speed_mean_mps": round(float(flying_v.mean()), 3),
        "speed_max_mps": round(float(flying_v.max()), 3),
        "accel_min_mean_max_mps2": [round(float(flying_a.min()), 3),
                                     round(float(flying_a.mean()), 3),
                                     round(float(flying_a.max()), 3)],
        "ay_max_mps2": round(float(max(lateral[warmup:] or lateral)), 3),
        "distance_m": round(distance, 2), "friction_saturation_pct": round(100*saturated/len(speeds), 2),
        "lateral_error_max_m": round(float(max(errors)), 3),
        "boundary_violation_ticks": boundary_ticks, "controller_stop_ticks": stop_ticks,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--laps", type=int, default=11, help="one warm-up plus ten flying laps")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="jsnd-step26-") as directory:
        sim = historical_module(args.repo.resolve(), Path(directory))
        baseline = sim.GB[:, 2].copy()
        output = {"commit": COMMIT, "historical": {}, "pp_scale": [], "common_plant": []}
        for ctrl, overrides in (("pp", {}), ("mpc", {"mpc_speed_source": "integrated"})):
            result, _ = sim.simulate(ctrl, "5p0", overrides, 50, 3)
            output["historical"][ctrl] = clean(result)
        for factor in (0.6, 0.8, 1.0):
            set_pp_scale(sim, baseline, factor)
            result, _ = sim.simulate("pp", "5p0", {}, 50, 4)
            output["pp_scale"].append({"factor": factor, **clean(result)})
        for tire in (3.3, 4.5, 6.0):
            for ctrl, scale in (("pp", 0.6), ("pp", 1.0), ("mpc", 0.6)):
                output["common_plant"].append(common_plant(sim, ctrl, baseline, scale, tire, args.laps))
        print(json.dumps(output, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
