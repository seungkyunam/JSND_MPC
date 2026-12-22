#!/usr/bin/env python3
"""Offline (no ROS graph) check of the controller_manager MPC parameters race.launch.xml
will load for controller:=mpc, in the same order:
  controller.yaml -> dynamic_controller.yaml -> mpc_car.yaml -> mpc_profile_<profile>.yaml
  -> mpc_profile_obstacle_1s.yaml -> fixed <param> lines of race.launch.xml (MPC node)
Reports which set is active (baseline|candA vs baseline, c2fix|c2fix_A vs c2fix), the four candidate-A keys,
those four keys differs from the baseline set, or if the MPC config/invariant is rejected.
usage: effective_params.py [profile=lowspeed]
"""
import hashlib
import sys
from pathlib import Path

import numpy as np
import yaml

HOME = Path.home()
CFG = HOME / 'JSND_INT_FINAL/src/racing_stack/stack_master/config'
SETS = HOME / 'JSND_INT_FINAL/mpc_param_sets'
FILE = 'mpc_profile_obstacle_1s.yaml'
CAND_KEYS = ('mpc_brake_lead_s', 'mpc_cmd_max_lead_mps', 'mpc_cmd_accel_lead_mps', 'mpc_accel_jerk_mps3')
# race.launch.xml MPC node, after the yaml files (step45_run.sh mpc arguments)
LAUNCH_FIXED = {'mpc_speed_source': 'integrated', 'mpc_heading_robust': False,
                'mpc_history_prediction': True, 'control_loop_rate_hz': 50,
                'mpc_deadline_s': 0.020, 'mpc_solver_time_limit_s': 0.015,
                'mpc_final_vehicle_config': True, 'lateral_controller': 'MPC'}


class NoDup(yaml.SafeLoader):
    pass


def _no_dup(loader, node, deep=False):
    keys = [loader.construct_object(k, deep=deep) for k, _ in node.value]
    dup = {k for k in keys if keys.count(k) > 1}
    if dup:
        raise ValueError(f'duplicate yaml keys: {sorted(dup)}')
    return loader.construct_mapping(node, deep)


NoDup.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _no_dup)


def params(path):
    data = yaml.load(Path(path).read_text(), Loader=NoDup)
    return data.get('controller_manager', {}).get('ros__parameters', {})


def merged(profile, last_file):
    p = {}
    for f in ('controller.yaml', 'dynamic_controller.yaml', 'mpc_car.yaml', f'mpc_profile_{profile}.yaml'):
        p.update(params(CFG / f))
    p.update(params(last_file))
    p.update(LAUNCH_FIXED)
    return p


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    profile = sys.argv[1] if len(sys.argv) > 1 else 'lowspeed'
    active = CFG / FILE
    if active.is_symlink():
        print(f'NOTE: {active} is a symlink -> {active.resolve()}')
    names = ('baseline', 'candA', 'c2fix', 'c2fix_A')
    which = [name for name in names if sha(active) == sha(SETS / name / FILE)]
    ref = 'c2fix' if which and which[0].startswith('c2fix') else 'baseline'
    print(f'active set: {which[0] if which else "UNKNOWN (matches none of " + str(names) + ")"}'
          f'  (reference: {ref})')
    inst = HOME / 'JSND_INT_FINAL/install/stack_master/share/stack_master/config' / FILE
    print(f'install copy -> {inst.resolve()} (same file: {inst.resolve() == active.resolve()})')
    eff = merged(profile, active)
    base = merged(profile, SETS / ref / FILE)
    print(f'profile={profile} mpc_max_speed_mps={eff.get("mpc_max_speed_mps")}')
    for k in CAND_KEYS:
        print(f'  {k:26s} active={eff.get(k)!s:6s} {ref}={base.get(k)}')
    other = sorted(k for k in set(eff) | set(base) if k not in CAND_KEYS and eff.get(k) != base.get(k))
    ok = not other and bool(which)
    if other:
        print('FAIL: keys other than the four candidate keys differ from', ref, other)
    # MPC config validation exactly as controller_manager does it (no ROS needed)
    sys.path.insert(0, str(HOME / 'JSND_INT_FINAL/src/racing_stack/controller'))
    sys.path.insert(0, str(HOME / 'JSND_INT_FINAL/pydeps'))   # race.launch mpc_pydeps default (osqp)
    from controller.mpc.configuration import MPC_DEFAULTS, make_config
    from controller.mpc.integrated_mpc import IntegratedMPC
    vals = {k: eff.get(k, v) for k, v in MPC_DEFAULTS.items()}
    cfg = make_config(vals, eff['wheelbase'], True, eff['control_loop_rate_hz'])
    mpc = IntegratedMPC(cfg)
    expected = {'dt': .02, 'horizon': 10, 'preview_dt': .98/9, 'speed_response_tau_s': .25,
                'q_position': 20., 'q_heading': 16., 'q_speed': 20., 'r_steer': .2, 'r_rate': 3.,
                'r_accel': .05, 'deadline': .02, 'solver_time_limit': .015}
    wrong = [k for k, v in expected.items() if not np.isclose(getattr(cfg, k), v, rtol=0., atol=1e-9)]
    if not np.isclose(np.sum(mpc.periods), 1., rtol=0., atol=1e-9):
        wrong.append('prediction_s')
    if wrong:
        ok = False
        print('FAIL: controller_manager final-vehicle invariant would reject:', wrong)
    lim = ('max_speed', 'max_accel', 'max_decel', 'max_lateral_accel', 'max_steer', 'max_steer_rate',
           'lateral_plan_fraction', 'preview_grid_power', 'brake_lead_s')
    print('  limits:', {k: round(float(getattr(cfg, k)), 4) for k in lim})
    print('RESULT:', 'PASS' if ok else 'FAIL')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
