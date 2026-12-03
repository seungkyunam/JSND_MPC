"""Aggressive-parameter sweep on lap_sim_final (Step 57 plant), current vehicle config as base.

Differences to plain lap_sim_final.build (read-only reuse, no file changed):
  * Controller-level args the real controller_manager passes but build() omits
    (mpc_cmd_accel_lead_mps 1.2 from obstacle_1s, mpc_accel_jerk_mps3 20 from mpc_car) are set
    from the merged yaml after construction -> sim matches the vehicle.
  * optional 'obstacle' scenario from power_sweep.py (two static boxes, avoidance path).
usage: tune.py '<json overrides>' [seeds=0,1] [laps=6] [scenario=free|obstacle] [stress]
"""
import json
import sys
import numpy as np
sys.path.insert(0, '/home/jsnd/JSND_MPC_vehicle_final/jsnd_int/run/step57')
import lap_sim_final as L

CTRL_KEYS = ('mpc_cmd_accel_lead_mps', 'mpc_accel_jerk_mps3', 'mpc_cmd_max_lead_mps')
_build = L.build


def build(ctrl, profile, overrides, rate):
    c, p = _build(ctrl, profile, overrides, rate)
    for k in CTRL_KEYS:
        if k in p:
            setattr(c, k, float(p[k]))
    c._tune_ctrl = {k: getattr(c, k) for k in CTRL_KEYS}
    return c, p


L.build = build

ov = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
seeds = [int(x) for x in (sys.argv[2] if len(sys.argv) > 2 else '0,1').split(',')]
laps = int(sys.argv[3]) if len(sys.argv) > 3 else 6
scenario = sys.argv[4] if len(sys.argv) > 4 else 'free'
stress = len(sys.argv) > 5 and sys.argv[5] == 'stress'
if scenario == 'obstacle':
    sys.argv = ['x', 'obstacle', '1.5', '0', '1']
    src = open('/tmp/claude-1000/-home-jsnd/8e7c3df9-ecbe-4056-ac88-f67e5afb1981/scratchpad/power_sweep.py').read()
    keep = (seeds, laps)
    exec(src.split("if scenario == 'obstacle':")[0].split('import lap_sim_final as L')[1])
    seeds, laps, scenario = keep[0], keep[1], 'obstacle'
    L.local_wpnts = local_avoid

L.VESC_TAU, L.VESC_DEC = (.32, 2.5) if stress else (.28, 2.8)
clear_all = []
lapt, maxd, stops, sticks, brk, p99, sat, aymax, over = [], [], 0, 0, [], [], [], [], []
for seed in seeds:
    res, R = L.simulate('mpc', '7p0', ov, 50, laps, t_max=90., servo_delay_ticks=6 if stress else 5,
                        noise_pos=.05 if stress else .03, seed=seed)
    st = res.pop('_status_seq')
    lapt += res['lap_times'][1:] if res['laps_done'] >= laps else [99.]
    fly = R['t'] > res['lap_times'][0]
    maxd.append(float(np.max(abs(R['d'][fly]))))
    stops += res['stops']; sticks += res['stop_ticks']
    brk.append(np.mean([x.startswith('braking_recovery') for x in st]))
    p99.append(res['mpc_ms_mean_p99_max'][1])
    over.append(np.mean(R['elapsed_ms'] > 20.))
    sat.append(np.mean(abs(R['steer'][fly]) >= .38))
    aymax.append(float(np.percentile(R['ay'][fly], 99)))
    if scenario == 'obstacle':
        conv = L.make_converter()
        xs, ys = (np.asarray(a, float) for a in conv.get_cartesian(R['s'], R['d']))
        yaw = np.arctan2(np.gradient(ys), np.gradient(xs))
        for so, _ in OBST:
            i = int(so/L.WP_DIST+.5) % len(L.GB)
            lx = np.cos(yaw)*(L.GB[i, 0]-xs)+np.sin(yaw)*(L.GB[i, 1]-ys)
            ly = -np.sin(yaw)*(L.GB[i, 0]-xs)+np.cos(yaw)*(L.GB[i, 1]-ys)
            dist = np.hypot(lx-np.clip(lx, -REAR, FRONT), ly-np.clip(ly, -HALF_W, HALF_W))-R_OBS
            near = np.abs(((R['s']-so+L.TRACK_LEN/2) % L.TRACK_LEN)-L.TRACK_LEN/2) < 1.0
            clear_all.extend(dist[near & fly].tolist())
out = dict(ov=ov, scen=scenario+('/stress' if stress else ''), lap=round(float(np.mean(lapt)), 3),
           lap_max=round(float(np.max(lapt)), 2), maxd=round(max(maxd), 3), stops=stops, stop_ticks=sticks,
           brk_pct=round(100*float(np.mean(brk)), 1), p99_ms=round(float(np.mean(p99)), 1),
           over20_pct=round(100*float(np.mean(over)), 2), steer_sat_pct=round(100*float(np.mean(sat)), 1),
           ay_p99=round(float(np.mean(aymax)), 2))
if clear_all:
    out['clear_min'] = round(min(clear_all), 3)
print(json.dumps(out))
