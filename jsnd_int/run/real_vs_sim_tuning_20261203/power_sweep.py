"""preview_grid_power comparison on the existing Step 57 closed-loop sim (lap_sim_final.py).

Vehicle config = JSND_INT_FINAL mpc_car + 7p0 + obstacle_1s (N=10, 50 Hz, 1 s), only
mpc_preview_grid_power overridden. Plant = Step 57 settings (tau .28, decel 2.8,
servo delay 5 ticks, pose noise 0.03). Deadline/time limit 20 ms = final race.launch.

Scenario 'free'    : raceline only (GB_TRACK), as in Step 57.
Scenario 'obstacle': two static boxes (r=0.10 m) on the raceline at s=1.6 (pass left) and
                     s=6.4 (pass right); avoidance path = raceline + smooth lateral offset,
                     handed over 3.5 m before the box (spliner-like path switch).
usage: power_sweep.py <free|obstacle> <power> <seed> <laps>
"""
import json
import sys
import numpy as np
sys.path.insert(0, '/home/jsnd/JSND_MPC_vehicle_final/jsnd_int/run/step57')
import lap_sim_final as L

scenario, power, seed, laps = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
RATE = int(sys.argv[5]) if len(sys.argv) > 5 else 50
PERIOD_MS = 1000./RATE
L.VESC_TAU, L.VESC_DEC = .28, 2.8
OBST = [(1.6, +1), (6.4, -1)]       # (s, side: +1 left / -1 right)
AMP, R_OBS = .42, .10
REAR, FRONT, HALF_W = .08, .42, .145   # footprint from rear axle (assumed, not measured)


def smooth(x):
    x = np.clip(x, 0., 1.)
    return x*x*(3-2*x)


def bumped(gb, s_obs, side):
    s = gb[:, 4]
    ds = (s - s_obs + L.TRACK_LEN/2) % L.TRACK_LEN - L.TRACK_LEN/2
    off = side*AMP*np.where(ds < -.3, smooth((ds+1.9)/1.6), np.where(ds > .3, smooth((1.9-ds)/1.6), 1.))
    psi = gb[:, 6]
    out = gb.copy()
    out[:, 0] -= off*np.sin(psi)
    out[:, 1] += off*np.cos(psi)
    # analytic-like heading/curvature of the offset path (closed loop -> periodic gradient)
    xy = out[:, :2]
    d1 = (np.roll(xy, -1, 0)-np.roll(xy, 1, 0))/2
    yaw = np.arctan2(d1[:, 1], d1[:, 0])
    arc = np.linalg.norm(d1, axis=1)
    dyaw = (np.roll(yaw, -1)-np.roll(yaw, 1)+np.pi) % (2*np.pi)-np.pi
    out[:, 5] = dyaw/2/arc
    out[:, 6] = yaw
    return out


PATHS = [bumped(L.GB, s, side) for s, side in OBST]
_orig_local = L.local_wpnts


def local_avoid(s, n=80):
    for (so, _), gb in zip(OBST, PATHS):
        ahead = (so - s) % L.TRACK_LEN
        if ahead < 3.5 or ahead > L.TRACK_LEN-2.0:
            i = int(s/L.WP_DIST+.5)
            return gb[(np.arange(n)+i) % len(gb)]
    return _orig_local(s, n)


if scenario == 'obstacle':
    L.local_wpnts = local_avoid

res, R = L.simulate('mpc', '7p0', {'mpc_preview_grid_power': power, 'mpc_preview_dt': (1.-1./RATE)/9},
                    RATE, laps, t_max=90., servo_delay_ticks=round(.1*RATE), noise_pos=.03, seed=seed)
t = R['t']
lap1 = res['lap_times'][0]
fly = t > lap1
el = R['elapsed_ms']
st = res.pop('_status_seq')
out = dict(rate=RATE, scenario=scenario, power=power, seed=seed, laps=res['lap_times'][1:], laps_done=res['laps_done'],
           rmse_d=float(np.sqrt(np.mean(R['d'][fly]**2))), max_d=float(np.max(abs(R['d'][fly]))),
           el_p50=float(np.percentile(el, 50)), el_p95=float(np.percentile(el, 95)),
           el_p99=float(np.percentile(el, 99)), el_max=float(el.max()),
           over_dt=float(np.mean(el > PERIOD_MS)), ticks=int(len(el)),
           budget_miss=int(sum(1 for x in st if ('deadline' in x or 'time limit' in x or 'maximum iter' in x))),
           continuation=int(sum(1 for x in st if x.startswith('plan_continuation'))),
           stops=res['stops'], stop_ticks=res['stop_ticks'], status=res['status'])
if scenario == 'obstacle':
    conv = L.make_converter()
    xs, ys = conv.get_cartesian(R['s'], R['d'])
    xs, ys = np.asarray(xs, float), np.asarray(ys, float)
    dx, dy = np.gradient(xs), np.gradient(ys)
    yaw = np.arctan2(dy, dx)
    clear = []
    for (so, side) in OBST:
        i = int(so/L.WP_DIST+.5) % len(L.GB)
        ox, oy = L.GB[i, 0], L.GB[i, 1]          # box centre on the raceline
        lx = np.cos(yaw)*(ox-xs)+np.sin(yaw)*(oy-ys)
        ly = -np.sin(yaw)*(ox-xs)+np.cos(yaw)*(oy-ys)
        qx = np.clip(lx, -REAR, FRONT)
        qy = np.clip(ly, -HALF_W, HALF_W)
        dist = np.hypot(lx-qx, ly-qy)-R_OBS
        near = np.abs(((R['s']-so+L.TRACK_LEN/2) % L.TRACK_LEN)-L.TRACK_LEN/2) < 1.0
        # per pass minimum (passes separated by laps)
        lapno = np.searchsorted(np.cumsum([lap1]+res['lap_times'][1:]), t)
        for k in np.unique(lapno[near & (t > .1)]):
            clear.append(float(dist[near & (lapno == k)].min()))
    out['clear'] = clear
    out['clear_min'] = float(min(clear)) if clear else None
print(json.dumps(out))
