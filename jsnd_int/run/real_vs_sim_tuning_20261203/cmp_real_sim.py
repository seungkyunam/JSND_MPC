"""Real 11/30 7p0 bags vs lap_sim_final (current vehicle config): speed, steering,
deceleration, STOP / braking_recovery frequency. usage: cmp_real_sim.py <bagdir>... [--sim]"""
import collections
import json
import pickle
import sys
import numpy as np

S = '/tmp/claude-1000/-home-jsnd/8e7c3df9-ecbe-4056-ac88-f67e5afb1981/scratchpad/'
TRACK = 12.8937
BINS = np.arange(0, 13.0001, 1.0)
OK = ('solved', 'braking_recovery', 'plan_continuation')


def cls(st):
    if st.startswith('braking_recovery'):
        return 'brk'
    if st.startswith(('solved', 'plan_continuation')):
        return 'ok'
    return 'stop'


def lap_split(t, s, valid):
    """lap boundaries = s wraps (high -> low) while valid; returns list of (i0, i1)."""
    wraps = np.flatnonzero((s[:-1] > TRACK-2) & (s[1:] < 2))+1
    laps = []
    for a, b in zip(wraps[:-1], wraps[1:]):
        if valid[a:b].all() and 3.0 < t[b]-t[a] < 40:
            laps.append((a, b))
    return laps


def metrics(name, t, s, v, steer, status, laps, kappa_at):
    out = {'name': name}
    lt = np.array([t[b]-t[a] for a, b in laps])
    out['laps'] = np.round(lt, 2).tolist()
    idx = np.concatenate([np.arange(a, b) for a, b in laps]) if laps else np.array([], int)
    out['lap_mean'] = round(float(lt.mean()), 3) if len(lt) else None
    out['lap_best3'] = round(float(np.sort(lt)[:3].mean()), 3) if len(lt) >= 3 else None
    vv, ss, dd = v[idx], s[idx], steer[idx]
    out['v_mean/max'] = [round(float(vv.mean()), 2), round(float(np.percentile(vv, 99)), 2)]
    # deceleration (smoothed derivative of measured speed)
    acc = np.gradient(np.convolve(v, np.ones(5)/5, 'same'), t)[idx]
    k = abs(kappa_at(ss))
    out['decel<-1 %'] = round(100*float(np.mean(acc < -1.)), 1)
    out['decel<-1 on straight(|k|<.35) %'] = round(100*float(np.mean((acc < -1.) & (k < .35))), 1)
    out['accel p90'] = round(float(np.percentile(acc, 90)), 2)
    out['|steer| mean/p99'] = [round(float(abs(dd).mean()), 3), round(float(np.percentile(abs(dd), 99)), 3)]
    out['steer>=.38 %'] = round(100*float(np.mean(abs(dd) >= .38)), 1)
    sgn = np.sign(dd[abs(dd) > .02])
    out['steer sign flips/s'] = round(float(np.sum(sgn[1:] != sgn[:-1])/max(1e-9, len(idx)*np.median(np.diff(t)))), 2)
    c = collections.Counter(cls(x) for x in status[idx])
    n = sum(c.values())
    out['stop %'] = round(100*c['stop']/n, 1)
    out['braking_recovery %'] = round(100*c['brk']/n, 1)
    out['stop reasons'] = dict(collections.Counter(x.split(':')[0] if not x.startswith('osqp') else x[:30]
                                                   for x in status[idx] if cls(x) == 'stop').most_common(4))
    # speed by s bin (median)
    b = np.digitize(ss, BINS)-1
    out['v_by_s'] = [round(float(np.median(vv[b == i])), 2) if np.any(b == i) else None for i in range(len(BINS)-1)]
    return out


def kappa_fn():
    sys.path.insert(0, '/home/jsnd/JSND_MPC_vehicle_final/jsnd_int/run/step57')
    import lap_sim_final as L
    return L, (lambda s: np.interp(s % TRACK, L.FULL[:, 4], L.FULL[:, 5]))


def real(bagdir, kap):
    D = pickle.load(open(S+bagdir+'/d.pkl', 'rb'))
    fr = np.array([x[:6] for x in D['/car_state/odom_frenet']])
    t, s = fr[:, 0], fr[:, 2]
    vo = np.array([(x[0], x[5]) for x in D['/vesc/odom']])
    v = np.interp(t, vo[:, 0], vo[:, 1])
    ck = np.array([(x[0], x[3]) for x in D['/vesc/high_level/ackermann_cmd']])
    steer = np.interp(t, ck[:, 0], ck[:, 1])
    ms = D['/controller/mpc_status']
    mt = np.array([x[0] for x in ms])
    j = np.clip(np.searchsorted(mt, t)-1, 0, len(ms)-1)
    status = np.array([ms[i][1] for i in j], dtype=object)
    ah = D['/simple_mux/active_host']
    at = np.array([x[0] for x in ah])
    auto = np.array([ah[i][1] == 'autodrive' for i in np.clip(np.searchsorted(at, t)-1, 0, len(ah)-1)])
    laps = lap_split(t, s, auto)
    return metrics(bagdir.replace('bag_', ''), t, s, v, steer, status, laps, kap)


def sim(L, kap, overrides=None, seed=0, laps=6, tag='sim'):
    L.VESC_TAU, L.VESC_DEC = .28, 2.8
    res, R = L.simulate('mpc', '7p0', overrides or {}, 50, laps, t_max=90., servo_delay_ticks=5,
                        noise_pos=.03, seed=seed)
    st = np.array(res.pop('_status_seq'), dtype=object)
    t, s = R['t'], R['s']
    valid = np.ones(len(t), bool)
    valid[t < res['lap_times'][0]] = True
    lp = lap_split(t, s, valid)
    m = metrics(tag, t, s, R['v'], R['steer'], st, lp, kap)
    m['p99_ms'] = res['mpc_ms_mean_p99_max'][1]
    m['max|d|'] = res['flying_lap_lat_err_max'] if 'flying_lap_lat_err_max' in res else res['lat_err_max']
    return m


if __name__ == '__main__':
    L, kap = kappa_fn()
    for a in sys.argv[1:]:
        if a == '--sim':
            print(json.dumps(sim(L, kap), ensure_ascii=False))
        else:
            print(json.dumps(real(a, kap), ensure_ascii=False))
