"""Read-only consistency check of the non-uniform preview grid in IntegratedMPC.

For each preview_grid_power: build the vehicle config exactly as lap_sim_final does,
solve on a real 11_30_1 local window and check that the SAME period array drives
(1) the discretised model, (2) the steering-rate constraint, (3) the objective weights.
"""
import sys
import numpy as np
sys.path.insert(0, '/home/jsnd/JSND_MPC_vehicle_final/jsnd_int/run/step57')
import lap_sim_final as L

POWERS = (1.0, 1.5, 2.0, 3.0)
for power in POWERS:
    c, p = L.build('mpc', '7p0', {'mpc_preview_grid_power': power}, 50)
    m = c.lateral_mpc
    cfg = m.config
    T = m.periods
    print(f'\n=== power {power}: N={cfg.horizon} dt={cfg.dt} preview_dt={cfg.preview_dt:.5f} '
          f'r_rate={cfg.r_rate} time_scaled={cfg.time_scaled_objective}')
    print('  periods ms :', np.round(1e3*T, 2).tolist())
    print(f'  sum={T.sum():.6f} s  min preview stage={1e3*T[1:].min():.2f} ms  max={1e3*T.max():.1f} ms  '
          f'stages<dt: {int(np.sum(T[1:] < cfg.dt))}')
    ok = {}
    ok['sum=1.0s'] = abs(T.sum()-1.0) < 1e-9
    ok['end_times'] = np.allclose(m.end_times, np.cumsum(T)) and np.allclose(m.node_times[1:], m.end_times)
    # cost weights
    scale = T/.05
    ok['state_w~dt'] = np.allclose(m.state_weights[:-1, 0], cfg.q_position*scale[:-1]) and \
        np.isclose(m.state_weights[-1, 0], cfg.q_position*scale[-1]*cfg.terminal_scale)
    hb = m.h_base - m.d.T @ (cfg.r_rate*m.rate_weights[:, None]*m.d)
    ok['input_w~dt'] = np.allclose(np.diag(hb)[0::2], cfg.r_accel*scale) and np.allclose(np.diag(hb)[1::2], cfg.r_steer*scale)
    ok['rate_w~1/dt'] = np.allclose(m.rate_weights, .05/T)
    ok['speed_rows'] = np.allclose(m.matrix.toarray()[3*cfg.horizon:, 0::2],
                                   np.tril(np.tile(T, (cfg.horizon, 1))))
    # solve on a real window at speed and check model/rate against the result
    s0 = 8.0                                  # corner-2 entry on 11_30_1
    i = int(s0/L.WP_DIST+.5)
    wp = L.local_wpnts(s0)
    state = np.array([L.GB[i, 0], L.GB[i, 1], L.GB[i, 6], 2.6])
    prev = float(np.arctan(cfg.wheelbase*L.GB[i, 5]))
    r = m.solve(state, wp, prev)
    print('  solve:', r.status, f'{1e3*r.elapsed_s:.1f} ms')
    if r.controls is not None:
        u, P = r.controls, r.predicted
        dd = np.diff(np.r_[prev, u[:, 1]])
        ok['rate<=rate*T_k'] = bool(np.all(np.abs(dd) <= cfg.max_steer_rate*T+1e-6))
        # nonlinear forward Euler with the same periods reproduces the prediction
        x = np.r_[state[:2], state[2], state[3]].astype(float)
        roll = [x.copy()]
        for k in range(cfg.horizon):
            a, dl = u[k]
            nx = x.copy()
            nx[0] += T[k]*x[3]*np.cos(x[2]); nx[1] += T[k]*x[3]*np.sin(x[2])
            nx[2] += T[k]*x[3]*np.tan(dl)/cfg.wheelbase; nx[3] += T[k]*a
            x = nx; roll.append(x.copy())
        ok['model=Euler(T_k)'] = np.allclose(np.array(roll), P, atol=1e-6)
        # reference samples are spaced by the same periods (trapezoid of reference speeds)
        ref = r.reference
        step = np.linalg.norm(np.diff(ref[:, :2], axis=0), axis=1)
        expect = np.maximum(.05, .5*(ref[:-1, 3]+ref[1:, 3]))*T
        ok['ref_spacing~T_k'] = bool(np.all(step <= expect+1e-6))
        # linearised condensed model error vs nonlinear rollout (validity of LTV over long stages)
        print('  |pred-ref| xy max m:', round(float(np.max(np.linalg.norm(P[:, :2]-ref[:, :2], axis=1))), 3),
              ' last stage ds m:', round(float(step[-1]), 3))
    print('  checks:', {k: bool(v) for k, v in ok.items()})
