# c2fix_A (2026-12-03)

c2fix (corner-2 stop fix, `064e082`; real run 7p0: 7 laps avg 5.552 s, no repeated stops) **plus only
the four candidate-A keys** in `mpc_profile_obstacle_1s.yaml`. All c2fix code and parameters unchanged
(lat_frac 0.72, decel 2.5, STOP PP steering, prediction-envelope creep, OSQP 15 ms).

| key | c2fix | c2fix_A |
|---|---|---|
| mpc_brake_lead_s | 0.10 | 0.05 |
| mpc_cmd_max_lead_mps | 0.5 (mpc_car.yaml) | 0.8 |
| mpc_cmd_accel_lead_mps | 1.2 | 2.0 |
| mpc_accel_jerk_mps3 | 20 (mpc_car.yaml) | 40 |

Files go to `~/JSND_INT_FINAL/mpc_param_sets/`. No rebuild (install config is a symlink); takes effect
on the next launch. Switch only while the stack is stopped (the script refuses otherwise).

```
bash ~/JSND_INT_FINAL/mpc_param_sets/mpc_param_set.sh c2fix_A   # candidate A on top of c2fix
bash ~/JSND_INT_FINAL/mpc_param_sets/mpc_param_set.sh c2fix     # back to c2fix
bash ~/JSND_INT_FINAL/mpc_param_sets/mpc_param_set.sh status 7p0
```

Check (offline, copy of config dir): c2fix_A -> only the 4 keys differ from c2fix, invariant PASS;
c2fix -> PASS. `effective_params.py` now recognises c2fix/c2fix_A (reference c2fix) and expects the
15 ms OSQP limit that c2fix put in race.launch.xml and controller_manager.
