# 2026-12-03 corner-2 stop fix (bag step45_mpc_20261203_145528)

Applied to `~/JSND_INT_FINAL/src/racing_stack` (backup `~/JSND_backups/corner2_stopfix_20261203_150727`), diff `c2fix.patch`, full files under `files/`.

1. Entry: `mpc_profile_obstacle_1s.yaml` lateral_plan_fraction 0.78->0.72, max_decel 3.0->2.5 (VESC p50 2.0/p90 2.5). Tightening only. Param set `c2fix` (`mpc_param_set.sh c2fix`); `status` reports FAIL vs baseline by design (two keys differ).
2. STOP steering: `Controller._mpc_stop_steering` - while moving and not a hard stop, rate-limited pure pursuit to the local path instead of hold->recenter to 0. Speed ramp unchanged; standstill/hard stop unchanged.
3. Recovery: low-speed (<=0.6 m/s) envelope recovery creep also for `nonlinear_prediction_outside_envelope:*` (measured pose inside envelope). Measured tracking envelope still STOPs.
4. Compute: OSQP time limit 0.020->0.015 s (launch + runtime invariant), deadline 0.020 and dt unchanged: 5 ms left for the nonlinear checks so inexact results are verified within the period.

Tests: `test_c2fix.py` (6) + `~/JSND_INT/tests_offline/test_envelope_recovery.py` (2) pass. `test_mpc_integration.py::test_solver_stop_while_moving_ramps_down_then_zero` expects held steering (intended change); two other tests there already failed before this change.
Analysis scripts: `win.py passes.py burst.py term.py` (input from final_run_20261130_bag/ext.py, gw.py).
