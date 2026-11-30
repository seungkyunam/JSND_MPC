# Step 57 — 코너 진입 급감속/정지 원인 수정 (2026-11-30)

## 근거 데이터
- 11_30_1 7p0 실차 로그 `step45_mpc_7p0_20261130_142713.log`(장애물 없음), `..._143715.log`(장애물). 11_30_1 bag 없음.
- 14:27: 정상 랩 5.26~5.43 s, 느린 랩 9.4 / 16.5 s. STOP 전부 s≈7~10(최급 코너 κ=1.12 진입).
- 14:37: 경로 전환(GB_TRACK→TRAILING→OVERTAKE) 매 랩 s≈1~2, `trailing_without_target` — 이번 수정 범위 밖.

## 원인 (감속 제약)
- VESC 전류제동(brake_current_max 10 A, 무변경) 실측 감속 p50 2.0 / p90 2.5~2.9 m/s², τ≈0.25~0.3 s.
- MPC 계획은 max_decel 5.0, τ 0.12 → 코너2 진입 과속(+0.4 m/s) → braking_recovery → `nonlinear_braking_envelope_violation`/`tracking` STOP 연쇄 → 소프트 STOP → 코너 내 정지.
- 추가: `_geometry_caps`가 `max(brake_lead_s, speed_response_tau_s)*v`로 cap을 앞당기고, setpoint 변환도 τ·a를 더함 → τ 이중 보상(τ=0.25면 cap이 ~0.75 m 일찍 하강).
- PF/Frenet: 로그상 징후 없음(bag 없음, 완전 배제 불가). OSQP/deadline: 과속 상황의 후속 결과.

## 변경
- `mpc_profile_obstacle_1s.yaml`: `mpc_max_decel_mps2 3.0`, `mpc_speed_response_tau_s 0.25`, `mpc_brake_lead_s 0.10`(0.08), `mpc_cap_lead_uses_tau false`.
- `integrated_mpc.py`/`configuration.py`: `cap_lead_uses_tau`(기본 True=기존 동작).
- `controller_manager.py`: 최종 차량 불변식 `speed_response_tau_s` .12 → .25.
- 무변경: VESC 전류·ERPM, 조향 0.4 rad / 3.2 rad/s, 횡가속 4.5, E-stop/TTC.

## 시뮬 (jsnd_int/run/step57, 11_30_1, τ0.28 / dec2.8 / 조향지연 100 ms / 위치잡음 0.03 m)
| 설정 | 랩 | 횡오차 최대 | 엔벨로프 STOP |
|---|---|---|---|
| 기존 | 4.90 s | 0.61 m | 있음 |
| Step 57 | 4.82~4.86 s | 0.12 m | 0 |
- 공격적 q_speed 35 / r_accel 0.03 / lateral_fraction 0.92: −0.02~0.04 s, p99 22 ms(>20 ms 마감), STOP·횡오차 증가 → 기각.
- `mpc_accel_jerk_mps3`, `mpc_cmd_accel_lead_mps`는 lap_sim이 Controller에 전달하지 않아 미검증·무변경.
- 이론 최소(점질량, ay 3.8, dec 3): 4.6 s. 과거 sim-실차 차이 ~0.4 s → 실차 기대 5.0~5.2 s.

## 상태 / 복구
- Jetson `~/JSND_INT_FINAL` 반영(controller symlink, 재빌드 불필요), 실차 미구동.
- 백업 `~/JSND_backups/step57_decel_fix_20261130_145345` (`RESTORE.txt`).
