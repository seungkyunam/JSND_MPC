# 후보 A 실차 적용 준비 (2026-12-03, 실차 미구동)

근거: `docs/REAL_VS_SIM_TUNING_20261203.md` 후보 A. 실차 코드·launch·실행 스크립트 무변경.
Jetson 배치: `~/JSND_INT_FINAL/mpc_param_sets/` (이 저장소 사본: `jsnd_int/run/candA_switch_20261203/`).
백업: Jetson `~/JSND_backups/candA_prep_20261203_144727/` (해시 `backup_SHA256SUMS`). 준비 후 활성 세트 = baseline.

## 변경 (두 세트의 유일한 차이, `mpc_profile_obstacle_1s.yaml`)
| 키 | baseline | candA |
|---|---|---|
| mpc_brake_lead_s | 0.10 | 0.05 |
| mpc_cmd_accel_lead_mps | 1.2 | 2.0 |
| mpc_cmd_max_lead_mps | 0.5 (mpc_car.yaml) | 0.8 |
| mpc_accel_jerk_mps3 | 20 (mpc_car.yaml) | 40 |

물리 한계·안전 기능 동일: 감속 3.0, 횡가속 4.5, 가속 5.0, 조향 0.4 rad/3.2 rad/s, lateral_plan_fraction 0.78,
N=10, 1 s, 50 Hz, safety_mode, E-stop, VESC.

## 전환
`mpc_param_set.sh candA|baseline` = 세트 파일을 `stack_master/config/mpc_profile_obstacle_1s.yaml`로 복사
(install은 src 심링크 → 재빌드 불필요, 다음 기동부터 반영). 스택 실행 중이면 거부, `switch.log`에 시각 기록.
`status [profile]` = launch 순서로 병합한 실효값, 4개 키 외 차이·최종 불변식 위반 시 FAIL. `live` = 실행 중 노드 값 읽기.

## 덮어쓰기 확인
- 로드 순서: controller.yaml → dynamic_controller.yaml → mpc_car.yaml → mpc_profile_<속도>.yaml →
  mpc_profile_obstacle_1s.yaml → race.launch 고정 param. 고정 param에 4개 키 없음.
- 격리 도메인 99에서 controller_manager 단독 실행(VESC 없음): lowspeed·7p0 모두 후보 A 값 로드, 최종 불변식 통과,
  런타임 `ros2 param set`은 "Lateral/MPC parameters require node restart"로 거부.

## 실행
```bash
bash ~/JSND_INT_FINAL/mpc_param_sets/mpc_param_set.sh candA          # 스택 정지 상태
export JSND_INT_OVERLAY=$HOME/JSND_INT_FINAL
bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_run.sh mpc 11_30_1 lowspeed   # 저속 검증 후 7p0
# 다른 터미널
bash ~/JSND_INT_FINAL/mpc_param_sets/mpc_param_set.sh live
export JSND_INT_OVERLAY=$HOME/JSND_INT_FINAL
bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_rec.sh mpc
tmux send-keys -t rec C-c; sleep 2; tmux kill-session -t rec       # 기록 종료
bash ~/JSND_INT_FINAL/mpc_param_sets/mpc_param_set.sh baseline      # 되돌리기 (스택 정지 후)
```

## 주의
- 기존 `step45_check.sh`는 tau 0.12를 기대해 현재 설정에서도 FAIL → `mpc_param_set.sh live` 사용.
- bag 이름에 세트 정보 없음 → `switch.log` 시각과 대조.
- 7p0 첫 런은 코너 2(s≈7~9) 횡오차 주의(brake_lead 0.05로 진입 속도 상승).
