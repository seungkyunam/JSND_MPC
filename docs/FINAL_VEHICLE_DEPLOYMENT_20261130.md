# 실차 최종 배포 기록 (2026-11-30, Jetson)

`docs/FINAL_VEHICLE_TEST_RUNBOOK.md` 절차대로 배포·빌드만 수행했다. 차량 구동, E-stop 해제,
알고리즘·가중치·VESC 제한 변경, 시뮬레이션은 하지 않았다.

## 배포 결과

| 항목 | 값 |
|---|---|
| 기준 브랜치/커밋 | `codex/mpc-real-vehicle-test-final-20261128` / `f719b26` |
| checkout | `~/JSND_MPC_vehicle_final` (기존 `~/JSND_MPC_v3` 저장소의 git worktree) |
| 배포 대상 | `~/JSND_INT_FINAL/src/racing_stack` (`~/JSND_INT/src/racing_stack` `aa8e146`의 `--no-local` clone) |
| stage | `vehicle_final_stage.py check` → `Compatible clean target; 19 files ready` → `apply` (19 files staged, 미커밋) |
| 기존 환경 | `~/JSND`, `~/JSND_INT` 무변경 |

## 백업 경로

- stage 백업: `~/bench_logs/final_stage_backup_20261130_130113`
- 경로 기록: `~/bench_logs/final_stage_last_backup`
- 복구: runbook "비상정지와 복구"의 `vehicle_final_stage.py restore` 후 4개 패키지 재빌드

## 빌드 결과

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/JSND/install/local_setup.bash"
cd "$HOME/JSND_INT_FINAL"
colcon build --base-paths src --packages-select controller spliner state_machine stack_master --symlink-install
```

`Summary: 4 packages finished [21.8s]`. 경고는 `~/JSND/install` 패키지 중복 overlay 안내뿐이다.

## 정적 확인 (무구동)

- MPC: launch가 `control_loop_rate_hz=50`, `mpc_deadline_s=0.020`, `mpc_solver_time_limit_s=0.020` 지정,
  마지막 로드 `mpc_profile_obstacle_1s.yaml`이 `mpc_horizon=10`, `mpc_preview_dt=0.10888888888888888`
  (0.02 + 9×0.10889 = 1.0 s) 고정. 속도 프로파일에는 N/가중치 키 없음.
- `validate_final_vehicle.launch.py`: 정상 조합 통과, `mpc_rate_hz=100`, `mpc_speed_source=jsnd`,
  `mpc_profile=exp2mps` 거부 확인.
- VESC `speed_max: 23250.0` ERPM(≈5.04 m/s) 및 VESC/simple_mux/estop 파일 무변경(주석만 차이).
- osqp 1.1.3 (`~/JSND_INT/pydeps`), stage된 Python `py_compile` 통과.
- 장치: Hokuyo 192.168.0.10 ping 정상, `/dev/input/js0` 있음,
  **`/dev/ttyACM0`(VESC) 미검출** — 구동 배터리/USB 연결 후 launch할 것.
- 배포 시점 race/VESC 스택 및 tmux 세션 없음.

## 사용 가능한 맵

`11_16_3`, `11_18_4`, `11_18_5`, `11_18_6`(기본), `8437`, `retest0`, `retest1`, `test_0`, `test0`, `test1`, `test2`

## 실행 명령어

모든 터미널에서 먼저:

```bash
export JSND_INT_OVERLAY="$HOME/JSND_INT_FINAL"
```

주행 시작 (터미널 1, foreground):

```bash
bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_run.sh pp 11_18_6 lowspeed    # PP 먼저
bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_run.sh mpc 11_18_6 lowspeed   # MPC 최초는 lowspeed
# step45_run.sh <pp|mpc> <맵> <lowspeed|1p5|2p25|3p0|4p0|5p0|6p0|7p0|8p0|9p0|10p0>
```

검사·기록 (터미널 2, RB 전):

```bash
bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_check.sh mpc   # FINAL CONFIG CHECK: PASS
bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_rec.sh mpc     # tmux rec → ~/bench_logs/bags/step45_mpc_*
```

PF 초기 자세·상태 확인 후 운영자가 직접 `/simple_mux/reset_estop` 호출 및 RB 선택.

종료:

```bash
tmux send-keys -t rec C-c; sleep 3; tmux kill-session -t rec
# 주행 스택: 터미널 1에서 Ctrl+C
ros2 bag info ~/bench_logs/bags/<bag_디렉터리>
```

비상시 조이스틱 A 또는 물리 E-stop.
