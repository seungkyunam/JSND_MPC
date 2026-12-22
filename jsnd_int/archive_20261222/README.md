# Archive 2026-12-22 (Jetson cleanup)

Jetson에서 중복 MPC 작업본(`~/JSND_INT`, `~/JSND_MPC`, `~/JSND_MPC_v3`, `~/JSND_MPC_step51`, `~/mpc_check`)을
삭제하기 전에 GitHub에 없던 파일만 모아 둔 사본입니다.

- `JSND_INT/` : `~/JSND_INT`의 run / tests_offline / work_v3 / patches_out (구버전 포함, 참고용)
- `JSND_MPC_vehicle_assets/` : `~/JSND_MPC/mpc-build.vehicle-assets` (vehicle.json 등, gitignore라 미백업이던 것)
- `mpc_check_20261120/` : 11/20 조이스틱·조향 점검 로그
- `JSND_INT_FINAL_extras/` : `~/JSND_INT_FINAL`의 git 밖 파일 스냅샷 (mpc_param_sets, RUNBOOK, joy_steer_check.py)

남은 실차 경로:
- `~/JSND_INT_FINAL` : overlay (racing_stack은 GitHub 브랜치 `jsnd-int-final-racing-stack`), osqp는 `~/JSND_INT_FINAL/pydeps`
- `~/JSND_MPC_vehicle_final` : 이 저장소 (run 스크립트의 `JSND_INT_OVERLAY` 기본값 = `~/JSND_INT_FINAL`)

`~/JSND_INT/pydeps` → `~/JSND_INT_FINAL/pydeps` 로 이동했고 race.launch `mpc_pydeps` 기본값도 바꿨습니다.
노트북 pitwall 패널 설치는 이제 `ssh jsnd@<jetson> 'cat JSND_MPC_vehicle_final/jsnd_int/laptop_pitwall_mpc/install_pitwall_mpc_panel.sh' | bash`.
