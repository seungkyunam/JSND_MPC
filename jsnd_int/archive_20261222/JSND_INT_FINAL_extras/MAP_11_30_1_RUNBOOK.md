# 11_30_1 매핑 → 레이스라인 → MPC 실행 절차 (Jetson)

## 0. 실행 중인 레이스 스택 종료
기동한 터미널에서 Ctrl-C. 없으면: `pkill -INT -f "ros2 launch stack_master race.launch.xml"`
확인: `pgrep -af "vesc_driver_node|joy_node|race.launch"` → 아무것도 안 나와야 함

## 1. 매핑 (새 터미널, 기본 ~/JSND 환경 — JSND_INT_FINAL을 source하지 말 것)
    ros2 launch stack_master mapping.launch.xml map:=11_30_1 steer_axis:=0
- joy_node는 launch가 직접 띄운다 → `ros2 run joy joy_node`를 따로 실행하지 말 것
- LT를 누르고 있으면 1.0 m/s 전진, 놓으면 정지. 조향은 왼쪽 스틱 좌우. 후진, A, RB는 동작하지 않음
- 바퀴를 띄운 상태에서 조향 방향부터 확인: `ROS_DOMAIN_ID=173 python3 ~/JSND_INT_FINAL/joy_steer_check.py`

## 2. RViz (노트북, domain 173)
    pitwall          # 전체 설정 pitwall.rviz (race:=true 금지 — /map_carto와 2D Goal Pose가 없음)

## 3. 저장
한 바퀴를 돌아 출발점에서 정지 → RViz "2D Goal Pose"로 맵 아무 곳이나 클릭 → finish_map 로그 확인 → Ctrl-C
    ls ~/JSND/src/racing_stack/stack_master/maps/11_30_1/   # 11_30_1.pbstream .png .yaml

## 4. 새 맵 폴더를 ~/JSND install에 등록 (stack_master만, symlink)
    cd ~/JSND && colcon build --symlink-install --packages-select stack_master && source install/local_setup.bash

## 5. 맵 정리
    cd ~/JSND/src/racing_stack/stack_master/scripts
    python3 clean_map_png.py 11_30_1 --preview      # 종료 코드 1 = 경고. 11_30_1_clean_preview.png 확인
조절 옵션: --smooth 2 --min-hole 0.5 --free-thresh 205 (원본은 11_30_1_raw.png로 보존)

## 6. 레이스라인 + 섹터 (matplotlib 창이 뜨므로 화면이 필요: Jetson 모니터 또는 ssh -X)
    ros2 launch stack_master raceline_generator.launch.xml map:=11_30_1 show_plots:=true
결과: maps/11_30_1/global_waypoints.json, speed_scaling.yaml, ot_sectors.yaml

## 7. JSND_INT_FINAL에 반영 (stack_master만 빌드)
    cp -r ~/JSND/src/racing_stack/stack_master/maps/11_30_1 ~/JSND_INT_FINAL/src/racing_stack/stack_master/maps/
    cd ~/JSND_INT_FINAL && source ~/JSND/install/setup.bash && \
      colcon build --base-paths src --packages-select stack_master --symlink-install
    ls -la ~/JSND_INT_FINAL/install/stack_master/share/stack_master/maps/11_30_1/

## 8. MPC 주행 (lowspeed부터, PF 초기 자세는 RViz 2D Pose Estimate)
    export JSND_INT_OVERLAY=$HOME/JSND_INT_FINAL
    bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_run.sh mpc 11_30_1 lowspeed     # 이후 3p0 / 5p0 / 7p0
기록 (다른 터미널, 스택 기동 후):
    export JSND_INT_OVERLAY=$HOME/JSND_INT_FINAL
    bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_rec.sh mpc
    # 종료: tmux send-keys -t rec C-c; sleep 2; tmux kill-session -t rec
상태 점검 (읽기 전용): `bash ~/JSND_MPC_vehicle_final/jsnd_int/run/step45_check.sh mpc`
조작: A=E-stop 래치(`/simple_mux/reset_estop`으로 해제), RB=자율, LB=수동(왼쪽 스틱 조향, 속도 1.0 m/s)
