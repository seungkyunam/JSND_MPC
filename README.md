# JSND MPC

최종 실차 c2fix LTV-MPC를 공식 실행 소스로 사용하는 ROS 2 워크스페이스다. 현재 개발 기준은 Ubuntu 22.04와 ROS 2 Humble이며, NUC에서는 설치된 ROS 배포판을 `ROS_DISTRO`로 지정한다.

## test0 오프라인 시뮬레이션 (MPC 실험용)

Ubuntu/Linux의 Python 3.10 이상에서 실행합니다. Jetson, ROS 2, colcon, RViz 없이
저장소에 포함된 test0 맵과 실제 MPC 컨트롤러를 이용해 랩타임·횡오차·계산시간을
측정합니다. 맵/실차 설정은 변경하지 않으며, 장애물 없는 트랙만 지원합니다.

최초 1회:

```bash
git clone -b mpc-refactor https://github.com/seungkyunam/JSND_MPC.git
cd JSND_MPC
python3 -m venv .venv-test0   # Ubuntu에서 venv가 없으면 sudo apt install python3-venv
.venv-test0/bin/python -m pip install -r requirements-test0.txt
```

실행 (별도 activate / ROS source 불필요):

```bash
./test0.sh
./test0.sh --horizon 20 --prediction-s 1.0 --rate 50 --laps 10 --output sim-results/n20_50hz.json
./test0.sh --horizon 10 --prediction-s 2.0 --rate 75 --laps 10 --output sim-results/n10_75hz.json
./test0.sh --help
```

| 옵션 | 의미 | 기본값 |
|---|---|---|
| `--horizon` | 미래 예측 단계 수 N (2~100) | 10 |
| `--prediction-s` | 전체 예측시간 [초] | 1.0 |
| `--rate` | 제어주파수 [Hz]: 25, 50, 75, 100 | 50 |
| `--grid-power` | 비균일 예측 격자 지수 (1~3) | 1.5 |
| `--laps` | 측정 랩 수 (워밍업 1랩 별도) | 10 |
| `--seed` | 위치 노이즈 난수 시드 | 0 |
| `--max-time` | 최대 가상 주행시간 [초] | 180 |
| `--output` | 결과 JSON 경로 (미지정 시 표준 출력만) | 없음 |

첫 MPC 단계는 제어주기 1/rate, 이후 N-1개 단계의 평균 간격은
(prediction-s - 1/rate)/(N-1)입니다. 기본 비균일 격자에서는 간격이
뒤쪽으로 커집니다. 변경한 주파수에 맞춰 계산 deadline은 1/rate, OSQP
제한시간은 그 75%로 설정합니다. 동일한 위치 노이즈 0.03 m, 조향 지연 목표
100 ms(제어 tick 단위로 반올림하여 실제 적용값 출력), VESC 제한
23250/4614 ≈ 5.04 m/s, 7p0 설정을 유지합니다. 계산시간과 deadline 초과는
CPU/라이브러리 버전/부하에 따라 달라질 수 있습니다.

기본 실행은 기존 c2fix 10랩 baseline 조건을 재현합니다. 결과에는 완료 여부,
측정 랩타임, 횡오차, STOP, 계산시간 및 적용 옵션/의존성 버전이 JSON으로
기록됩니다. 제한시간 내 요구 랩을 완료하지 못하면 partial JSON과 종료 코드
2를 반환합니다. 결과 확인 없이 미완주를 성공으로 간주하지 않습니다.
이 실험은 수치 시뮬레이션이며 실차 검증이나 ROS/RViz 주행을 대체하지 않습니다.
실제 ROS 기반 시각 주행은 기존 `./sim.sh test0`를 사용합니다.
이 실험 옵션은 ROS 실차 실행에 반영되지 않습니다.

## 로컬 GUI (권장)

기존 ROS 2 환경이 설정된 **Jetson 또는 NUC**에서 새 폴더에 클론합니다. 기존 실차 폴더는 그대로 둡니다.

```bash
git clone -b mpc-refactor https://github.com/seungkyunam/JSND_MPC.git JSND_MPC_test
cd JSND_MPC_test
bash gui.sh
```

브라우저에서 **http://127.0.0.1:8765**를 열면 됩니다. Jetson이 화면 없는 장치인 경우 노트북 터미널에서 `ssh -L 8765:127.0.0.1:8765 사용자@Jetson_IP`로 접속한 뒤 Jetson 셸에서 위 명령을 실행하고 노트북 브라우저의 같은 주소를 엽니다. GUI는 로컬 주소에만 바인딩합니다. 기본 ROS_DOMAIN_ID는 173이며 기존에 지정된 값이 있으면 유지합니다.

1. 첫 실행은 **빌드** 버튼을 누르고 정상 종료 로그를 확인합니다. 기존에 의존성이 설치되었다면 의존성 설치 버튼은 누르지 않습니다. 기존 test0는 바로 선택 가능합니다.
2. 매핑은 **새 맵 이름 → 매핑 시작** (joy도 같이 실행) → 현장에서 조건 확인 후 잠금 해제 요청 → 왼쪽 스틱 전후진, 오른쪽 조향.
3. 정차 및 A 잠금 후 **맵 저장**. PNG/YAML/pbstream 및 저장 로그 확인 → **매핑/Joy 종료** → **소스에 맵 보존**. 필요시 빌드. 맵 정리는 선택 사항으로 새 맵에서만 원본/미리보기를 비교 후 적용합니다. 보수적 정리로 기존 장애물/미지 셀을 자유공간으로 바꾸지 않습니다.
4. **레이싱라인 생성** → waypoint/sector 3개 파일 확인 → 생성기 종료 → 생성 파일 소스에 보존. **실차 스택 시작** 또는 **시뮬레이션** (동시 사용 금지).
5. 실차는 기존 잠금/재승인 절차대로 현장에서 조이스틱 RB로 출발, A 및 물리 구동 차단으로 정지합니다. GUI에는 직접 주행명령 기능이 없습니다. 소프트웨어 정지 잠금 요청은 물리 E-stop을 대체하지 않습니다. 전체 프로세스 종료 전에 반드시 정차/구동 차단.
6. **MPC 파라미터**: 모든 스택 종료 상태에서 목적함수 가중치와 주요 제한값을 변경·저장한 후 다음 실행에 반영. 설정 변경은 시뮬레이션에서 먼저 검증합니다. 로그의 성공/실패 및 실제 적용값을 확인합니다.

GUI는 Python 표준 라이브러리(추가 웹 서버 설치 불필요), 선택적 맵 정리는 기존 환경의 Pillow/NumPy/SciPy를 사용합니다. RViz는 실행 호스트의 디스플레이/SSH X11 환경이 필요합니다. 브라우저를 닫아도 스택은 계속 실행됩니다. 기존 터미널에서 스택을 중복 실행하지 마세요. GUI 오프라인 테스트: `python3 -m unittest discover -s gui -p 'test_*.py'`. 실제 Jetson ROS·장치·조이스틱 검증은 필요합니다.

## Claude / 실차 운영 빠른 시작

Claude는 이 README와 현재 브랜치의 실제 스크립트를 먼저 확인하고, 기존 Jetson 환경을 보존하면서 아래 순서로 사용자를 안내한다. 추가 리팩토링은 요청 없이는 하지 않는다. 기존 작업 폴더에 미커밋 변경이 있으면 덮어쓰지 않는다.

1. 최초: `git clone -b mpc-refactor https://github.com/seungkyunam/JSND_MPC.git JSND_MPC_test` 후 `cd JSND_MPC_test`. 기존 클론은 상태 확인 후 `git pull --ff-only`.
2. 기존 ROS 배포판과 Python 환경을 확인하고 `source /opt/ros/$ROS_DISTRO/setup.bash`, `export ROS_DOMAIN_ID=173`, `colcon build --symlink-install --parallel-workers 2`, `source install/setup.bash`. 모든 터미널에 동일한 환경 적용. 아래 Jetson 검증 절차를 먼저 수행한다.
3. 맵핑: 터미널 1 `ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0` (발행자 하나만), 터미널 2 `./mapping.sh track01`. 바퀴를 띄워 센서와 조작을 확인한다.
4. 두 스틱 중립, 버튼 해제, 최신 joy/odom, 잠금 2초 및 정차 1초 이상 확인 후 터미널 3에서 `ros2 service call /simple_mux/reset_estop std_srvs/srv/Trigger '{}'`. 승인 후 host none 및 정지 확인. 왼쪽 스틱 전후진 ±1 m/s, 오른쪽 스틱 조향, A 정지 잠금. LT/RB 불필요. 방향 전환 전 완전히 정차. 물리 차단 장치 준비.
5. 정차 및 A 잠금 후 `./save_map.sh track01` 한 번 실행. 저장 완료 확인 후 맵핑/별도 joy 종료. `./waypoint.sh track01` 실행 및 지도/경로 파일 확인. install에만 생성된 맵은 재빌드 전 소스에 복사.
6. `./race.sh track01` 실행. 아래 자율주행 안전 검증 및 정차 상태 재승인 후 RB로 자율주행. RB를 놓아도 계속 주행하며 A로 정지한다. 종료는 물리 구동 차단 후 `./stop.sh`.
7. MPC 튜닝: `stack_master/config/mpc.yaml`의 Objective 및 기타 항목을 수정하고 노드 재실행 후 적용값 확인. 하드웨어 보정은 `stack_master/config/vehicle.yaml`. `./rviz.sh`, `./record.sh`, `./sim.sh track01` 사용 가능(실차와 시뮬 동시 실행 금지).

실제 Jetson 빌드, VESC 후진 펌웨어, 조이스틱 축 및 통신 단절 동작은 현장에서 확인해야 한다. 아래 상세 안전 절차를 생략하지 않는다.

## Jetson 실차 테스트 준비

기존 실차 폴더와 가상환경을 보존한다. 새 터미널에서 기존 Jetson의 ROS 2, Python 환경과 DDS 설정을 그대로 사용하되 이전 프로젝트의 `install/setup.bash`는 로드하지 않는다. 기존 환경에 의존성이 있으면 `./setup.sh`로 재설치하지 않는다. 노트북의 빌드 산출물과 x86 바이너리는 복사하지 않는다.

```bash
git clone -b mpc-refactor https://github.com/seungkyunam/JSND_MPC.git JSND_MPC_test
cd JSND_MPC_test
git log -1 --oneline
source /opt/ros/${ROS_DISTRO:?기존 ROS 배포판을 먼저 설정하세요}/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
ros2 pkg prefix stack_master
ros2 pkg prefix controller
head -1 install/controller/lib/controller/controller_manager
python3 -c 'import rclpy, osqp, scipy, controller.controller_manager, controller.mpc.optimization; print(osqp.__version__)'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q controller/test/test_c2fix_runtime_baseline.py stack_master/test/test_race_runtime.py
```

두 패키지가 새 작업공간을 가리켜야 한다. 위 첫 줄 출력의 Python이 `python3`와 다르면 해당 인터프리터로도 import를 확인한다. 기존 OSQP가 별도 경로에 있으면 기존 Jetson에서 쓰던 PYTHONPATH를 모든 터미널에 동일하게 적용한다. OSQP 1.x, 장치 권한, `vehicle.yaml`의 LiDAR IP·VESC 포트·조향 보정값과 기존 실차 설정을 대조한다. 오류나 불일치가 있으면 주행을 보류한다.

## 새 환경 설치

```bash
git clone -b mpc-refactor https://github.com/seungkyunam/JSND_MPC.git JSND_MPC
cd JSND_MPC
./setup.sh
```

`setup.sh`는 선택된 ROS 2 환경을 불러오고 rosdep, Python 의존성, colcon 빌드를 순서대로 실행한다. 모든 실행 스크립트는 저장소 절대 위치를 스스로 계산하며 사용자 이름에 의존하지 않는다.

## 맵핑

기존 test0로 주행할 때는 생략한다. 새 맵은 사용하지 않은 이름을 정한다. 각 터미널에서 저장소 루트로 이동하고 ROS 환경과 `source install/setup.bash`를 적용한다.

```bash
ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0  # 터미널 1, /joy 발행자는 하나만
./mapping.sh track01     # 터미널 2
```

### 맵핑 조작 및 재승인

**시작할 때는 정지 잠금 상태다.** 물리 차단 장치를 준비하고 바퀴를 띄운 채 첫 시험을 한다. `ros2 topic echo /joy`로 패드 축과 버튼을 확인한다. 두 스틱을 중앙에 놓고 모든 버튼을 뗀다. /joy와 /vesc/odom이 정상이고 바퀴가 1초 이상 정지한 상태에서 잠금 후 2초 이상 기다린 뒤 터미널 3에서 승인한다.

```bash
ros2 service call /simple_mux/reset_estop std_srvs/srv/Trigger '{}'
ros2 topic echo --once /simple_mux/active_host
```

성공 후 중립에서 host는 none이다. 이제 **트리거나 LB를 누르지 않고 스틱만 움직이면 구동된다.** 공통 MUX의 안내에 나오는 RB 승인은 맵핑에 사용하지 않는다.

| 입력 | 맵핑 동작 |
|---|---|
| 왼쪽 스틱 위·아래 (axes[1]) | 전진·후진 비례 제어, 기본 한도 ±1.0 m/s |
| 왼쪽 스틱 중립 | 속도 명령 0, 정차 중에도 조향 가능 |
| 오른쪽 스틱 좌·우 (axes[3]) | 비례 조향, 중립에서 중앙 복귀 |
| A (buttons[0]) | 비상 정지 및 잠금 |
| RB, LT | 자율주행 전환 및 구동 기능 없음 |

두 축 모두 /joy 기준 중앙 10%를 무시하고 나머지 구간을 선형 변환한다. /joy 또는 /vesc/odom 입력이 0.2초 이상 끊기거나 오래된 입력이 들어오면 정지 잠금을 요청한다. **A를 놓거나 통신이 복구돼도 중립에서 위 서비스로 다시 승인해야 한다.** 중립 복귀만으로 정지한 경우에는 재승인 없이 움직일 수 있다.

실차에서는 /vesc/ackermann_cmd의 부호와 바퀴 방향, 조향 방향, 중립 정지, A, 패드 연결 해제와 재연결을 모두 확인한다. ROS 드라이버는 음수 ERPM과 방향 전환 제동을 지원한다. 실제 VESC 펌웨어의 후진 허용 여부와 수신기 단절 시 마지막 입력을 계속 송신하는지는 장치별로 확인한다. 정지하지 않으면 물리 차단 후 주행을 중단한다. 방향을 바꿀 때는 먼저 중립에서 완전히 정차한다.

맵 저장은 정차하고 A로 잠근 뒤 터미널 3에서 `./save_map.sh track01`을 한 번만 실행한다.

저장 명령은 /goal_pose로 활성 세션에 종료 요청만 보낸다. 파일명은 mapping 시작 인자가 결정한다. 저장 및 재빌드 로그와 `install/stack_master/share/stack_master/maps/track01/`의 pbstream·png·yaml을 확인한다. 맵핑과 별도 joy_node를 종료한 뒤 `./waypoint.sh track01`을 실행한다. global_waypoints.json, speed_scaling.yaml, ot_sectors.yaml까지 확인한다. 새 맵이 install에만 있으면 재빌드 전에 같은 이름의 새 소스 폴더 `stack_master/maps/track01/`로 복사한다.

## 자율주행 및 종료

```bash
./race.sh test0          # 실차 MPC 스택 준비
./rviz.sh                # RViz/pitwall
./record.sh              # 핵심 토픽 rosbag 기록
./stop.sh                # 정차 후 관리 중인 프로세스에 SIGINT 전송
```

실차와 시뮬레이션(`./sim.sh test0`)을 동시에 실행하지 않는다. race는 joy_node를 직접 실행한다. 물리 E-stop을 준비하고 바퀴를 띄워 다음을 먼저 확인한다.

1. 별도 터미널에서 `ros2 param get /simple_mux safety_mode`가 True이고 `ros2 topic echo --once /simple_mux/active_host`가 estop이며 `/vesc/ackermann_cmd` 속도가 0인지 확인한다. /joy 발행자는 하나여야 한다. /scan, /vesc/odom, /car_state/odom, /global_waypoints와 RViz 위치도 확인한다.
2. 모든 버튼을 놓고 정차 상태와 최신 /joy 및 휠 odom을 유지한다. 래치 후 2초 이상, 정차 1초 이상 지난 뒤 `ros2 service call /simple_mux/reset_estop std_srvs/srv/Trigger '{}'`를 실행한다. 승인 후 host는 none이고 계속 정지해야 한다.
3. LB를 누르는 동안 수동 운전한다. **RB를 새로 한 번 누르면 자율주행이 유지된다. RB를 놓아도 정지하지 않는다.** A로 정지하고 다시 승인하기 전까지 출력이 0인지 확인한다. 조이스틱 입력 소실 시에도 정지해야 한다. 어느 점검이든 실패하면 지상 주행을 중단한다.
4. 두 모드 모두 기본 TTC 자동 정지는 꺼져 있다. 물리 차단 장치를 항상 사용할 수 있게 한다. 종료 시 먼저 차량을 정지시키고 구동을 차단한 뒤 `./stop.sh`를 실행한다. 이 스크립트는 비상제동을 수행하지 않는다.

## 설정

- `stack_master/config/mpc.yaml`: horizon, 모델, 목적함수, 제약조건, OSQP, 제동·복구 등 MPC 전용 값
- `stack_master/config/vehicle.yaml`: 실차 VESC, 조향, LiDAR, IMU 하드웨어 캘리브레이션
- `stack_master/config/SIM/vehicle_config.yaml`: 시뮬레이터 차량 설정
- `stack_master/maps/<map>/`: 지도, 웨이포인트, sector 설정

`race.launch.xml`은 controller.yaml, dynamic_controller.yaml(추종 값 덮어쓰기), mpc.yaml 순으로 읽는다.

## MPC 구조

- `controller.py`: 제어 주기 orchestration, 명령 변환, 임시 PP 기반 저속 복구
- `model.py`: 차량 모델과 선형화
- `reference.py`: 참조 경로 기하 계산
- `optimization.py`: 미래 상태 예측과 OSQP LTV-MPC
- `safety.py`: 구성 검증과 STOP 요청 타입
- `config.py`: ROS 파라미터를 solver 구성으로 변환

PP 전용 제어기와 steering-only MPC는 제거됐다. `controller.py`의 PP 기반 envelope 복구 조향은 안전한 대체 로직의 실차 검증 전까지 의도적으로 유지한다.

## 회귀 검증

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=controller:$PYTHONPATH \
  python3 -m pytest -q controller/test/test_c2fix_runtime_baseline.py
python3 controller/test/run_c2fix_test0_baseline.py --output /tmp/test0_check.json
```

기준 결과는 `docs/validation/c2fix_baseline/test0_10lap.json`, 분석과 삭제 근거는 `docs/MPC_REFACTOR_ANALYSIS_20261221.md`에 있다. 실제 LiDAR/VESC, joystick, E-stop, mapping/localization 검증은 하드웨어가 필요하다.

## NUC 이전

NUC의 OS와 ROS 버전은 미리 가정하지 않는다. 지원되는 ROS 2를 설치한 뒤 `ROS_DISTRO=<distro> ./setup.sh`를 사용한다. x86_64에서 OSQP/SciPy wheel 가용성을 확인하고, 센서 장치 권한과 joystick/LiDAR/VESC 포트를 실차에서 검증한다.
