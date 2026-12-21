# c2fix LTV-MPC 구조 분석·기준 성능·리팩토링 계획

작성일: 2026-12-21  
대상 브랜치: `mpc-refactor` (`998fb5c` 기준)  
환경: Ubuntu 22.04, ROS 2 Humble, Python 3.10

## 1. 결론

1. 저장소에서 최종 c2fix 실차 코드는 현재 활성 `jsnd_int/racing_stack`이 아니라
   `jsnd_int/run/c2fix_20261203/files`에 실행 당시 전체 파일 스냅샷으로 보관되어 있다.
2. 활성 `jsnd_int/racing_stack`은 c2fix 이전 파라미터와 STOP/복구 로직을 일부 유지한다.
   따라서 현재 활성 소스만 그대로 빌드하면 최종 c2fix 실차 제어기와 다른 결과가 나온다.
3. c2fix 전용 회귀 테스트를 스냅샷 기준으로 격리 실행한 결과는 8개 중 7개 통과,
   1개 실패다. Step57 VESC 응답 보정 이후 코드와 테스트 기대값이 동기화되지 않았다.
4. c2fix 스냅샷으로 `test0`에서 워밍업 1랩과 측정 10랩을 실행한 결과 평균 랩타임
   11.852 s, 횡오차 RMSE 0.0559 m, STOP 5틱, MPC 계산 p99 3.859 ms였다.
5. 리팩토링 전에 c2fix 스냅샷을 공식 runtime tree로 승격하고, 테스트의 기대 동작과
   단일 기준 파라미터를 확정해야 한다.

이번 조사에서는 소스 코드, 제어 알고리즘, 파라미터 및 기존 실험 데이터를 변경하지 않았다.
오프라인 테스트는 `/tmp`에 구성한 임시 사본에서 실행했다.

## 2. 최종 실차 실행 경로

c2fix 기준 실차 명령 흐름은 다음과 같다.

```text
race.launch.xml
  -> perception / tracking
  -> state_machine
  -> /local_waypoints + /behavior_strategy
  -> controller_manager (50 Hz)
  -> Controller.integrated_loop()
  -> IntegratedMPC.solve()
  -> /vesc/high_level/ackermann_cmd
  -> simple_mux
  -> /vesc/ackermann_cmd
  -> ackermann_to_vesc
  -> VESC
```

기준 파일:

- 최종 launch: `jsnd_int/run/c2fix_20261203/files/stack_master/launch/race.launch.xml`
- ROS 노드: `jsnd_int/run/c2fix_20261203/files/controller/controller/controller_manager.py`
- 제어 통합 계층: `jsnd_int/run/c2fix_20261203/files/controller/controller/combined/src/Controller.py`
- MPC solver: `jsnd_int/racing_stack/controller/controller/mpc/integrated_mpc.py`
- c2fix 설정: `jsnd_int/run/c2fix_20261203/files/stack_master/config/mpc_profile_obstacle_1s.yaml`
- 안전 mux: `jsnd_int/racing_stack/stack_master/scripts/simple_mux_node.py`

`controller_manager`는 다음 입력을 모은다.

- `/car_state/odom`: 위치, heading, 종방향 속도, yaw rate
- `/imu/data`: 종방향 가속도 및 yaw rate 보조 정보
- `/car_state/odom_frenet`: `s`, `d`, `vs`, `vd`
- `/behavior_strategy`: 상태, 로컬 경로, 상대차 정보
- `/global_waypoints`: Frenet 변환기와 글로벌 제동 후속 경로
- `/simple_mux/active_host`: 자율주행 engage 및 freshness 확인

50 Hz timer가 `Controller.main_loop()`를 호출하고, c2fix에서는
`lateral_controller=MPC`, `mpc_speed_source=integrated`이므로
`Controller.integrated_loop()`로 진입한다.

## 3. MPC 내부 데이터 흐름과 함수 역할

### 3.1 ROS 및 통합 계층

`controller_manager.py`의 주요 역할:

- `global_wpnts_cb`: Frenet converter 및 Controller 지연 생성, 글로벌 경로 등록
- `behavior_cb`: `WpntArray`를 MPC용 NumPy 경로로 변환하고 상대차 상태 유지
- `odom_cb`, `imu_cb`: 상태·속도·yaw rate·가속도 갱신
- `control_loop`: controller/FTG 선택, output guard 적용, Ackermann 명령 발행
- `mpc_output_guard`: stale odom, mux 비활성, solver STOP 시 fail-closed 처리
- `_publish_mpc_prediction`: 예측 경로 진단 발행

`Controller.py`의 integrated 경로 역할:

- `integrated_loop`: 상태 검증, rear-axle 변환, 지연 예측, trailing cap, solver 호출
- `_mpc_speed_command`: MPC 가속도를 VESC 속도 setpoint로 변환하고 lead/jerk 제한
- `_mpc_trailing_cap`: 이동·정적 상대차에 대한 속도 상한 계산
- `_mpc_stop_steering`: 이동 중 STOP에서 경로를 따라 조향
- `_envelope_recovery_steering`: 저속 heading/prediction envelope 복구
- `_mpc_recenter_steering`: 정지 또는 hard STOP에서 조향 중앙 복귀
- `record_applied_steering`: 실제 발행 조향을 다음 예측과 rate constraint에 피드백

### 3.2 모델과 미래 상태

- 상태: `[x, y, yaw, v]`
- 입력: `[acceleration, steering]`
- 모델: rear-axle kinematic bicycle
- 첫 단계: 실제 제어 주기 0.02 s
- 이후 9단계: 총 예측 시간이 정확히 1초가 되도록 비균일 시간격자 적용
- `pose_prediction.py`: 과거 발행 조향 명령과 odom yaw rate로 0.18 s latency 보정

`integrated_mpc.py`의 `_solve()` 내부에서 참조 궤적 주위의 bicycle model을 매 단계
선형화하고, 입력에 대한 condensed 상태 예측 행렬을 구성한다.

### 3.3 참조 경로와 속도 계획

주요 함수:

- `_append_global_successor`: 로컬 웨이포인트 끝 이후 글로벌 경로 연결
- `_path_geometry`: arc length, heading, curvature 계산
- `_geometry_caps`: 동일 tick의 경로·안전 cap 계산 캐시
- `_geometry_caps_uncached`: 횡가속 cap과 역방향 제동 pass 생성
- `_reference`: 시간격자별 위치·heading·속도·조향 참조 생성

최종 integrated MPC는 waypoint의 기존 레이싱 속도 프로파일을 직접 추종하지 않고 다음의
최솟값으로 속도 상한을 만든다.

- operator profile ceiling
- 곡률 기반 횡가속도 상한
- `lateral_plan_fraction=0.72`가 적용된 계획 상한
- `brake_lead_s=0.10` 선행 제동
- `max_decel=2.5 m/s^2` 역방향 제동 가능 속도
- TRAILING/정적 장애물 safety speed cap
- 알려지지 않은 로컬 경로 끝의 terminal speed 조건

### 3.4 목적함수

현재 목적함수는 다음 항을 포함한다.

- 위치 오차 `q_position`
- heading 오차 `q_heading`
- 진행도/속도 보상 `q_speed`
- 종가속도 `r_accel`
- 조향각 `r_steer`
- 조향 변화량 `r_rate`
- terminal state 가중치
- 비균일 시간격자에 대한 time-scaled objective

목적함수와 상태 예측 행렬 조립은 현재 `_solve()`에 제약조건 및 solver 처리와 함께 들어 있다.

### 3.5 제약조건

- 최대 가속 및 최대 감속
- 최대 조향각
- 단계별 최대 조향 변화율
- operator/곡률/제동 포락선 속도 상한
- 조향을 즉시 풀 수 없는 경우의 reachable steering-speed cap
- 16각형 내부 근사에 의한 비대칭 종·횡 마찰 타원
- 최대 횡가속도
- 최대 tracking 및 heading error
- 음수 속도 금지

QP 해를 얻은 뒤 비선형 bicycle model로 다시 예측하여 coupled acceleration, lateral
acceleration, tracking, heading 및 실제 도달 위치의 braking cap을 재검증한다.

### 3.6 OSQP와 안전·복구

- 고정 sparsity 행렬 및 OSQP workspace 재사용
- primal/dual warm start
- 15 ms solver limit, 20 ms 전체 deadline
- inexact 결과도 모든 선형·비선형 검사를 통과한 경우에만 사용
- 계산 예산 실패 시 최대 0.2 s의 verified-plan continuation
- path handoff 역시 현재 경로에서 모든 안전조건을 다시 검사한 경우에만 continuation
- braking recovery는 제한된 속도 초과를 최대 가능 제동으로 복구
- 입력 오류, unsupported state, 큰 envelope 위반은 즉시 STOP

## 4. 파라미터 적용 순서

c2fix/7p0 실차 기준 적용 순서는 다음과 같다. 뒤의 값이 앞의 값을 덮어쓴다.

1. `stack_master/config/controller.yaml`
2. `stack_master/config/dynamic_controller.yaml`
3. `jsnd_int/racing_stack/stack_master/config/mpc_car.yaml`
4. `jsnd_int/racing_stack/stack_master/config/mpc_profile_7p0.yaml`
5. c2fix `mpc_profile_obstacle_1s.yaml`
6. `race.launch.xml` inline 파라미터

launch가 마지막으로 강제하는 값:

```yaml
mpc_speed_source: integrated
mpc_heading_robust: false
mpc_history_prediction: true
control_loop_rate_hz: 50
mpc_deadline_s: 0.020
mpc_solver_time_limit_s: 0.015
mpc_final_vehicle_config: true
lateral_controller: MPC
```

대표적인 다중 override:

| 파라미터 | 중간값 | 최종 c2fix 값 |
|---|---:|---:|
| horizon | 25 -> 12 | 10 |
| preview dt | 0.05 | 0.1088889 |
| max decel | 5.0 | 2.5 m/s² |
| lateral plan fraction | 0.85 -> 0.78 | 0.72 |
| speed response tau | 0.12 | 0.25 s |
| solver limit | 8/4/20 ms | 15 ms |
| deadline | 15/8 ms | 20 ms |
| speed source | jsnd | integrated |
| max speed | 1.0 | 7.0 m/s |

7p0의 controller ceiling은 7.0 m/s이지만 downstream VESC driver의 23250 ERPM과
4614 gain에 의해 실제 명령 상한은 약 5.039 m/s다.

## 5. 기준선 불일치

활성 `jsnd_int/racing_stack`과 c2fix 스냅샷의 차이:

| 항목 | 활성 스택 | c2fix 스냅샷 |
|---|---:|---:|
| lateral plan fraction | 0.78 | 0.72 |
| max decel | 3.0 | 2.5 m/s² |
| OSQP limit | 20 ms | 15 ms |
| 이동 중 STOP 조향 | hold/recenter | 경로 추종 PP 조향 |
| prediction-envelope 저속 복구 | 없음 | 있음 |

따라서 최종 실차 기준선이 실행 가능한 단일 소스 트리가 아니라 증거 스냅샷으로만 존재한다.
리팩토링 첫 단계는 이 스냅샷을 별도 기준 commit에서 공식 runtime tree로 만드는 것이다.

## 6. 실제 사용 코드와 과거 실험 코드

### 최종 c2fix에서 직접 사용

- `controller_manager.py`
- `combined/src/Controller.py`
- `mpc/integrated_mpc.py`
- `mpc/configuration.py`
- `mpc/pose_prediction.py`
- state machine 및 planner의 `/local_waypoints` 생성 경로
- `simple_mux`, `SafetyGate`, E-stop 및 VESC 변환 경로

### 최종 c2fix에서 선택되지 않는 코드

- `steering_mpc.py`: `mpc_speed_source=jsnd` 전용
- `lateral_mpc.py`: 이전 조향 전용 MPC
- 루트 `controller/`, `stack_master/`: 초기 분리형 시뮬레이션 스택
- `controller/legacy_lateral/`: 복구용 원본
- `mpc_vehicle/`: 이전 Shadow/Bench/Drive 구조
- `final_experiments_20261130/config/source`: 실행 당시 증거 스냅샷
- `mpc_profile_step51_*`, `5p0_pdt10`, `exp2mps`, `final_1s_*`: 실험용 설정
- `mpc_profile_obstacle_1s_laptime_candidate.yaml`, `c2fix_A`: 후보 튜닝

이 파일들은 즉시 삭제하지 않는다. 공식 기준선과 rollback tag가 만들어진 뒤 운영 빌드에서
제외하고 archive로 이동할 후보로 분류한다.

## 7. 오프라인 회귀 테스트

### 7.1 전체 혼합 테스트

활성 `jsnd_int/racing_stack`, c2fix 테스트 및 루트 `controller/test`를 함께 수집한 결과:

```text
215 passed, 46 failed
```

다수 실패는 서로 다른 세대의 controller 패키지와 테스트가 같은 Python 모듈 이름을 공유하여
발생한 충돌이다. 이 결과는 공식 회귀 판정값으로 사용할 수 없으며 테스트 계층 분리가 필요하다.

### 7.2 c2fix 전용 격리 테스트

c2fix 전체 파일을 임시 스택에 덮고 다음 테스트만 실행했다.

- `jsnd_int/run/c2fix_20261203/test_c2fix.py`
- `jsnd_int/tests_offline/test_envelope_recovery.py`

결과:

```text
7 passed, 1 failed
```

실패 테스트는 이동 중 solver STOP에서 명령 속도가 매 tick `max_decel*dt=0.05 m/s`씩
감소할 것으로 기대한다. 그러나 Step57 이후 코드는 다음 응답 목표를 함께 적용한다.

```text
response_target = measured - speed_response_tau * max_decel
                = 0.3 - 0.25 * 2.5
                < 0
```

따라서 첫 실패 tick의 명령이 0이 된다. solver 실패가 아니라 테스트·문서와 현재 c2fix
동작의 불일치다. 코드 수정 전에 의도한 STOP 감속 정책을 확정해야 한다.

## 8. test0 10랩 기준 성능

### 8.1 실행 조건

- c2fix 스냅샷
- `test0`, 무장애물
- 워밍업 1랩 제외, 측정 10랩
- 50 Hz
- 7p0 profile
- VESC 상한 23250/4614 = 5.0390117 m/s
- rear-axle kinematic bicycle, wheelbase 0.324 m
- VESC tau 0.28 s
- 플랜트 가속 4.0 / 감속 2.8 m/s²
- 조향 rate 6.0 rad/s, 한계 0.49 rad, 지연 100 ms
- 위치 측정 잡음 축별 sigma 0.03 m, seed 0
- MPC deadline 20 ms, OSQP limit 15 ms
- 실차 Controller 인자 `cmd_accel_lead=1.2`, `accel_jerk=20`, `cmd_max_lead=0.5` 반영

ROS graph, PF, LiDAR, mux, TTC E-stop, 타이어 슬립 및 충돌 물리는 포함하지 않는다.

### 8.2 결과

| 지표 | 결과 |
|---|---:|
| 평균 랩타임 | 11.852 s |
| 최단 랩 | 11.840 s |
| 표준편차 | 0.0133 s |
| 평균 절대 횡오차 | 0.0491 m |
| 횡오차 RMSE | 0.0559 m |
| 최대 절대 횡오차 | 0.1154 m |
| 평균 주행속도 | 3.484 m/s |
| 최고속도 | 5.039 m/s |
| STOP 요청 | 5회, 5틱, 총 0.10 s |
| MPC 계산 평균 | 1.568 ms |
| MPC 계산 p95 | 2.542 ms |
| MPC 계산 p99 | 3.859 ms |
| MPC 계산 최대 | 11.015 ms |

10랩 원시 랩타임:

```text
11.86, 11.84, 11.84, 11.88, 11.84,
11.86, 11.84, 11.86, 11.86, 11.84
```

조향:

| 지표 | 명령 | 플랜트 실제값 |
|---|---:|---:|
| RMS | 0.1122 rad | 0.1122 rad |
| 절댓값 p95 | 0.2333 rad | 0.2330 rad |
| 절댓값 최대 | 0.3258 rad | 0.3258 rad |

플랜트 가속도:

- p05: -2.018 m/s²
- p95: +1.786 m/s²
- 최소: -2.232 m/s²
- 최대: +2.688 m/s²

solver 상태는 `solved` 5593틱, `braking_recovery` 942틱이며 5개 STOP 틱은 OSQP 실패
상태와 연결됐다. 기존 2026-12-04 기록의 평균 11.858 s, STOP 9틱과 랩타임은 사실상
동일하다. OSQP wall-clock 상태가 CPU 부하 영향을 받기 때문에 STOP 틱은 소폭 달라질 수 있다.

## 9. 반드시 유지해야 하는 기능

- command-history 기반 pose/actuation latency 보정
- 글로벌 후속 경로 기반 제동 포락선
- `lateral_plan_fraction=0.72` 계획 여유
- 비대칭 가감속 마찰 타원과 16각형 내부 근사
- 조향각·조향속도·가감속·속도 hard constraint
- inexact OSQP 결과의 선형·비선형 사후 검증
- bounded verified-plan continuation
- braking recovery
- 이동 중 STOP의 path-following 조향
- 저속 prediction-envelope recovery
- TRAILING 상대차 cap과 정적 장애물 접근 감속
- odom freshness 및 mux active-host guard
- unsupported state와 잘못된 입력의 fail-closed STOP
- 조향 recenter 및 MPC speed-command reset
- simple_mux E-stop latch, 수동 우선, 재무장, joystick timeout
- PP rollback 경로와 FTGONLY 처리
- 시작 시 최종 설정 invariant 검사

현재 동적 장애물은 MPC 제약조건에 직접 들어가지 않는다. planner가 회피
`/local_waypoints`를 만들고 MPC가 그 경로를 추종한다. 향후 obstacle constraint를 추가할 때는
planner 책임과 MPC 직접 충돌 제약의 경계를 명시해야 한다.

## 10. 삭제·격리 후보

현 단계에서는 삭제하지 않는다. 다음은 공식 기준선 생성 후 archive 또는 운영 빌드 제외 후보이다.

- 루트 초기 `controller/`, `stack_master/`
- `mpc_vehicle/`
- `controller/legacy_lateral/`
- 최종 integrated 모드에서 사용하지 않는 `steering_mpc.py`, `lateral_mpc.py`
- 실험용 MPC profile
- Step별 일회성 분석 스크립트
- `final_experiments_*`와 c2fix full-file 증거 스냅샷

권장 보존 절차:

1. 원본 branch/tag 고정
2. 실험 데이터 checksum manifest 생성
3. `archive/legacy-controller`, `archive/experiments`로 이동
4. ROS/colcon 운영 빌드 대상에서 제외
5. 복구 문서와 tag 유지

PP, FTG, steering-only MPC 및 기존 실차 설정은 신규 구조의 실차 동등성 검증이 끝날 때까지
삭제하지 않는다.

## 11. 제안하는 MPC 구조

```text
controller/mpc/
├── config.py
├── types.py
├── model/
│   └── kinematic_bicycle.py
├── prediction/
│   └── state_predictor.py
├── reference/
│   ├── path_geometry.py
│   ├── speed_envelope.py
│   └── reference_builder.py
├── optimization/
│   ├── objective.py
│   ├── constraints.py
│   ├── qp_workspace.py
│   └── osqp_solver.py
├── safety/
│   ├── solution_validator.py
│   ├── continuation.py
│   └── recovery.py
├── controller.py
└── ros_adapter.py
```

역할:

- `kinematic_bicycle.py`: 비선형 step과 LTV 선형화
- `state_predictor.py`: odom/steering history와 latency 보정
- `path_geometry.py`: arc, heading, curvature, 글로벌 후속 경로
- `speed_envelope.py`: 곡률 cap, brake lead, friction ellipse, 역방향 제동 pass
- `reference_builder.py`: 시간격자별 상태 및 조향 참조
- `objective.py`: Q/R/terminal/progress 비용
- `constraints.py`: input box, rate, speed, friction polygon
- `qp_workspace.py`: 고정 sparsity 및 OSQP 행렬 update
- `solution_validator.py`: 비선형 예측 및 안전 재검증
- `continuation.py`: 마지막 검증 계획 재사용 규칙
- `recovery.py`: braking/envelope/STOP steering 복구
- `controller.py`: 위 구성요소 orchestration
- `ros_adapter.py`: ROS 메시지, topic, diagnostics

함수 추출 과정에서는 수식과 평가 순서를 바꾸지 않는다. 특히 OSQP 행렬 조립 순서, clipping,
허용오차 및 사후 검증 순서 변화도 수치 결과를 바꿀 수 있으므로 단계별 동등성 검사가 필요하다.

## 12. 단일 MPC YAML 계획

권장 설정 계층:

```text
controller.yaml        PP/FTG 및 공통 controller 설정만
vehicle_config.yaml    VESC/servo 하드웨어 변환과 calibration
mpc.yaml               모든 MPC 모델·목적함수·제약·안전·solver 값
race.launch.xml        controller와 speed profile 선택만
```

기존 `mpc_profile:=7p0` CLI는 작은 launch compatibility resolver가
`mpc_max_speed_mps=7.0`으로 변환하도록 한다. 그러면 거의 같은 11개의 profile YAML 없이 기존
실행 명령을 유지할 수 있다.

최종 적용 순서는 다음으로 고정한다.

```text
controller.yaml
  -> mpc.yaml
  -> profile resolver의 speed ceiling 한 개
  -> final vehicle invariant 검사
```

wheelbase와 조향 한계처럼 hardware와 MPC에 모두 필요한 값은 첫 리팩토링에서 바로 제거하지
않는다. 두 설정의 동일성을 시작 시 검사한 후, NUC 배포 구조가 확정되면 단일 source of truth로
정리한다.

## 13. 단계별 실행 계획

1. c2fix 스냅샷을 공식 runtime tree로 승격
2. 기준 commit/tag 및 파일 checksum 고정
3. 실패하는 c2fix STOP 테스트의 의도 확정
4. test0 10랩 결과를 machine-readable golden baseline으로 저장
5. 단일 `mpc.yaml`과 effective-config 출력 도구 추가
6. 순수 계산 함수부터 한 모듈씩 추출
7. 기존/신규 구현을 동일 입력으로 tick 단위 비교
8. solver status, 첫 입력, reference, prediction, constraint residual 비교
9. test0 10랩 회귀
10. ROS 2 Humble simulation 회귀
11. 사용자 승인 후 legacy 코드 및 실험 profile을 archive로 이동
12. NUC용 rosdep/requirements/colcon 설치 및 실행 문서 작성

회귀 검증은 랩타임만 비교하지 않고 다음 값을 함께 고정한다.

- 첫 acceleration 및 steering 명령
- 전체 reference와 speed cap
- QP Hessian, gradient, constraint bounds
- predicted trajectory
- solver status, iterations, elapsed time
- STOP/recovery/continuation 상태 전이
- 랩타임, 횡오차, 계산시간, 조향 및 가속도 분포

실제 코드 변경은 이 계획 승인 이후 별도 단계에서 수행한다.
