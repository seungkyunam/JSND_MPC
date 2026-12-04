# 11_18_6 Step26 PP–MPC 비교 방식 검증 (2026-12-04)

## 결론

기존 시뮬레이션의 **MPC 우위 자체는 재현**됐지만, 그 비교로 “MPC가 PP보다 빠르다”고
일반화할 수는 없다. PP만 두 코너 구간의 waypoint 속도를 `0.6`배로 낮췄고 integrated MPC는
waypoint 속도 열을 사용하지 않았기 때문이다. 이 계수만 `0.6 -> 1.0`으로 바꾸면 PP flying
lap은 `6.420 -> 4.700 s`(-1.720 s, -26.8%)가 되어 MPC `5.18~5.22 s`보다 빨라진다.

또한 요청에서 기준으로 제시된 MPC `5.128 s`는 11_18_6 시뮬레이션 원자료에서 확인되지
않았다. 저장된 Step26 결과는 `[6.02, 5.20, 5.22] s`이고 현재 환경 재실행 결과는
`[6.02, 5.18, 5.18] s`이다. 저장소의 정확한 `5.128`은 실차 5p0 bag 분석의 랩타임
표준편차이며 랩타임이 아니다.

## 재현 범위와 고정 조건

- 역사 커밋: `0c32477` (Step26), controller/config를 `git archive`로 임시 추출
- 지도: 현재 로컬 11_18_6 원자료 재사용
  - `global_waypoints.json`: SHA-256 `6ca061a70ba168eecd313829454b521ec88d1d7fcced66fafed5a5a5635dd1bf`
  - `speed_scaling.yaml`: SHA-256 `c807029e2850fdac5e6a33f75fe9b18dfd584e1325fa1c207caba89d204a9dbf`
- 두 제어기 모두 50 Hz, wheelbase 0.324 m, 동일 rear-axle kinematic bicycle
- 동일 plant: servo rate 6 rad/s, limit 0.49 rad, 1 tick(20 ms) delay,
  VESC `tau=0.12 s`, accel/decel `4/6 m/s²`
- MPC: `speed_source=integrated`, 5p0 profile, `A/D/Y=5/5/4.5 m/s²`, braking ratio 1.0
- Python 3.10.12, NumPy 1.26.4, SciPy 1.15.3, OSQP 1.1.3
- 제어기 코드와 실차 파라미터는 수정하지 않았다. PP 계수는 메모리에서만 변경했고,
  공통 마찰 모델은 양쪽 제어기 뒤의 동일한 외부 plant로 적용했다.

## 1. Step26 재현

| controller | 원 저장본 lap (s) | 재실행 lap (s) | flying 평균 (s) | 평균/최고 속도 (m/s) | max |d| (m) |
|---|---:|---:|---:|---:|---:|
| PP, sector 0.6 | 6.86 / 6.42 / 6.42 | 6.86 / 6.42 / 6.42 | 6.420 | 2.053 / 3.701 | 0.188 |
| integrated MPC | 6.02 / 5.20 / 5.22 | 6.02 / 5.18 / 5.18 | 5.180 | 2.592 / 3.348 | 0.147 |

MPC의 수십 ms 차이는 OSQP/SciPy 버전 차이 범위이고 순위와 궤적 지표는 재현됐다.
재실행에서 STOP은 없었고 MPC `braking_recovery`는 14 tick이었다.

## 2. PP 코너 감속 계수 단독 민감도

변경한 값은 `speed_scaling.yaml`의 두 구간(waypoint 23–47, 87–119)에 해당하는 메모리상
속도 배율뿐이다. 각각 `s=2.286–4.671 m`, `8.646–11.826 m`이며 두 큰 코너를 포함한다.

| PP scale | flying laps (s) | 평균 (s) | MPC 5.18 s 대비 | 평균/최고 속도 (m/s) | max ay (m/s²) |
|---:|---:|---:|---:|---:|---:|
| 0.6 | 6.42 / 6.42 / 6.42 | 6.420 | +1.240 | 2.053 / 3.701 | 4.46 |
| 0.8 | 5.32 / 5.34 / 5.32 | 5.327 | +0.147 | 2.451 / 3.705 | 4.89 |
| 1.0 | 4.70 / 4.70 / 4.70 | 4.700 | -0.480 | 2.754 / 3.705 | 5.43 |

따라서 기존 `1.24 s` MPC 이득은 제어 법칙만의 차이가 아니라 PP에만 적용된 40% 코너
감속의 영향이 지배적이다. 단, 0.8/1.0의 `ay`는 MPC의 가정값 4.5 m/s²를 넘으므로 이
표만으로 실차 가능성을 주장하면 안 된다.

## 3. 동일 차량 모델 + 공통 타이어 마찰 한계

기존 kinematic plant 뒤에 두 제어기 공통의 등방성 마찰원
`sqrt(ax² + ay²) <= a_tire`를 추가했다. 한계를 넘으면 longitudinal acceleration과
realized curvature를 같은 비율로 줄였다. 트랙 경계 `|d| <= min(d_left,d_right)`도 양쪽에
동일하게 판정했다. 각 수치는 warm-up 1랩 뒤 10랩 평균이다.

| a_tire (μ) | PP 0.6 (s) | PP 1.0 (s) | MPC (s) | 판정 |
|---:|---:|---:|---:|---|
| 3.3 (0.336) | 6.624 | 5.436* | 완주 실패 | PP1.0 경계 위반 115 tick; MPC 1랩 뒤 STOP/경계 이탈로 랩 비교 무효 |
| 4.5 (0.459) | 6.430 | 4.816 | 5.186 | 모두 10랩 완주, 경계 위반 0 |
| 6.0 (0.612) | 6.420 | 4.700 | 5.182 | 모두 10랩 완주, 경계 위반 0 |

`a_tire=4.5`에서 최고속도는 PP0.6/PP1.0/MPC가 각각
`3.651/3.654/3.349 m/s`, 평균속도는 `2.066/2.737/2.591 m/s`였다. 공통 한계를 적용해도
PP0.6 대비 MPC는 1.244 s 빠르지만, PP1.0 대비로는 0.370 s 느리다. 즉 “동일 plant”만으로
PP 전용 속도 감속이라는 실험 설계 차이는 없어지지 않는다.

### 확인되지 않은 물리 파라미터

wheelbase 0.324 m와 pose 기준 외에 아래 값은 당시 코드에도 **실측 아님**으로 명시돼 있다.

- servo rate 6 rad/s, limit 0.49 rad, 20 ms delay
- VESC time constant 0.12 s, accel/decel 4/6 m/s²
- 타이어/노면 마찰: GGV의 lateral 4.5 m/s²와 real PP 관측 약 3.3 m/s² 중 어느 것도
  독립적인 마찰 측정값이 아님
- 타이어 slip angle, 하중 이동, 속도별/축별 마찰, 모터·배터리 sag는 모델에 없음

3.3 m/s²에서 결과 유효성이 무너지는 것이 민감도 분석의 핵심이다. 그러므로 실차 우열을
확정하려면 위 값을 추정하지 말고 동일 노면의 coast/step/braking/constant-radius 측정으로
식별해야 한다.

## 4. MPC 속도 제한·제동·탈출 분석

11_18_6의 큰 곡률 정점은 `s=3.38 m (|κ|=1.11 1/m)`,
`s=10.14 m (|κ|=0.89 1/m)`이다. Step26 MPC는 waypoint 속도 열을 무시하고
`v <= sqrt(Y/|κ|)`와 마찰타원에서 가능한 감속을 이용한 backward braking envelope를 만든다.
반면 PP0.6은 두 정점을 포함한 넓은 구간 전체의 waypoint 속도를 40% 낮춘다.

| 항목 (첫째/둘째 코너) | PP 0.6 | integrated MPC |
|---|---:|---:|
| 제동 시작의 apex 선행거리 | 약 4.12 / 4.39 m | 2.49 / 2.49 m |
| apex 실제 속도 | 1.26 / 1.36 m/s | 1.85 / 2.03 m/s |
| apex 뒤 가속 시작 거리 | 0.03 / 0.37 m | 0.13 / 0.39 m |
| apex 뒤 2 m 내 plant 최대 가속 | 4.00 / 4.00 m/s² | 1.74 / 1.44 m/s² |

MPC는 PP보다 늦게 제동하고 높은 코너 속도를 유지해 평균속도가 높지만, 탈출 가속은 훨씬
약하다. 또한 최고속도는 PP보다 낮다. 이 결과는 “MPC의 이득”이 최적화된 코너 탈출보다
PP의 0.6 감속을 피하고 늦게 제동한 데서 주로 왔음을 보여준다.

### `braking_recovery` 원인

두 flying lap 모두 첫 코너 전 `s=1.16–1.59 m`에서 7 tick(0.14 s)씩 반복됐다.

- 진입 상태 속도: 약 3.29 m/s
- solver 첫 stage cap: 약 3.20 m/s에서 최저 2.84–2.87 m/s로 하강
- solver 요구 감속: -4.92에서 거의 -5.00 m/s²
- 외부 VESC plant 실제 평균 감속: 약 -3.24/-3.37 m/s²

즉 `tau=0.12 s`인 속도 plant가 MPC가 계획한 감속을 따라가지 못해 측정 속도가 backward
braking envelope보다 소폭 높아졌고, 허용 오차 안이라 STOP 대신 최대 feasible braking을
요청한 것이다. 큰 overshoot였다면 `braking_envelope_infeasible` STOP이 된다. 안전 제약을
완화해서 생긴 빠른 랩은 아니며, 반복 발생은 plant/model 불일치의 직접 증거다.

기존 `lap_sim.py`의 `binding_layer_pct`는 원인 판정에 사용하지 않았다. 그 보조 함수는
waypoint plan과 0.85 soft cap을 사용하는 이전 수식인데 Step26 integrated MPC 본체는
geometry-only/마찰타원 수식이다. 기존 보고의 이 항목은 계산 방식이 맞지 않는다.

## 5. MPC가 실제로 PP보다 빨라질 수 있는 개선 방향

안전 한계를 완화하지 않고 다음 순서가 필요하다.

1. **비교 기준 수정:** 동일 경로에 동일 물리 envelope를 사용하고, PP만의 0.6 sector cap을
   “제어기 성능”과 분리한다. 동일 operator cap, 장애물 cap, track-boundary 판정으로 평가한다.
2. **실차 plant 식별:** VESC 가감속/지연, steering rate/dead time, 타이어 lateral/combined
   limit을 측정해 prediction과 실제 감속을 맞춘다. 이것이 `braking_recovery`를 줄이는 우선순위다.
3. **동적으로 feasible한 global speed reference:** 확인된 마찰타원과 actuator lag를 포함해
   전체 랩 backward/forward pass를 만들고 MPC terminal constraint에 연결한다. 더 일찍 또는
   더 강하게가 아니라, 필요한 정확한 시점에 제동한다.
4. **코너 탈출 개선:** 동일 마찰원 안에서 steering unwinding과 longitudinal acceleration을
   함께 최적화하고, 식별된 speed-loop inverse/feed-forward와 offset 보상을 사용한다. 현재
   1.4–1.7 m/s²인 탈출 가속과 `braking_recovery` 반복을 동시에 개선할 수 있다.
5. **경로까지 최적화:** PP와 같은 center/raceline을 단순 추종하는 비교를 넘어, 동일 track
   boundary와 마찰 한계 안에서 MPC가 거리·곡률 trade-off를 최적화해야 확실한 구조적 이득이 난다.
6. **검증 순서:** SIL Monte Carlo(마찰/지연/노이즈) -> 낮은 속도 실차 식별 -> 고정 파라미터
   A/B 10랩. 각 단계에서 STOP, 경계 위반, recovery 횟수를 랩타임과 함께 통과 조건으로 둔다.

## 재실행

ROS 환경과 기존 venv를 활성화한 뒤 다음 한 명령으로 역사 커밋 추출, 재현, PP 계수 실험,
공통 마찰 민감도(각 10 flying lap)를 수행한다.

```bash
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 /home/sk/JSND_MPC/.venv/bin/python \
  jsnd_int/tests_offline/step26_fairness_audit.py --laps 11
```

스크립트는 임시 디렉터리만 사용하고 종료 시 삭제한다. 기존 controller/config/map 파일을
수정하지 않는다.
