# 2026-11-30 최종 MPC lowspeed 실차 버벅거림 분석

- bag: Jetson `~/bench_logs/bags/step45_mpc_20261130_131343` (145 s, mcap, 157 MB, 저장소 미포함)
- 배포: 이 브랜치 f719b26 → `~/JSND_INT_FINAL` (integrated MPC, lowspeed 1.0 m/s, `mpc_profile_obstacle_1s.yaml`)
- 분석 스크립트: `jsnd_int/run/final_run_20261130_bag/`
- 코드·파라미터 변경 없음 (분석만)

## 결론

버벅거림은 MPC 연산이나 속도 제어 문제가 아니다. 원인은 **PF 위치 추정이 특정 지점에서 틀어지는 것**과, 그 뒤 **엔벨로프 STOP이 영구 정지로 이어지는 구조**다.

- 자율주행 123 s (15.16~138.5 s), 랩 35.4 / 27.3 / 15.1 / 14.2 / 15.4 s. 1 m/s 정상 랩 약 14.7 s.
- 1·2랩 손실 약 33 s는 거의 모두 s≈12.9 지점 정지.
- 3~5랩의 짧은 멈춤은 헤어핀 출구 s≈5.

## 직접 원인 시간축 (1랩, 2랩 동일 패턴)

| t (s) | PF 위치 / yaw | IMU 적분 yaw | Frenet d | MPC 상태 | 조향 | 실제 속도 |
|---|---|---|---|---|---|---|
| 36.2 | (2.07, −0.12) / −0.37 | 기준 | +0.15 | solved | +0.07 | 0.97 |
| 36.5~37.1 | x 정체, y +0.5 증가, yaw −0.48→−1.00 | **+0.42 (좌회전)** | +0.23→+0.61 | solved | +0.09→+0.21 | 0.97 |
| 37.21 | **0.5 m / 0.5 rad 점프** → (2.52, 0.84) / −1.53 | +0.56 | +0.70→+1.13 | solved → heading envelope | +0.17 | 0.98 |
| 37.4~37.7 | | | +1.16 | `outside_tracking_envelope` | 0 | 0.70→0 |
| 37.7~56.1 | 정지 중 0.39 m, 0.67 rad 드리프트 | | | tracking envelope **18.4 s 정지** | 0 | 0 |
| 44.96, 56.07 | 0.7 m, 4.47 m 점프 (/initialpose 재지정 추정) | | | 56.07 이후 재출발 | | |

- 2랩(t=70.5~79.5)도 같은 위치·순서, 8 s 정지.
- 같은 구간 **IMU 좌회전 +0.56 rad, PF 우회전 −1.15 rad** (약 1.7 rad 불일치). 다른 코너에서는 차이 0.3 rad 이내.
- 조향 명령 기구학 적분 yaw(+0.46)는 IMU와 일치 → MPC는 PF가 만든 가짜 헤딩 오차를 정상 추종했고, 그 결과 실제 차량이 좌측으로 틀어짐.
- 해당 구간 raceline: s 12.92 (2.13, −0.28) ψ −0.22, s 13.22 (2.43, −0.34) ψ −0.15 (출발선 직전 직선).

## 항목별 결과

### 1. 제어 주기
- loop period p50 20.1 / p95 28.5 / p99 39.9 / 최대 79.8 ms. >25 ms 16.8%, >40 ms 1.1%.
- 평균 50 Hz 유지, 지터 있음. cycle_ms p99 26.4 ms (20 ms 예산 초과). 정지 이벤트와 시간 상관 없음.
- `/controller/latency`는 지연이 아니라 `1/(end-start)` Hz 값 (`controller_manager.py:540`).

### 2. OSQP
- solver p50 0.36 / p99 3.8 / 최대 11 ms, 반복 p50 40.
- deadline 초과 17틱(0.29%), 그중 12틱 plan_continuation 처리.
- **OSQP 자체 실패 0건.** solved 73.6%, 실패 26.4%는 전부 QP 이전 엔벨로프 거부.

| 실패 사유 | 틱 수 |
|---|---|
| tracking envelope | 1077 |
| heading envelope (envelope_recovery 포함) | 380 |
| trailing_without_target | 75 |
| nonlinear prediction | 16 |

### 3. 요구 가속도 / 명령 속도 / 실제 속도
- solved 주행 중 VESC 명령 속도 p5~p95 모두 1.00, 틱당 변화 p99 0.004.
- 실제 속도 p50 0.945 (0.89~0.98), 정상상태 약 5% 부족.
- 요구 가속도 p50 +1.12 m/s² (명령이 상한 1.0 고정이라 계속 양수).
- 속도 저하는 STOP 이벤트 때만. 종방향 진동 없음.
- 진단 `measured_accel_mps2` 6975틱 전부 0. 컨트롤러 구독 `/imu/data` 미수신 추정 (bag 미기록이라 미확정).

### 4. VESC 시정수
- 명령 속도 → `/vesc/odom` 1차 지연 전역 피팅: **τ≈0.25~0.30 s, 지연 0~0.04 s** (설정 0.12 s의 2배 이상).
- 63% 도달: 정지 출발 0.58~0.60 s, 주행 중 스텝 0.12~0.26 s.
- 거의 1.0 m/s 정속 데이터라 식별 신뢰도 낮음. 이번 버벅거림 원인 아님.

### 5. PF
- 40.7 Hz, header 기준 지연 p95 5 ms (스캔 시각 기준 아님 → 실제 추정 지연은 bag으로 측정 불가).
- 0.15 m 초과 점프 32회. 정지 원인은 t=37.2, 71.5의 0.4~0.5 m 점프.
- PF 이동 방향과 yaw 0.5 rad 이상 불일치 구간 반복 (25.4 / 86.9 / 94.0 / 108.3 / 116.6 s 등).
- 정지 중 드리프트 최대 0.39 m, 0.67 rad.

### 6. 조향
- |δ| p50 0.089 / p95 0.365 rad, 0.4 rad 포화 3.6%.
- 변화율 p95 2.1 / 최대 6.6 rad/s.
- 방향 반전 3.1회/s, 고역 성분 69%가 0.5~1.5 Hz (느린 좌우 흔들림).
- 틱당 0.05 rad 초과 점프는 PF 점프(25.5, 37.4, 45.2, 56.2 s)와 OVERTAKE 진입 시각에 집중.

### 7. 제동 포락선
- `braking_envelope_*` 0회. 제동 포락선 급감속 없음.

### 8. 상태 머신 / 경로 / E-stop
- E-stop 개입 0회. autodrive 15.16~138.5 s, 종료 시 humandrive.
- `/global_waypoints` 141점, 2 s마다 동일 재발행 (경로 변경 없음).
- s≈5 멈춤 (t=89.7, 105.3, 119.4):
  1. 헤어핀(s≈3.5)을 d≈−0.5로 통과 중 0.6 s 만에 **Frenet s 3.5→5.4, d −0.45→+0.62 점프**. PF 점프 없음 → 투영이 헤어핀 반대편으로 넘어감.
  2. TRAILING → LOSTLINE → `trailing_without_target` 정지, 최대 1.2 s 크리프.

### 9. 이전 MPC(11-26) 대비 변경점

| 항목 | 이전 | 최신 |
|---|---|---|
| horizon | 12 × 0.05 s (0.6 s) | 10 × 0.109 s, grid power 1.5 (약 1.09 s) |
| time_scaled_objective | 없음 | true |
| speed_response_tau | 없음 | 0.12 s (신규) |
| braking_recovery_max | 0.30 | 1.0 |
| deadline | 16 ms | 20 ms |
| mpc_speed_source | 선택 | integrated 강제 |
| history_prediction | 선택 | true 강제 |

- 이 변경이 버벅거림을 만들었다는 근거 없음 (OSQP 실패 0, 속도 명령 일정, 제동 포락선 0회).
- τ=0.12 설정이 실측과 불일치한다는 점만 확인.

## 원인 우선순위와 해결 방안

1. **[1순위] s≈12.85~13.2 PF 헤딩 발산 → 위치 점프 → tracking envelope 영구 정지**
   - 1·2랩 26 s 이상 손실, /initialpose 재지정으로만 해제.
   - 해결 1: 해당 구간 맵 vs 실제 스캔 잔차 비교 (출발선 근처 맵과 다른 물체 여부).
   - 해결 2: PF 모션 모델 odom 입력·노이즈 설정 점검 (PF yaw가 IMU와 1.7 rad 불일치).
   - 해결 3: PF yaw 변화 vs IMU 적분 yaw 불일치 감시 localization health 판정 추가 → 불일치 시 감속/정지 + "localization fault" 명시.
   - `max_tracking_error` 확대나 tracking envelope 크리프 복구는 틀린 자세로 계속 주행하게 하므로 권장하지 않음.
2. **[2순위] 헤어핀 출구 Frenet 투영 점프 → trailing_without_target**
   - 3~5랩마다 0.3~1.2 s 멈춤. 11-26 런에서도 재발.
   - 해결: state_machine/Frenet 변환에 직전 s 주변 탐색 연속성 제약.
3. **[3순위] VESC τ 설정 0.12 s vs 실측 약 0.25~0.3 s**
   - 해결: 정지→0.5→1.0→0.5 m/s 스텝 bag 기록 후 재식별·반영.
4. **[4순위] measured_accel 항상 0, 제어 주기 지터 (>25 ms 17%)**
   - 직접 상관 없음. 다음 기동 시 `ros2 topic hz /imu/data` 확인, 지터 시 CPU 경합 점검.
