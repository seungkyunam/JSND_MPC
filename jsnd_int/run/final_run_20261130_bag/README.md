# 2026-11-30 lowspeed 실차 bag 분석 스크립트

대상 bag: Jetson `~/bench_logs/bags/step45_mpc_20261130_131343` (157 MB, 저장소 미포함)

실행 순서 (작업 디렉터리에 `d.pkl`, `gw.pkl`, `ts.npz` 생성):

```bash
source /opt/ros/jazzy/setup.bash; source ~/JSND_INT_FINAL/install/setup.bash
python3 ext.py <bag>   # 핵심 토픽 -> d.pkl
python3 gw.py  <bag>   # global_waypoints -> gw.pkl
python3 a1.py          # 제어주기, OSQP, 상태머신, E-stop, 랩
python3 a2.py          # 비solved 구간과 s/d/속도 정렬 -> ts.npz
python3 a3.py          # 속도 명령 vs 실속도, VESC 1차 지연 피팅
python3 a4.py          # PF 지연/점프/정지 중 드리프트
python3 a5.py          # 경로 기하, PF 이동방향 vs yaw
python3 a6.py          # IMU 적분 yaw vs PF yaw vs 조향 기구학
python3 a7.py          # 조향 진동/포화, s≈5 정지 상태머신
```

결과 해석: `docs/FINAL_RUN_20261130_ANALYSIS.md`
