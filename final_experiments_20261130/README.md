# 2026-11-30 최종 실차 실험 데이터 (맵 11_30_1, PP vs 통합 MPC)

SSH 없이 오프라인 분석하기 위한 백업이다. **이 폴더에는 분석 결과가 없다** — 원자료, 실제 적용 설정, 맵, 주행 로그, 분석 스크립트만 들어 있다.

- 저장소/브랜치: `seungkyunam/JSND_MPC` / `codex/mpc-real-vehicle-test-final-20261128`
- 실행 코드: 배포 체크아웃 `12b4e8d` (로그 1행 `checkout=`) + Jetson `~/JSND_INT_FINAL` 미커밋 수정(Step 57~59, 아래 `config/` 참고)
- Jetson 원본은 삭제하지 않았다: `~/bench_logs/bags/<bag 이름>/`, `~/bench_logs/<로그>.log`

## 실험 목록

| bag | 제어기 | `step45_run.sh` 인자 | 녹화 시작 | 녹화 길이 | 메시지 수 | 대응 주행 로그 |
|---|---|---|---|---|---|---|
| `step45_pp_20261130_152336` | PP | `pp 11_30_1 lowspeed` | 15:23:38 | 139.7 s | 110,747 | `logs/step45_pp_lowspeed_20261130_152202.log.txt` |
| `step45_pp_20261130_152652` | PP | `pp 11_30_1 lowspeed` (같은 스택, 재녹화) | 15:26:54 | 184.1 s | 155,255 | 위와 같은 로그 |
| `step45_mpc_20261130_153236` | 통합 MPC | `mpc 11_30_1 7p0` | 15:32:38 | 92.8 s | 123,865 | `logs/step45_mpc_7p0_20261130_153228.log.txt` |
| `step45_mpc_20261130_155211` | 통합 MPC | `mpc 11_30_1 7p0` | 15:52:12 | 120.0 s | 163,182 | `logs/step45_mpc_7p0_20261130_155127.log.txt` |

- 시각은 KST(Jetson 시계). 녹화 길이는 `metadata.yaml`의 `duration` 값.
- PP의 `lowspeed`는 실행 스크립트 인자일 뿐, PP 모드에서는 `mpc_profile`이 로드되지 않는다(PP 속도는 `global_waypoints.json` + `speed_scaling.yaml` + `controller.yaml`).
- 이전 세션 기록상 15:32 bag(`153236`)은 "장애물 있음" 런으로 메모돼 있다. 4개 런의 장애물 배치는 bag에 직접 기록되지 않았으니 비교 전에 `/tracking/obstacles`로 확인할 것.
- 녹화 토픽(`jsnd_int/run/step45_rec.sh`): `/car_state/odom` `/car_state/odom_frenet` `/pf/pose/odom` `/vesc/sensors/imu_corrected` `/imu/data` `/vesc/high_level/ackermann_cmd` `/vesc/ackermann_cmd` `/vesc/commands/motor/speed` `/vesc/odom` `/vesc/sensors/core` `/state_machine` `/simple_mux/active_host` `/simple_mux/estop_state` `/scan` `/controller/mpc_*` `/controller/latency` `/tracking/obstacles` `/local_waypoints` `/global_waypoints` `/lap_data` `/behavior_strategy` `/state_machine/debug` `/state_machine/trailing_target` (PP 런에는 `/controller/mpc_*` 메시지가 없음)

## 폴더 구성

```
final_experiments_20261130/
├── bags/                 # bag 디렉터리(mcap + metadata.yaml)를 tar + zstd(-12)로 압축, SHA256SUMS.txt
├── bag_metadata/         # 각 bag의 metadata.yaml (압축 풀지 않고 토픽·메시지 수 확인용)
├── logs/                 # ros2 launch 전체 출력 (.log는 .gitignore 대상이라 .log.txt로 저장)
├── config/
│   ├── stack_master_config/   # 실험 당시 stack_master/config 전체 (install은 src 심링크 → 실제 로드된 파일)
│   ├── launch/race.launch.xml
│   ├── source/                # JSND_INT_FINAL에서 기준(aa8e146) 대비 수정된 파일 전체본
│   └── JSND_INT_FINAL_vs_aa8e146.diff   # 추적 파일 diff (신규 yaml은 stack_master_config/에 있음)
├── map/11_30_1/          # 맵(png/yaml/pbstream), global_waypoints.json, speed_scaling.yaml, ot_sectors.yaml
└── scripts/bag_tools_20261130/   # 15:3x bag 조사에 썼던 임시 스크립트 (아래 설명)
```

실험 시각(15:22~15:54) 이후 `~/JSND_INT_FINAL/src/racing_stack`에서 수정된 파일은 없다(마지막 수정 `integrated_mpc.py` 15:16). 따라서 `config/`는 4개 실험 모두에 적용된 설정이다.

### 파라미터 로드 순서 (`race.launch.xml`)

- **PP** (`controller:=pp`): `controller.yaml` → `dynamic_controller.yaml`. `safety_mode` 기본 false, 수동(LB) 최대 4.0 m/s, mux 50 Hz.
- **통합 MPC** (`controller:=mpc`): `controller.yaml` → `dynamic_controller.yaml` → `mpc_car.yaml` → `mpc_profile_7p0.yaml`(속도 상한만) → `mpc_profile_obstacle_1s.yaml`(마지막 로드, Step 57/58 값 포함) → launch 고정값
  `mpc_speed_source=integrated`, `mpc_heading_robust=false`, `mpc_history_prediction=true`, `control_loop_rate_hz=50`, `mpc_deadline_s=0.020`, `mpc_solver_time_limit_s=0.020`, `safety_mode=true`.
- 공통: VESC 드라이버 속도 상한 23250 ERPM ≈ 5.04 m/s(무변경).

## 다운로드

용량이 크므로 이 폴더만 sparse checkout 하는 것을 권장한다.

```bash
git clone --filter=blob:none --sparse -b codex/mpc-real-vehicle-test-final-20261128 \
    https://github.com/seungkyunam/JSND_MPC.git
cd JSND_MPC
git sparse-checkout set final_experiments_20261130 jsnd_int/compare_pp_mpc
cd final_experiments_20261130/bags
sha256sum -c SHA256SUMS.txt          # macOS: shasum -a 256 -c SHA256SUMS.txt
```

브라우저로 받을 때는 GitHub에서 `bags/*.tar.zst` 파일을 열고 "Download raw file".

## 압축 해제

```bash
mkdir -p ~/jsnd_bags && cd ~/jsnd_bags
for f in /path/to/final_experiments_20261130/bags/*.tar.zst; do tar --zstd -xf "$f"; done
# tar에 --zstd가 없으면: zstd -dc "$f" | tar -xf -
# Windows: WSL 사용 권장. 또는 pip install zstandard 후
#   python -c "import zstandard,tarfile,sys;tarfile.open(fileobj=zstandard.ZstdDecompressor().stream_reader(open(sys.argv[1],'rb')),mode='r|').extractall()" <파일>
```

결과: `~/jsnd_bags/step45_*_2026113*/` 4개(각각 `*_0.mcap` + `metadata.yaml`). 압축 전 mcap 크기 98~186 MB.

## 분석 방법

### A. ROS 2 Jazzy 환경 (권장)

bag에는 `f110_msgs`(WpntArray, ObstacleArray 등) 커스텀 메시지가 있다. JSND racing_stack의 `f110_msgs`를 빌드해 source 하거나 기존 JSND 워크스페이스를 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
source <JSND 워크스페이스>/install/local_setup.bash     # f110_msgs
ros2 bag info ~/jsnd_bags/step45_mpc_20261130_153236
```

**랩 비교 (`jsnd_int/compare_pp_mpc/cmp_analyze.py`)** — 랩은 `/lap_data`가 있으면 그 값, 없으면 Frenet s 랩 넘김으로 계산하고, autodrive 비율 99 % 이상인 랩만 센다. 결과 `laps.csv`에서 bag별 정상 완주 랩 중 가장 빠른 3랩을 고르면 된다.

이 스크립트는 Jetson의 `~/bench_logs/*.log`에서 실행 조건을 추정하므로, 집에서는 제어기별로 나눠 `--set`으로 조건을 지정한다(`--set`은 지정한 모든 bag에 적용됨):

```bash
cd JSND_MPC/jsnd_int/compare_pp_mpc
python3 cmp_analyze.py --bags ~/jsnd_bags/step45_pp_20261130_152336 ~/jsnd_bags/step45_pp_20261130_152652 \
    --set controller=pp profile=pp_default map=11_30_1 --out ~/jsnd_out/pp
python3 cmp_analyze.py --bags ~/jsnd_bags/step45_mpc_20261130_153236 ~/jsnd_bags/step45_mpc_20261130_155211 \
    --set controller=mpc profile=7p0 map=11_30_1 --out ~/jsnd_out/mpc
```

출력: `runs.csv`, `laps.csv`, `summary.md`, PNG 그래프. 지표 정의는 `cmp_analyze.py` 상단 docstring 참고.
(대안: 로그를 `~/bench_logs/step45_*.log` 이름으로 복사하면 `--set` 없이 자동 추정된다.)

### B. ROS 없이 (Python만)

mcap 파일에 메시지 정의가 들어 있으므로 ROS 설치 없이 읽을 수 있다.

```bash
pip install mcap mcap-ros2-support numpy
```

```python
from mcap_ros2.reader import read_ros2_messages
bag = '/home/me/jsnd_bags/step45_mpc_20261130_153236/step45_mpc_20261130_153236_0.mcap'
for m in read_ros2_messages(bag, topics=['/lap_data', '/car_state/odom_frenet']):
    print(m.channel.topic, m.log_time_ns, m.ros_msg)
```

### `scripts/bag_tools_20261130/` (15:32/15:35 bag 조사에 쓴 임시 스크립트, ROS 2 + f110_msgs 필요)

| 파일 | 용도 | 사용법 |
|---|---|---|
| `ext.py` | bag → `d.pkl`(토픽별 시계열, `/scan` 등 대용량 제외) | 출력 디렉터리에서 `python3 <경로>/ext.py <bag>` → 현재 디렉터리에 `d.pkl` 생성 |
| `a.py` | MPC status/state/E-stop 집계, 계산시간 p50/p90/p99 | `python3 a.py <d.pkl 있는 디렉터리>` |
| `b.py` | autodrive 구간 0.5 s 타임라인 | `python3 b.py <dir>` |
| `c.py` | 지정 시간 구간 틱 덤프 | `python3 c.py <dir> <t0> <t1> [step]` |
| `o.py`, `o2.py`, `sz.py` | `/tracking/obstacles` 위치·크기 집계 | `python3 o.py <bag>` / `o2.py <bag> <dir>` |
| `mp.py` | 검출 장애물과 맵 벽 거리 | `python3 mp.py <bag> <map/11_30_1 디렉터리>` |
| `sc.py` | 특정 시각 스캔과 장애물 위치 대조 | `python3 sc.py <bag> <dir> <시각,...>` |

MPC 전용 토픽(`/controller/mpc_diagnostics` 등)을 가정한 스크립트(`a.py`, `b.py`, `c.py`)는 PP bag에서 동작하지 않는다.
이 밖의 기존 도구: `jsnd_int/run/{speed_report.py, stall_summary.py, vesc_tau_report.py}`, `jsnd_int/run/final_run_20261130_bag/`, `jsnd_int/run/step57/`.
