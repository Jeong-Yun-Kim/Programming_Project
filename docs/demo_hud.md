# CARLA Demo HUD

## 1. 목적과 격리

기존 Stock MPC + longitudinal PID / full mission을 발표할 때 사용하는 독립 Python viewer다.
기본 창은 1920×1080, pygame render 목표는 wall time 기준 30 FPS다.
실행하지 않으면 기존 launch와 실험에는 아무것도 추가되지 않는다.

HUD는 ego에 RGB camera 하나와 선택적인 collision sensor만 부착한다.
차량 control/engage/gear publisher, 서비스 호출, world tick, world 설정 변경,
spectator 이동, NPC·신호·barrier 제어가 없다. ROS Humble Node 자체의
`/parameter_events` 외에 application publisher도 없다.
센서 부착/수명은 [CARLA sensor API](https://carla.readthedocs.io/en/latest/core_sensors/)를 따른다.

`baseline_logger.py`, `baseline_manager.py`, parking/signal/NPC 코드와 기존 launch는
수정하지 않았다. `configs/scenarios.yaml`, validation evidence, baseline 결과,
`~/autoware`, CARLA UE4에도 변경하지 않는다.

## 2. 화면 구성

- 중앙: ego 뒤 6 m / 위 3.2 m, pitch −12°인 독립 RGB camera. F3로 시점 전환.
- 상단: 프로젝트명과 Full Mission Demo. 제목은 controller 구현 여부를 뜻하지 않는다.
- 좌측 MISSION: phase, 실제 run metadata의 controller, 상태, route.
- 우측 DRIVING: odometry speed, trajectory target, tire steering angle, 실제 CARLA gear, road progress.
- 우측 CONTEXT: NPC gap / 신호·정지선 / 주차 목표 오차·clearance 중 현재 구간에 맞는 항목.
- 하단 TRACKING: CTE, yaw error, filtered acceleration, filtered jerk, collision events.
- 선택적 좌하단 2D minimap: global route 초록, trajectory 파랑, target 노랑, NPC 보라, ego 흰색.
- PARKED: 실제 `/parking/status`를 수신한 경우 작은 완료 카드.

미구현 Fixed/Adaptive NMPC 값은 만들지 않는다. ROAD controller는 manager의
`stock` / `autoware_stock` metadata를 `Stock MPC + PID`로 표시한다.
PARKING/PARKED에서는 실제 `run_parking.py`의 `Parking follower`로 표시한다.
추후 adaptive 상태를 넣을 자리는 snapshot의 `adaptive=None`이며, 현재 패널은 없다.

## 3. 읽는 ROS 2 topic

모든 이름은 기존 코드에서 확인했으며 `topics` 설정 또는 ROS remapping으로 바꿀 수 있다.

| Topic | Message type | 용도 / 기존 source |
|---|---|---|
| `/localization/kinematic_state` | `nav_msgs/msg/Odometry` | 속도, map pose, 지표 sampling; baseline logger와 동일 |
| `/planning/trajectory` | `autoware_planning_msgs/msg/Trajectory` | 최근접 reference, target speed, blue overlay |
| `/localization/acceleration` | `geometry_msgs/msg/AccelWithCovarianceStamped` | baseline localization acceleration |
| `/vehicle/status/steering_status` | `autoware_vehicle_msgs/msg/SteeringReport` | 실제 tire angle |
| `/api/autoware/get/engage` | `autoware_vehicle_msgs/msg/Engage` | 주행 활성 상태 |
| `/experiment/log_event` | `std_msgs/msg/String` (JSON) | begin/record/finish, token, scenario/controller; baseline manager |
| `/experiment/logger_ack` | `std_msgs/msg/String` (JSON) | 늦게 접속했을 때 현재 token의 CSV metadata 경로 |
| `/parking/status` | `std_msgs/msg/String` | ROAD_DRIVING, WAIT_STOP, PARKING, PARKED, PARKING_FAILED |
| `/perception/traffic_light_recognition/traffic_signals` | `autoware_perception_msgs/msg/TrafficLightGroupArray` | 실시간 RED/AMBER/GREEN |
| `/traffic_signal_bridge/status` | `std_msgs/msg/String` (JSON) | mapping/map 검증과 신호 bridge ready |
| `/perception/object_recognition/objects` | `autoware_perception_msgs/msg/PredictedObjects` | ground-truth object 수 |
| `/ground_truth_objects/status` | `std_msgs/msg/String` (JSON) | object bridge ready |

측정 stream은 volatile/best-effort, depth 20으로 reliable/best-effort publisher 모두 수신한다.
상태/event는 기존 publisher와 같은 transient-local/reliable, depth 1이다.
Engage는 latched event이므로 publisher가 살아 있고 odometry가 fresh한 동안 유지하며,
DDS publisher가 사라지면 RUNNING으로 간주하지 않는다.
map frame 외 pose/trajectory/objects는 좌표 변환을 추측하지 않고 무시한다.
늦은 접속의 metadata 복구는 live ack와 **동일 token**인 저장소 `results/` 또는
`logs/` 아래 JSON만 읽는다. 과거 validation 결과는 live state로 읽지 않는다.

CARLA worker는 world snapshot, ego gear feedback, 실제 bbox를 읽는다.
lead는 기존 `npc_validation_lead` role로 확인하며 임의의 가장 가까운 차량을 lead로 부르지 않는다.

## 4. 상태와 지표 정의

통합 mission phase topic은 현재 없다. FAILED/PARKING/PARKED는 실제 상태를 우선한다.
engage가 확인된 ROAD에서 앞 정지선 35 m 이내이면 SIGNAL, lead bumper gap이
0–40 m이면 NPC FOLLOW, ROAD_DRIVING이며 parking approach 20 m 이내이면
PARKING APPROACH로 표시한다. 이런 구간 판별에는 `Phase inferred from live context`가 붙는다.
정차만으로 PARKED를 만들지 않는다. 데이터가 stale이거나 불명확하면 `--`다.

| 항목 | 정의 |
|---|---|
| Speed | odometry `twist.twist.linear.x`, m/s |
| Target | baseline logger와 동일한 최근접 **trajectory point**의 longitudinal velocity |
| Steering | SteeringReport의 steering_tire_angle, rad→degree |
| Gear | CARLA ego `get_control().gear` feedback: 양수 D, 음수 R, 0 N. 주차 경로에 가상 reverse를 만들지 않음 |
| Progress | `traffic_signal_mapping.project()`로 활성 reference polyline에 투영한 s / 총 XY 길이. road 구간의 진행률이며 parking까지 합친 비율이 아님 |
| CTE | 최근접 point에서 `−sin(ref_yaw)·(x−ref_x)+cos(ref_yaw)·(y−ref_y)`, m |
| Yaw error | `atan2(sin(yaw−ref_yaw), cos(yaw−ref_yaw))`, UI는 degree |
| Accel / Jerk | 아래의 evaluator filter 정의. control command jerk나 CARLA raw 가속도로 대체하지 않음 |
| Lead NPC | 기존 `npc_scenario.bumper_gap()` 직접 재사용. route에 투영한 lead bbox 뒤끝 s − ego bbox 앞끝 s |
| Min gap / Vehicle gap | 기존 `hybrid_astar_parking.rectangle_clearance()` 재사용. 100 m 내 다른 vehicle bbox와의 최소 평면 body-to-body 거리. 정적 벽·barrier를 포함한 swept-path clearance가 아님 |
| Stop line | mapping의 실제 stop pose s − ego bbox 앞끝 s. signal 검증 controller와 같은 정의 |
| Parking target dist / Position err | CARLA vehicle origin과 설정된 실제 parking goal의 XY 유클리드 거리. 같은 수치이므로 context에는 한 번만 표시 |
| Parking yaw | vehicle origin yaw와 goal yaw 차이의 절댓값, degree. `run_parking.py`와 동일 |
| Collision* | HUD collision sensor 부착 이후 수신 event 수. 종료·재접속 이전이나 다른 actor의 과거 충돌을 0으로 단정하지 않음 |

가속도는 logger처럼 **odometry마다 최신 localization acceleration**을 sample한다.
`scripts/analyze_experiment.py` 기본 `localization` source와 같은 0.05 s 격자,
centered median 5 samples → centered mean 11 samples → `numpy.gradient` 중앙차분을
사용한다. 0.5 s 넘는 gap을 보간하지 않고, 유효 segment가 11개 미만이면 값을 표시하지 않는다.
오프라인 edge padding을 미래 데이터처럼 사용하지 않도록 8 grid samples, 즉 **simulation
time 0.4 s 지연**한 accel/jerk를 표시한다. callback에서 필터를 계산하지 않는다.
수치 함수는 evaluator와 parity test로 비교하며 evaluator 원본은 수정하지 않는다.
HUD가 중간에 접속하면 sampling 시작 시점과 수신 누락은 최종 CSV와 다를 수 있다.
이 화면은 독립적인 관측이며 최종 평가는 기존 CSV가 기준이다.

manager가 READY 상태로 reset하는 동안 이전 run의 target/CTE/yaw와 지표는 숨긴다.
ROAD 종료 후 parking follower가 제어하는 동안 이전 Autoware road trajectory의
target/CTE/yaw error와 blue overlay도 숨긴다. 주차 위치·yaw 오차는 CONTEXT에서 별도로 보인다.
reference가 없는 시나리오(예: straight_30m)는 progress `--`다. 경로에서 5 m 이상
벗어나 parking으로 진입한 경우에도 road progress를 숨긴다.

## 5. 빌드와 독립 실행

기존 ROS Humble / Autoware / CARLA 0.9.16 Python 환경을 사용한다.
추가 runtime dependency는 pygame뿐이다(`python3-pygame`, 현재 환경 2.6.1 확인).
NumPy와 PyYAML은 기존 package 의존성이다. 디스플레이 세션에서 실행한다.

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
cd ros2_ws
colcon build --packages-select project_support --symlink-install
cd ..
source ros2_ws/install/setup.bash

ros2 launch project_support demo_hud.launch.py
# 또는
ros2 run project_support demo_hud
```

사용자 config와 root 지정:

```bash
ros2 launch project_support demo_hud.launch.py \
  project_root:="$PWD" config_file:="$PWD/configs/demo_hud.yaml"
# run 형태
ros2 run project_support demo_hud --ros-args \
  -p project_root:="$PWD" -p config_file:="$PWD/configs/demo_hud.yaml"
```

## 6. 기존 full mission과 함께 실행

CARLA 서버는 기존 프로젝트 실행법대로 먼저 시작한다. 새 viewer는 서버나 stack을
시작하거나 world를 bootstrap하지 않는다. 기존 stack이 있으면 그것을 재사용한다.

터미널 1 — 기존 NPC stack:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_npc.sh stack
```

터미널 2 — 위 source 절차 후 HUD:

```bash
ros2 launch project_support demo_hud.launch.py
```

터미널 3 — 기존 mission:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_npc.sh mission --keep-parking-scene
```

NPC mission은 내부적으로 `run_full_mission_parking.sh scene-mission`을 사용한다.
따라서 HUD 기본 parking target도 `realistic_parking_scene.yaml`의 override다.
NPC 없는 같은 scene은 `run_full_mission_parking.sh stack` 이후
`run_full_mission_parking.sh scene-mission --keep-parking-scene`으로 실행한다.
scene override 없는 `run_full_mission_parking.sh mission`을 시연할 때에는 별도 HUD config의
`reference.parking_scene_file: ''`로 원래 surveyed target을 선택한다.
HUD가 scene 설정을 추측해서 바꾸거나 scene을 생성하지 않는다.
HUD를 mission 전에 실행하면 begin metadata와 collision 관측 구간을 확보하기 쉽다.

## 7. 단축키

| 키 | 시각화 동작 |
|---|---|
| ESC / 창 닫기 | HUD 센서 정리 후 종료 |
| F1 | 패널 전체 on/off |
| F2 | Full / Minimal layout |
| F3 | CHASE → HIGH CHASE → SIDE → TOP; 소유한 RGB sensor의 상대 transform만 변경 |
| F4 | HUD world debug overlay on/off |
| F5 | 2D minimap on/off; 추가 camera 없음 |
| F9 | 현재 합성 화면 PNG screenshot |

SIGINT/SIGTERM도 같은 cleanup 경로를 사용한다. ego나 다른 client의 센서는 삭제하지
않는다. traffic/control 키 매핑은 없다.

## 8. 설정과 내부 구조

[`configs/demo_hud.yaml`](../configs/demo_hud.yaml)의 window, camera, hud, layout, theme,
world_overlay, reference, topics, recording 항목으로 설정한다. 설정은 시작할 때 읽는다.
폰트는 시스템 Noto Sans CJK KR / DejaVu Sans를 찾으며 font 파일은 복사하지 않는다.
논리 layout 1920×1080을 window 크기로 scale한다. margin, panel width, row height,
font size와 panel별 toggle을 제공한다. 16:9 창을 권장한다.
`camera.postprocess`는 HUD camera만의 exposure/tone mapping이다. 실제 화면에서 하늘의
과노출과 검은 차체의 디테일 소실을 줄이도록 기본 ON이며 world 설정에는 영향을 주지 않는다.
camera blueprint가 지원하면 bloom/lens flare/motion blur는 해당 센서에서만 0으로 설정한다.
CARLA tick stream이 멈추면 센서를 정리하고 실제 frame이 다시 진행될 때까지 기다린다.
삭제 중인 NPC의 빈/비정상 bbox는 clearance 계산에서 제외한다.

`world_overlay`는 route/trajectory/signals/parking/npc_boxes 각각 비활성화할 수 있다.
기본 0.5 s 간격, 최대 60 segments/polyline, 반경 65 m, 0.6 simulation s lifetime이다.
F4는 HUD drawing만 중지하며 기존 validation의 debug drawing을 지우지 않는다.
Parking approach 방향 표시와 실제 slot boundary를 그린다. parking path는 자동으로 과거
계획을 불러오지 않는다. 현재 실행의 `path.yaml`이 있다면 `reference.parking_path_file`을
지정해 표시할 수 있다(시작 시 읽음).

`recording.enabled: true`는 합성 화면의 PNG frame sequence를 `results/demo_hud/`에 저장한다.
기본 OFF이며 동영상 encoder 의존성은 없다. 2개짜리 bounded queue를 사용하고 저장이
늦으면 frame을 버린다. F9도 disk worker가 처리한다. recording은 디스크·CPU 비용이 있으므로
발표용 영상은 성능 확인 후 사용한다.

- `demo_hud.py`: ROS subscriber, launch parameters, main pygame loop.
- `demo_hud_data.py`: thread-safe observations, freshness, phase, 수치 정의와 detached snapshot.
- `demo_hud_carla.py`: 독립 worker, 센서 ownership ledger, 최신 camera frame 한 개, debug drawing.
- `demo_hud_render.py`: actor/ROS 접근이 없는 pygame renderer와 PNG writer.

ROS executor, CARLA RPC worker, pygame main thread, disk writer를 분리한다.
camera callback은 image 참조만 교체한다. 오래된 frame queue를 쌓지 않는다.
F3는 RGB sensor를 재생성하지 않는다. ownership ledger에 등록된 RGB sensor에만
`set_transform()`을 허용하며 ego/spectator/NPC transform은 변경하지 않는다.
FPS 표시는 UI render 속도이며 CARLA simulation/camera rate가 아니다.

## 9. 검증과 알려진 한계

```bash
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
source ros2_ws/install/setup.bash
python3 -m pytest tests ros2_ws/src/project_support/test -m 'not linter' -q
```

HUD 테스트는 phase, projection, baseline logger CTE/yaw parity, evaluator filtering parity,
snapshot 격리·staleness·clock reset, target override, fake-world camera 교체, 부분 실패 cleanup,
제어/world mutation 금지, 실제 ROS subscription graph, headless rendering, 설치된 run/launch와
SIGINT/SIGTERM을 검사한다. DDS가 필요한 테스트는 ROS domain 197을 사용한다.
기존 CARLA 서버에 접근하는 launch smoke test 대신 임시 config의 별도 닫힌 port를 사용한다.

현재 환경에서 기능 regression과 새 HUD의 검증 결과는 아래 작업 검증 기록을 참고한다.
기존 repository 전체의 flake8/pep257 실패는 이전 코드에도 존재하며, HUD 작업으로 기존
실험 코드를 재포맷하지 않는다. 새 HUD 파일은 별도 ament flake8/pep257 검사 대상이다.

실제 실행 timing은 아래 기록에 있으며 다른 GPU/scene에서 같은 성능을 보장하지 않는다.
GPU 여유가 적으면 camera 해상도를 1280×720으로
낮추고 overlay/recording을 끈다. simulation 설정·tick rate는 HUD에서 바꾸지 않는다.

신호 상태는 기존 bridge가 살아 있어야 하며 mapping의 OpenDRIVE ID와 publish ID를
연결한다(2413→35808, 2395→35815). 단일 phase topic이 없으므로 context phase는 추정이다.
주차 status는 latched event여서 종료 후 마지막 PARKED를 유지할 수 있지만 현재 ego 위치가
target 1 m 밖이거나 데이터가 사라지면 완료 표시를 유지하지 않는다.
CARLA 서버가 죽으면 RPC cleanup을 완료할 수 없으며 남은 **HUD 소유 sensor ID**를 로그로
보고한다. 재접속 때 삭제 재시도 후 새 센서를 만든다. SIGKILL에는 cleanup을 보장할 수 없다.

## 10. Screenshot 위치

F9: `results/demo_hud/screenshot_<UTC timestamp>.png`.
선택적 frame sequence: 같은 디렉터리의 `frame_<UTC timestamp>.png`.
오프라인 layout 확인용 `results/demo_hud/waiting_preview.png`는 실제 주행 증거가 아니다.
실제 주행 screenshot과 validation evidence를 섞거나 기존 이미지를 덮어쓰지 않는다.

### 작업 검증 기록

2026-10-02 확인:

- `colcon build --packages-select project_support --symlink-install`: 성공.
- 전체 pytest: **167 passed, 2 failed, 1 skipped**. 기능 테스트는 기존 133개와 HUD 34개 통과.
- 실패 2개는 기존 `test_flake8`, `test_pep257`. 변경 전 HEAD의 package를 별도 `/tmp`
  경로에 복사한 검사에서도 두 실패가 재현됐다(기존 package flake8 오류 309개).
  copyright 검사는 원래 지정된 skip이다.
- 새 HUD Python/launch/test 파일의 ament flake8: 통과. 새 HUD module/launch pep257: 통과.
- 실제 ROS graph에서 application/control publisher와 service client가 없는 것을 확인했다.
  `/parameter_events`는 Humble Node의 기본 infrastructure publisher다.
- 설치된 `ros2 run`, 직접 entry point, `ros2 launch`를 headless로 실행하고
  SIGINT/SIGTERM 정상 종료를 확인했다. Fake CARLA world에서 camera 교체, 센서 두 개의
  소유권·cleanup·부분 실패 재시도도 확인했다.
- pygame 2.6.1, 1920×1080 headless layout: 약 2.6 ms/frame.
  매 frame의 1600×900 BGRA 변환을 포함하면 약 5.3 ms/frame(100 frames 평균).
  이 수치는 실제 CARLA GPU 비용이나 control timing 측정이 아니다.
- 기존 experiment 코드·보호 대상 84개를 symlink target을 포함해 HEAD와 비교: 변경 0개.
- Autoware 환경 source 시 기존 TensorRT 관련 4개 package의 `local_setup.bash` 누락 경고가
  있었으나 필요한 ROS message import, build, 기능 테스트는 실행 가능했다.

최종 전체 pytest 출력은 작업 환경의 `results/demo_hud/test_results_complete_20261002.txt`에 저장했다.
build/lint/보호 파일 비교도 같은 디렉터리의 `*_final.txt`에 있다.

실제 CARLA/Autoware가 실행 중일 때 다음 읽기 전용 audit를 사용할 수 있다.
mission은 별도 터미널에서 기존 명령으로 시작한다. output은 새 디렉터리를 지정한다.

```bash
python3 tests/runtime_demo_hud.py results/demo_hud/live_validation/my_run \
  --seconds 700 --baseline-seconds 15 --exit-on-parked
# 디스플레이 없는 검증: --headless / 단축키 점검: --exercise-keys
# 종료 방식 점검: --exit-via esc / sigint / sigterm
```

이 도구는 실제 production HUD에 수신된 snapshot/RGB를 기록한다. 상태를 주입하지 않으며
control topic도 subscribe만 한다. `report.json`, `telemetry.csv`, phase별 PNG/JSON에
UI FPS, world/control 수신 timing, world 설정 비교, sensor cleanup 결과를 남긴다.
output 디렉터리에 `stop` 파일을 만들면 ESC와 동일한 종료를 요청할 수 있다.

실행 기록(`results/demo_hud/live_validation/`):

- `smoke_02/report.json`: 실제 RGB 379 frames, UI median **30.21 FPS**.
  world wall rate는 HUD 전/실행/후 **9.986/9.980/9.987 Hz**, p95 interval은
  **100.70/100.86/100.52 ms**였다. F1–F5/F9, 네 camera view, ESC를 점검했다.
  world 설정 동일, HUD 센서 2개 제거, ego와 다른 actor 유지. camera 교체 시
  최대 world interval 384 ms가 관측돼 전환 순간의 비용은 있다.
- `mission_01/`: 실제 NPC slowdown/stop/resume 중 UI median **30.21 FPS**,
  world **9.988 Hz**(p95 103.35 ms), control 수신 **9.990 Hz**(p95 105.44 ms).
  READY/NPC FOLLOW/ROAD/FAILED와 실제 RGB를 기록했다. 전후 설정은 동일하며 HUD
  센서는 남지 않았다. 후반 stack 중단 구간에는 tick sample이 없으므로 종료 후 rate는 없다.
- 이 mission은 Autoware `motion_planning_container`의
  `sampling time interval or sampling time horizon is negative` 예외 종료 후
  signal validator가 trajectory stale로 실패했다. 이 기록은 full mission 성공 증거가 아니다.
  HUD는 stale target/CTE를 `--`로, mission 실패를 FAILED로 표시했다.
- 재시작 중 CARLA Vulkan memory allocation 실패도 기록됐다(`carla_compare.log`).
  이런 서버/stack 실패를 회피하도록 기존 실험 코드나 validation 기준을 수정하지 않았다.
- HUD 없이 같은 NPC mission을 실행한 `results/npc/20261002T082816_131511Z/result.yaml`은
  NPC·신호·주차 모두 SUCCESS, 충돌 0이었다.
- HUD를 켠 반복 실행 `results/npc/20261002T083514_956021Z/result.yaml`도
  **FULL_MISSION SUCCESS**, NPC·신호·주차 SUCCESS, 충돌 0이었다.
  앞선 planner 예외는 반복되지 않았으며 최초 예외의 원인은 확정하지 않았다.
- `mission_final/report.json`: 실제 RGB 3655 frames, UI median **30.21 FPS**,
  world 전/실행/후 **9.987/9.988/9.985 Hz**, 실행 중 p95 **105.32 ms**.
  control 수신 **9.989 Hz**, p95 **108.32 ms**. READY/NPC FOLLOW/ROAD/SIGNAL/
  PARKING APPROACH/PARKING/PARKED, 2413 RED→GREEN, 2395 GREEN을 실제로 수신했다.
  최종 HUD 위치 오차 **0.195848 m**, yaw **0.34326°**, D gear, 충돌 0.
  기존 parking 결과와의 차이는 위치 0.0000003 m, yaw 0.000016° 이내였다.
- 같은 run에서 SIGTERM 후 HUD sensor 158/159가 제거됐고, HUD 시작 전 존재하던
  모든 actor의 ID/type/role과 world 설정이 유지됐다. 원본 `cleanup_passed: false`는
  종료 전후 5초 사이에 기존 mission이 자신의 NPC/주차 actor를 정리하면서 발생한
  동시성 판정이다. 원본 report는 수정하지 않았으며 별도 `interpretation.json`에 비교했다.
- `gui_final/report.json`: 실제 pygame 창에서 F1–F5/F9와 네 시점을 확인했다.
  SIGINT 후 HUD sensor가 남지 않고 다른 actor가 사라지지 않아 cleanup 전체 통과.
  초기 camera 재생성 방식의 전환 구간에서는 최대 world interval 760 ms가 관측됐다.
  이를 줄이기 위해 최종 F3는 소유 RGB sensor의 상대 transform 변경으로 보완했다.
- 최종 F3의 `views_low/report.json`: CHASE/HIGH CHASE/SIDE/TOP/CHASE 모두
  **같은 RGB sensor ID 142**를 유지했고 실제 시점별 PNG를 저장했다. SIGINT 후
  sensor 142/143 제거, 다른 actor 유지, world 설정 동일, cleanup 전체 통과.
  UI median 30.21 FPS, world 전/실행/후 9.988/9.964/9.986 Hz, 실행 중 p95 102.21 ms.
  이 검증은 반복된 Epic 서버 재시작의 Vulkan 메모리 오류를 피해 **임시 Low 그래픽
  서버에서 정지 상태로 수행**했다. 전체 mission 성공 기록은 Epic 환경이며,
  두 환경의 최대 지연 수치를 직접 비교해 성능 개선량을 주장하지 않는다.
  센서 최초 생성·종료 비용은 남아 있다(이 camera-only 구간 최대 interval 483 ms).

실제 완료 화면은 `mission_final/phase_PARKED_20261002T084051_125968Z.png`,
신호 화면은 같은 디렉터리의 `signal_2413_RED_*.png` / `signal_2413_GREEN_*.png`다.
GUI 검증 이후 READY의 이전 경로 지표와 PARKING의 road overlay 숨김,
`Vehicle gap` label 명확화를 기능 테스트로 보완했다.
검증용 HUD/stack/server는 종료했다. 기존 interface의 CARLA resource cleanup을 확인했고,
마지막 임시 CARLA 서버는 정상 종료 요청 후 대기 상태가 남아 해당 검증 프로세스만
강제 종료했다. HUD sensor cleanup 검증은 서버 종료 전에 완료했다.
