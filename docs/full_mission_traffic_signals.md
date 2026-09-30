# candidate_0136 Traffic Light Bridge

현재 **OFFLINE 검증 완료 / LIVE 주행 미실행**. CARLA/Autoware가 꺼져 있어 새로 시작하지 않았다. `TRAFFIC_SIGNAL_VERIFIED`는 아래 제어기가 실제 주행 증거를 모두 수집했을 때만 기록한다. 기존 11/11 주행 성공을 신호 정지 성공으로 재사용하지 않는다.

## 설치된 interface 확인

실행 중 graph 대신 설치된 source와 `.msg`를 직접 확인했다.

- Behavior Velocity Planner 입력: `/perception/traffic_light_recognition/traffic_signals`
- 타입: `autoware_perception_msgs/msg/TrafficLightGroupArray`
- 배열의 `stamp`: ROS simulation clock. `header`가 없는 메시지다.
- `traffic_light_groups[].traffic_light_group_id`: **Lanelet2 regulatory element ID**.
- `elements[]`: `color`, `shape`, `status`, `confidence`. `predictions`는 비워 둔다.
- Red→`TrafficLightElement.RED`, Yellow→`AMBER`, Green→`GREEN`; Off/Unknown→`UNKNOWN`.
- 알려진 신호는 `CIRCLE`, `SOLID_ON`, confidence 1.0. Unknown은 `CIRCLE`, `UNKNOWN`, confidence 0.0. 숫자 enum을 직접 쓰지 않는다.
- Publisher reliable/volatile depth 1, 10 Hz. bridge의 기본 동작은 읽기 전용이다. 실제 2413/2395를 모두 mirror한다.

근거 파일은 `~/autoware/install/autoware_perception_msgs/share/autoware_perception_msgs/msg/TrafficLight{GroupArray,Group,Element}.msg`, `~/autoware/install/tier4_planning_launch/share/tier4_planning_launch/launch/scenario_planning/lane_driving/behavior_planning/behavior_planning.launch.xml` 및 `~/autoware/src/universe/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_traffic_light_module/src/experimental/{scene,manager}.cpp`다.

설치된 traffic-light module의 `findValidTrafficSignal`은 `getTrafficSignal(id, false)`로 raw 관측을 사용한다. 일반 planner 데이터에는 last-observed 저장소도 있으나 이 모듈은 이를 사용하지 않는다. 원형 GREEN만 통과, UNKNOWN 등은 정지 판정이다. 메시지가 전혀 없을 때는 `is_simulation=true`에서 통과할 수 있다. 따라서 publisher 부재가 자동 정지를 보장한다고 가정하지 않는다. 수신 후 timeout은 1.0초이며 bridge는 CARLA 통신 단절 때 이전 GREEN을 새 timestamp로 재전송하지 않는다. 검증 제어기는 bridge readiness 상실을 실패로 기록한다.

## 원본 지도에 없던 신호 annotation

원본 `~/autoware_data/maps/Town05/lanelet2_map.osm`에는 traffic-light regulatory element/stop line이 **0개**였다. 기존 지도에서 ID를 찾았다고 주장할 수 없다. 원본 지도와 lane geometry는 보존하고 `configs/generated/traffic_signals/Town05/`에 opt-in 사본을 생성했다. `baseline.launch.py`에는 기존 기본값 그대로인 `map_path` 인자만 추가했다. 별도 `full_mission_signal.launch.py`만 사본을 선택하며 experiment를 시작하지 않는다. `configs/scenarios.yaml`은 변경하지 않았다.

| CARLA OpenDRIVE | 역사적 survey actor | route lanelet | 새 stop-line way | 새 regulatory / publish ID |
|---|---:|---:|---:|---:|
| 2413 | 126 | 21960 | 35804 | **35808** |
| 2395 | 95 | 22329 | 35811 | **35815** |

actor ID는 실행마다 OpenDRIVE ID로 재조회한다. bridge와 controller 모두 실제 stop waypoint의 road/section/lane, 위치(<0.5m), 방향(<10°)을 저장된 측정과 대조한다. 반대 차선 nearest point만으로 매칭하지 않는다. 지도 생성은 검증된 route lane set 내에서 중심선 위치(<0.75m), 진행 방향(<20°), stop-line 수직성으로 확인한다. 실제 오류는 2413 약 0.000004m / 0.0007°, 2395 약 0.00225m / 0.284°다.

- 2413 stop ROS: `(-150.307159, 135.504333)`, road 45 / lane -2.
- 2395 stop ROS: `(-56.346180, 109.204987)`, road 46 / lane -2.
- stop line은 측정된 stop waypoint의 법선과 원본 차선 좌우 경계의 교점이다. 정확한 끝점, actor pose, 원본/사본 SHA256은 `traffic_signal_mapping.yaml`에 있다.
- traffic-light lamp way는 측정 actor origin + CARLA XODR 폭/높이를 이용한 **시각화 proxy**이며 실제 lamp-face 측정값이 아니다. 정지 계산은 별도 stop line을 사용한다.
- 설치된 Lanelet2 parser로 regulatory element 타입, stop line, route-lane membership을 검증했다. 원본 node/way/차선 좌표 보존도 테스트한다. 실제 Autoware Local projector/behavior module 인식과 새 지도 주행은 LIVE 검증 대상이다.
- bridge는 `/map/lanelet2_map_loader/get_parameters`의 `lanelet2_map_path` 파일 hash가 mapping과 같아야 publish한다. 다른 signal publisher와 중복 publish도 거부한다.

## 터미널별 실행

처음 한 번(현재 빌드는 완료됨):

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_signal.sh build
```

터미널 1 — CARLA:

```bash
~/carla/CarlaUE4.sh -quality-level=Low
```

터미널 2 — Stock stack + read-only bridge. interface가 Town05/ego를 준비한다:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_signal.sh stack
```

터미널 3 — 테스트용 신호 제어. bridge의 map/actor 확인을 기다린 뒤 2413 RED, 2395 GREEN을 설정한다:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_signal.sh controller
```

**`READY: 2413 RED + 2395 GREEN received`를 확인한 뒤** 터미널 4에서 기존 manager/logger로 한 번만 주행한다:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_signal.sh experiment
```

start/waypoint/Parking Approach는 기존 `autoware_validation_scenario.yaml`을 사용한다. Parking Goal은 전달하지 않는다. 별도 route reset 없이 동일 UUID에서 GREEN 재출발을 관측한다. 테스트 제어기는 route/engage/차량 command를 publish하지 않는다. 초기 READY 대기를 포함한 제어기 timeout은 300초이며 `controller -p timeout_s:=600.0`으로 늘릴 수 있다.

터미널 5 — 메시지 확인:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_signal.sh inspect
```

각 터미널에서 ROS 환경을 직접 사용할 때:

```bash
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
source ~/Programming_Project/ros2_ws/install/setup.bash
ros2 topic info -v /perception/traffic_light_recognition/traffic_signals
ros2 interface show autoware_perception_msgs/msg/TrafficLightGroupArray
ros2 interface show autoware_perception_msgs/msg/TrafficLightElement
ros2 topic echo /traffic_signal_bridge/status --once
ros2 topic echo /planning/trajectory --once
ros2 param get /map/lanelet2_map_loader lanelet2_map_path
ros2 topic list | grep -Ei 'traffic|signal|planning_factor|stop_reason|velocity_factor'
```

## 성공/로그/복원

각 실행은 `results/stock/full_mission_signal_validation/<UTC timestamp>/traffic_signal_validation.{yaml,csv}`에 기록된다. 기존 결과는 덮어쓰지 않는다. 별도의 기존 baseline logger 결과는 같은 root의 `baseline/` 아래에 있다.

- 실제 CARLA states, mapping/runtime actor IDs, RED 수신 시각, front-bumper remaining distance, speed.
- `speed <0.15 m/s`이고 정지선 앞 0~15m 범위에서 2초 연속 정지해야 GREEN 전환. 15m는 초기 먼 곳 정지를 배제하는 관측 범위이며 planner stop-position 품질 합격 허용오차로 해석하지 않는다. 실제 정지 위치는 측정 후 평가한다.
- frontmost CARLA bounding-box vertex를 후보 polyline에 투영해 crossing/remaining을 계산한다. RED remaining<0이면 즉시 실패한다. CSV sampling은 20Hz 요청이나 CARLA RPC/호스트 부하에 따라 실제 간격이 달라질 수 있다.
- RED message + 정지선 전 12m 구간의 planned zero velocity를 함께 확인한다.
- GREEN 전환 이후 timestamp의 trajectory가 정지선을 포함하며 미래 구간 속도가 모두 >0.3m/s일 때 stop 해제로 판정한다. GREEN 수신 후 실제 ego speed>0.3m/s 시각/latency를 기록한다.
- 같은 route UUID 유지, 2413 GREEN crossing, 2395 fresh GREEN crossing, Parking Approach 위치 1.5m/yaw0.2rad/speed0.15m/s 이내 1초 정지를 모두 요구한다.
- 정상 종료/timeout/오류/SIGINT/SIGTERM에서 state와 freeze를 복원하며 실패는 `restoration_errors`로 남긴다. freeze API가 다른 신호에도 영향을 줄 수 있어 모든 신호의 초기 상태/freeze를 저장하고 영향을 받은 객체도 복원한다. signal duration은 바꾸지 않는다. CARLA API에는 경과 phase 시간을 되돌리는 setter가 없으므로 phase elapsed time까지 원상복구하지는 못한다. 서버 종료나 SIGKILL에서는 복원을 보장할 수 없다.
- 검증 제어기는 차량 정지 권한을 갖지 않는다. 주행 중 수동 중단하려면 먼저 차량을 disengage/정지하고 manager를 종료한 뒤 제어기를 종료한다. 제어기 종료만으로 차량이 멈춘다고 가정하지 않는다.

실패 시 controller를 조정하기 전에 `topic info -v` 구독자, publish ID/지도 hash, timestamp, confidence, route의 21960/22329 포함, traffic_light module 활성화, planning factor, 정지선 앞 trajectory velocity=0 순서로 확인한다. 현재 원본 지도에 annotation이 없었던 문제를 Stock MPC/PID 문제로 분류하지 않는다.

## 검사

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
python3 -m py_compile scripts/prepare_full_mission_signals.py \
  ros2_ws/src/project_support/project_support/*traffic*.py \
  ros2_ws/src/project_support/launch/full_mission_signal.launch.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests \
  ros2_ws/src/project_support/test/test_run_conditions.py \
  ros2_ws/src/project_support/test/test_steering_reset_interface.py
```

현재 설치 underlay sourcing 시 기존 TensorRT/bevdet 일부 `local_setup.bash` 누락 경고가 있으나 이번 Python 메시지/지도 테스트와 project_support 빌드는 통과했다. GPU perception은 이번 단계에서 사용하지 않는다.

## 이번 작업 파일과 오프라인 결과

기능 회귀 **103 passed**(신규 신호 테스트 21개 포함), py_compile, project_support colcon build, shell syntax, `ros2 launch ... --show-args` 통과. 이 결과는 LIVE 통과가 아니다. 기계 판독 상태는 `configs/generated/traffic_signals/implementation_validation.yaml`에 저장했다.

- 신규 ROS 코드: `carla_traffic_light_bridge.py`, `carla_traffic_light_test_controller.py`, `traffic_signal_mapping.py`, `traffic_signal_validation.py` (`ros2_ws/src/project_support/project_support/`).
- 신규 launch: `ros2_ws/src/project_support/launch/full_mission_signal.launch.py`.
- 기존 파일의 최소 수정: `baseline.launch.py`의 기본 지도 경로 인자, `setup.py`의 두 entry point, `package.xml`의 `rcl_interfaces` 의존성.
- 생성 도구/명령: `scripts/prepare_full_mission_signals.py`, `scripts/run_full_mission_signal.sh`.
- 지도/매핑/검사 기록: `configs/generated/traffic_signals/` (`Town05/lanelet2_map.osm`, projector 설정 사본, 원본 pointcloud symlink 포함).
- 테스트: `tests/test_traffic_signals.py`.
- 문서: 이 파일.

작업 전 SHA256 snapshot 대조에서 기존 controller, manager, logger, scenarios, generated 주행 결과, 실험 실행/분석 스크립트는 변경되지 않았다. 이전 작업부터 존재하던 manager/test/package 변경사항은 유지했다. 빌드가 생성하는 install 의존성 인덱스는 새 의존성을 반영한다.
