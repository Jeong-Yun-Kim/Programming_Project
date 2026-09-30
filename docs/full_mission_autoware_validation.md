# candidate_0136 Autoware route validation

기존 `baseline.launch.py`를 `start_experiment:=false rviz:=false`로 재사용했다. experiment manager, engage 요청, 차량 주행, barrier 변경 없이 START에서 Parking Approach까지 실제 ADAPI를 검증했다. `configs/scenarios.yaml`, baseline/curve_01/straight_30m 및 control 설정 파일은 변경하지 않았다.

결과는 `configs/generated/validation/candidate_0136_verified/autoware_route_validation.yaml`과 같은 이름의 PNG에 저장한다. 최종 성공 상태는 `AUTOWARE_ROUTE_VERIFIED`다. 이 판정 범위는 route 수락과 trajectory 전체 geometry이며, 신호 정지·재출발, 주행 안정성, 자동 주차는 포함하지 않는다.

## 최소 waypoint

`autoware_validation_scenario.yaml`은 schema_version 1이며 scenario 이름은 `full_mission_01_validation`이다. 기존 `project_support.scenarios.load_scenario()`로 읽는다. START는 기존 conditional scenario의 spawn pose (-184.588852, 64.352577, **0.35545**, yaw 1.5710719639677198)를 그대로 사용한다. z는 기존 생성 파일에 저장된 spawn clearance 값이며, 도로 waypoint 높이 0.05545와 구분한다.

Goal은 Parking Approach (-54.893486, 72.649040, 0.05545, yaw -1.5649059470958593)다. Parking Goal은 route에 넣지 않는다.

중간 waypoint **0개**는 서비스에서 수락하지만 후보의 북쪽 커브를 거치지 않는 지름길을 만든다. **1개**만으로 두 커브를 유지하는 경로가 수락된다. 최종 scenario에는 첫 커브 끝의 원본 pose (-159.635635, 135.576385, 0.05545, yaw -0.007723964549110863)를 저장했다. 두 번째 커브 시작 waypoint도 같은 lanelet route를 수락했다. route 교체 직후 이전 geometry 출력이 지연되어 관측된 시도가 있었으므로, 이를 해당 waypoint의 lane 연결 실패로 해석하지 않는다. 따라서 이 geometry에 필요한 waypoint 개수의 최소값은 1이다. 좌표 이동, lane 중심 보정, 지도 수정은 필요하지 않았다. static following-only 결과의 끊김을 실제 planner 거부로 해석하지 않았다.

## 전체 trajectory 측정 조건

정지한 ego의 기본 `/planning/trajectory`는 후처리의 `post_min_trajectory_length=30` 때문에 약 30 m 전방만 출력된다. 이는 global route의 실패가 아니다. 설치된 `autoware_velocity_smoother/src/node.cpp`는 `post_*`를 생성자에서 읽고 dynamic callback에서 갱신하지 않는다. parameter service가 성공해도 해당 내부 값은 그대로였으므로 runtime set만으로 성공했다고 판단하지 않았다.

`--full-route-horizon`은 검증 중 velocity smoother component 하나만 재로드한다. 현재 파라미터 전체와 설치된 launch의 remap을 보존하며 다음 길이만 변경한다.

| 파라미터 | 원래 값 (m) | 검증 값 (m) |
|---|---:|---:|
| extract_ahead_dist | 200 | 400 |
| max_trajectory_length | 200 | 400 |
| min_trajectory_length | 180 | 300 |
| post_max_trajectory_length | 300 | 400 |
| post_min_trajectory_length | 30 | 300 |

출력은 기존 smoother → planning validator → `/planning/trajectory` 경로를 그대로 사용한다. 별도의 수제 trajectory를 publish하지 않는다. 측정 후 원래 파라미터와 remap으로 component를 다시 로드한다. 설정 snapshot은 `autoware_velocity_smoother_original.yaml`, `autoware_velocity_smoother_validation.yaml`에 저장한다. 정상 종료에서는 `parameters_restored: true`를 확인한다. baseline 소스·설정 파일은 변경하지 않는다.

## 측정값 해석

- `/planning/trajectory` 전체 길이 약 **240.453 m**에는 START 뒤쪽 **3.100 m**가 포함된다. START 투영점부터 Parking Approach까지는 **237.353 m**, 원본 후보 237.523 m 대비 약 **−0.170 m**다.
- 후보 waypoint에서 trajectory까지 최대 거리 **0.149 m**, 평균 **0.034 m**. 반대 방향 비교 최대 약 **0.142 m**.
- Parking Approach terminal XY error **0 m**. yaw 오차 약 1.2e−10 rad.
- 2413: START 기준 **94.860 m**, 원본 대비 **−0.173 m**, 횡방향 거리 약 **0.089 m**.
- 2395: START 기준 **200.678 m**, 원본 대비 **−0.173 m**, 횡방향 거리 약 **0.004 m**.
- 첫 커브 끝 원본 pose의 trajectory 투영점→2413: **9.330 m**.
- START localization 오차 약 **0.001 m**, 검증 중 정지 유지.

위 거리는 polyline의 선분 투영과 누적 길이로 계산한다. 신호와 trajectory의 거리가 2 m 이상이면 같은 route 상 신호로 인정하지 않는다. fresh route UUID/state 및 요청 이후의 trajectory stamp를 검사하며, 일부 local trajectory, 역방향 path, goal 미도달 path를 전체 경로 성공으로 처리하지 않는다. 기존 route가 있으면 저장된 validation UUID와 같은 경우에만 clear/retry한다.

Stack log에는 planning component latency 경고가 관측됐다. 따라서 이번 geometry 검증을 실시간 주행 가능 판정으로 확대하지 않는다. 실제 RED/GREEN 제어와 controller 비교는 별도 단계다.

## 재실행

CARLA 0.9.16 Town05가 실행 중이어야 한다. 두 터미널에서 순서대로 실행한다. 이미 validation stack이 실행 중이면 터미널 1을 중복 실행하지 않는다.

터미널 1:

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
source ros2_ws/install/setup.bash
ros2 launch project_support baseline.launch.py \
  start_experiment:=false rviz:=false \
  scenario:=full_mission_01_validation \
  scenarios_file:="$PWD/configs/generated/validation/candidate_0136_verified/autoware_validation_scenario.yaml"
```

터미널 2:

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
python3 scripts/validate_full_mission_autoware.py --full-route-horizon --timeout 45
```

검증 스크립트는 이전 결과를 timestamp 파일로 보존하고 지정된 최종 YAML/PNG를 갱신한다. 원래 local horizon만 확인하려면 `--full-route-horizon`을 생략할 수 있지만, 정지 상태에서는 전체 goal 도달 trajectory를 검증하지 못할 수 있다.

```bash
python3 -m py_compile scripts/validate_full_mission_autoware.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  tests/test_full_mission_route.py tests/test_full_mission_validation.py \
  tests/test_full_mission_autoware_validation.py
```
