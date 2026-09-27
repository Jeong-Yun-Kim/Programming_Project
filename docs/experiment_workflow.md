# CARLA Town05 stock 실험 workflow

이 기능은 기존 CARLA 0.9.16 + Lincoln MKZ 2020 + Autoware stock lateral MPC / longitudinal PID를 사용한다. accel/brake map, raw vehicle command converter, trajectory follower, `vehicle_cmd_gate` 및 operation mode publisher의 구현과 설정은 변경하지 않았다.

## 환경과 빌드

CARLA 서버를 먼저 실행한다. 아래 명령은 프로젝트 루트에서 실행한다. Python의 `carla`는 서버와 같은 0.9.16이어야 한다. 분석은 ROS 없이 NumPy, Matplotlib, PyYAML만 필요하며 `Agg` backend로 PNG를 저장한다.

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
cd ros2_ws
colcon build --packages-select project_support --symlink-install
cd ..
source ros2_ws/install/setup.bash
```

현재 설치된 Autoware underlay는 sourcing 시 TensorRT 관련 일부 `local_setup.bash`가 없다는 경고를 출력한다. 이 실험에서 사용한 planning/stock control 패키지의 build 및 주행과는 별개인 기존 환경 경고다.

## 한 번 자동 실행

```bash
ros2 launch project_support baseline.launch.py goal_mode:=scenario scenario:=straight_30m
ros2 launch project_support baseline.launch.py goal_mode:=scenario scenario:=curve_01
```

두 명령을 동시에 실행하지 않는다. 인자 없는 기존 `baseline.launch.py`도 `straight_30m`를 기본값으로 실행한다. 완료 후 정지·disengage·route clear하고 RViz/stack은 계속 유지한다. headless는 `rviz:=false`, 완료 후 stack 종료는 `shutdown_on_complete:=true`를 추가한다.

## 5회 반복

```bash
python3 scripts/run_experiment.py --controller stock --scenario straight_30m --runs 5
python3 scripts/run_experiment.py --controller stock --scenario curve_01 --runs 5
```

각 명령은 CARLA 서버에 연결하고 Autoware stack을 **배치당 한 번** 실행한다. run 사이에는 같은 ego actor와 CARLA/Autoware 프로세스를 재사용한다. CLI의 기본값은 headless이며 `--rviz`로 화면을 켤 수 있다. 배치 종료 시 CLI가 띄운 ROS stack만 종료한다. CARLA 서버는 종료하지 않는다. 실패가 하나라도 있거나 요청한 개수만큼 run을 생성하지 못하면 CLI 종료 코드는 1이다.

여러 scenario 배치에서도 stack을 유지하려면 터미널 1에서:

```bash
ros2 launch project_support baseline.launch.py start_experiment:=false rviz:=false
```

터미널 2에서:

```bash
source ~/Programming_Project/ros2_ws/install/setup.bash
python3 scripts/run_experiment.py --controller stock --scenario straight_30m --runs 5 --reuse-session
python3 scripts/run_experiment.py --controller stock --scenario curve_01 --runs 5 --reuse-session
```

`--reuse-session`은 manager/logger만 실행한다. 기존 manager와 동시에 사용하지 않는다. manager는 같은 사용자/ROS_DOMAIN_ID에서 파일 잠금으로 중복 실행을 거부한다. future `fixed_nmpc`, `adaptive_nmpc`도 같은 저장/분석 구조를 쓴다. 해당 controller를 별도로 실행한 세션에 `--controller fixed_nmpc --reuse-session`으로 연결해야 한다. stock launch에 이름만 바꿔 실험을 잘못 표기하는 동작은 거부한다.

주요 인자: `--timeout 120`(run당 simulation seconds), `--preparation-timeout 90`(wall seconds), `--settle 3`, `--results-dir /path`, `--scenarios-file /path/scenarios.yaml`. launch에서는 각각 `run_timeout_s`, `preparation_timeout_s`, `settle_s`, `results_dir`, `scenarios_file`이다. `runs:=5`도 launch에서 직접 사용할 수 있다.

## RViz 2D Goal Pose

```bash
ros2 launch project_support baseline.launch.py goal_mode:=rviz
```

시작 시 자동 goal은 없다. RViz의 **2D Goal Pose** 도구로 위치와 yaw를 지정하면 정지 → 기존 route clear → 새 goal 설정 → 새 trajectory 확인 → AUTO/engage를 수행한다. 주행 중 새 goal을 지정하면 진행 중인 run은 `superseded_by_rviz_goal` 실패로 기록하고 정지 후 새 goal로 전환한다. RViz goal에서는 차량을 scenario start로 teleport하지 않는다.

현재 설치된 `autoware_launch/rviz/autoware.rviz`의 `rviz_default_plugins/SetGoal` topic은 `/planning/mission_planning/goal`이며 타입은 `geometry_msgs/msg/PoseStamped`이다. 기본 프레임은 `map`이다. 다른 프레임/비정상 quaternion은 명확한 오류를 출력하고 거부한다. lane에 맞지 않는 goal의 AD API 거절도 기록하고 다음 goal을 기다린다.

```bash
ros2 launch project_support baseline.launch.py goal_mode:=rviz goal_topic:=/my_goal
```

topic을 바꾸면 RViz Tools → 2D Goal Pose → Topic도 `/my_goal`로 바꾼다. RViz의 다른 RouteTool은 이 workflow 대상이 아니다. stock `routing_adaptor`와 manager가 동일 goal을 두 번 처리하지 않도록 baseline launch에서 기존 `launch_rviz_adaptors:=false` 옵션을 전달한다. AD API 본체는 계속 실행된다. 이 옵션은 stock initial pose adaptor도 끄지만, 이 baseline은 CARLA ground-truth localization을 사용한다.

## 시나리오와 reset 계약

원본은 `configs/scenarios.yaml`이며 build 시 `share/project_support/config/scenarios.yaml`에 설치한다. 모든 pose는 **ROS map 좌표(m), yaw(rad)**이다. CARLA 변환은 `y_carla=-y_ros`, `yaw_carla=-yaw_ros`이다.

- `straight_30m`: 원래 spawn `(-164.732, -95.142, 0.3, yaw=-179.914°)`와 원래 ROS goal `(-194.731781, 95.187126, yaw=3.1400863694)`를 유지한다.
- `curve_01`: 같은 spawn에서 driving lane을 따라 **118.280433 m**, 누적 heading **68.614120°**. road/lane 순서는 `(8,-2) → (415,-2) → (9,-2)`이며 처음 직선 구간 다음 서쪽 커브를 돈다. goal은 junction 밖이다. 중간 waypoint와 2 m 간격 CARLA reference를 저장한다.

좌표는 실제 설치된 `Town05.xodr`를 `carla.Map`으로 읽고 `get_waypoint(..., Driving)` 및 `next(2.0)`로 추출했다. 분기에서는 heading 변화가 최소인 유효 driving successor를 고르고 120 m 전에 종료한다. YAML에 source SHA256, topology edge count, lane ID, road s를 기록했다. 실행 때 경로를 재탐색하지 않는다. 재생성이 필요할 때만 다음 명령을 실행하고 YAML diff를 검토한다.

```bash
python3 scripts/generate_scenarios.py
```

한 run의 절차:

1. logger가 `run_NNN.csv`와 JSON을 생성한 것을 확인한다.
2. `engage=false`를 반복 전송하고, 최신 odometry에서 속도 <0.05 m/s와 gate disengage를 2 wall seconds 확인한다.
3. `/api/routing/clear_route`의 성공 응답을 기다린다.
4. 같은 ego actor에 `set_transform`, `set_target_velocity(0)`, `set_target_angular_velocity(0)`를 적용한다.
5. 기본 3 wall seconds 안정화한다. reset 이후 odometry, 시작 위치 오차 ≤0.5 m, yaw 오차 ≤0.05 rad, CARLA 각속도 ≤0.1 deg/s를 확인한다.
6. `/api/routing/set_route_points`로 고정 goal/waypoint를 설정한다. 기존 straight와 같이 scenario에서는 goal modification을 허용하고, RViz에서는 지정한 pose를 사용한다.
7. 새로운 route UUID, goal 일치, route 응답보다 0.3 simulation seconds 이후의 trajectory, ego 근처 경로, 양의 reference velocity를 확인한다. logger 기록 시작 ACK 후 AUTO/engage한다.
8. 기본 위치 오차 ≤1.5 m, yaw 오차 ≤0.2 rad, 속도 ≤0.15 m/s가 1 simulation second 유지되면 성공이다. `/api/routing/state`도 구독하지만 ARRIVED만으로 성공을 판정하지 않는다.
9. 주행 timeout/odometry loss/외부 route 변경은 실패로 기록한다. disengage → logger flush/close ACK → 차량 정지 → route clear 후 다음 run을 시작한다.

clear/set 응답이 오지 않아 요청이 계속 실행될 가능성이 있거나 cleanup이 실패하면 다음 run을 시작하지 않고 배치를 중단한다. simulation clock 정지도 wall watchdog로 감지한다. reset은 차량 actor를 파괴하거나 physics/map/control 설정을 바꾸지 않고 CARLA interface만 `world.tick()`을 수행한다.

stock controller 내부 history/integrator를 외부에서 지우는 service는 이 구성에서 사용하지 않는다. 정지·새 route·안정화를 통해 같은 세션에서 반복하는 실험이며 완전한 프로세스 재시작과 비트 단위 동일 상태를 보장하지는 않는다. 모든 controller 비교에서 같은 reset/안정화 조건을 사용한다.

### CARLA 추적 화면과 주기 계측

추적 카메라는 `world.on_tick()`의 actor snapshot으로 갱신한다. CARLA와 독립적인 20 Hz wall timer로 카메라를 옮기면 두 주기의 위상 차이로 같은 위치를 반복한 뒤 두 프레임을 건너뛰는 현상이 생긴다. actor/spectator는 연결할 때 찾아 캐시하며, 카메라 노드는 simulation tick을 만들지 않는다.

화면 끊김과 차량 속도를 함께 계측하려면 runner 실행 전 별도 터미널에서 아래를 시작한다. 기존 파일을 덮어쓰지 않으므로 실행마다 다른 경로를 사용한다.

```bash
python3 tests/runtime_spectator.py results/camera_timing.csv --seconds 150
```

CARLA frame, simulation/wall time, 차량 위치·속도·가속도·actuation, spectator 위치를 기록한다. spawn 낙하와 reset teleport를 제외하고 연속 frame의 차량/카메라 XY 이동량을 비교한다. 실제 주행 속도와 소요 시간은 run CSV/JSON으로 확인한다.

## 결과와 분석

```text
results/<controller>/<scenario>/
  run_001.csv
  run_001.json
  run_002.csv
  run_002.json
  session_YYYYMMDD_HHMMSS_*.log
  analysis/
    summary.csv
    summary.txt
    trajectory.png
    velocity_tracking.png
    tracking_errors.png
    acceleration_jerk.png
    steering.png
    goal_convergence.png
    runs_comparison.png
    filter_config.json
    run_001_filtered.csv
```

번호는 기존 파일 다음으로 증가하며 기존 CSV를 덮어쓰지 않는다. RViz 결과는 `results/<controller>/rviz/`에 goal마다 저장한다. 준비 중 실패하여 주행 sample이 없어도 CSV header와 실패 JSON이 남는다. JSON에는 성공/실패, 원인, goal/start/scenario 전체, 허용 오차, engage/finish simulation time과 row 수가 있다. 실패 CSV와 JSON도 보존한다.

```bash
python3 scripts/analyze_experiment.py --controller stock --scenario straight_30m
python3 scripts/analyze_experiment.py --controller stock --scenario curve_01
python3 scripts/analyze_experiment.py --csv results/stock/curve_01/run_001.csv \
  --output-dir results/stock/curve_01/analysis/run_001
```

기존 `logs/baseline/*.csv`도 `--csv`로 읽을 수 있다. 완료 JSON이 없는 과거 파일의 성공 여부는 `unknown`으로 표시한다. goal에 가깝다는 이유만으로 성공으로 추정하지 않는다.

CSV의 **기존 30개 컬럼과 순서를 모두 보존**하고 scenario/token/goal 좌표/CARLA raw longitudinal acceleration/CARLA snapshot time을 끝에 추가했다. CTE와 yaw error는 기존 logger와 같이 가장 가까운 planning trajectory point 기준이다. final command는 `/control/command/control_cmd`이다. trajectory plot에는 sampled planner reference XY와 actual XY를 표시하며 curve에는 발견 당시 CARLA lane reference도 표시한다.

분석 지표는 completion time, 실제 XY 이동거리, 최대/평균 속도, velocity RMSE, CTE 및 yaw RMSE/절대최대, 측정 longitudinal acceleration RMS/절대최대, jerk RMS/절대최대, measured tire angle 및 그 시간 미분의 RMS/절대최대, 최종 goal 위치/yaw 오차와 성공 여부다. yaw는 rad, steering은 tire angle(rad), steering rate는 rad/s이다. velocity/CTE/yaw RMS 및 신호 평균은 20 Hz 평가 grid에서 계산한다. actual distance는 reset/준비를 제외한 기록 구간 XY 차분의 합이다.

completion time은 기록 시작(engage 직전 handshake)부터 성공 hold까지의 simulation 시간이다. 실패 run은 completion time이 NaN이며 대신 `run_duration_s`에 실패/timeout까지의 시간을 기록한다. 각 run을 모두 summary에 남기며 `ALL_RUNS_mean/std/valid_count/missing_count`로 집계한다. 실패 run도 사용 가능한 signal metric 평균에 포함한다. NaN을 0으로 바꾸지 않는다. 표준편차는 표본 표준편차(ddof=1), sample 1개이면 NaN이다. 비교 그림은 실패/unknown을 빨간색, 성공을 파란색으로 표시하고 평균±표준편차 및 유효 run 수를 표시한다.

### 가속도와 jerk의 평가 조건

기존 `acceleration_x_mps2`는 `/localization/acceleration`이다. 실제 현재 interface launch에서는 속도 차분을 `twist2accel`의 `accel_lowpass_gain=0.5`로 처리한 값이다. 이를 **CARLA raw physics acceleration이라고 부르지 않는다**. 새 `carla_acceleration_longitudinal_raw_mps2`는 CARLA actor snapshot acceleration을 차체 forward vector에 투영한 원시 값이며 snapshot 시각도 함께 저장한다. ROS odometry와 CARLA snapshot은 별도 수신하므로 동일 stamp라고 가정하지 않는다.

기본 평가 source는 과거 baseline과 비교 가능한 **localization**이며 배치 전체에 같은 source를 쓴다. raw physics 기반 평가를 원하면 명시한다:

```bash
python3 scripts/analyze_experiment.py --controller stock --scenario curve_01 \
  --acceleration-source carla --output-dir results/stock/curve_01/analysis_carla
```

어떤 source든 누락 시 다른 source로 조용히 전환하지 않는다. raw coverage와 source를 summary에 기록한다. CARLA raw filtered acceleration/jerk도 `_filtered.csv`에 별도 제공한다.

공통 필터는 다음과 같다. 원본 CSV는 수정하지 않는다.

1. 중복/역행/비유한 시간은 원래 수신 순서를 유지하며 평가에서 제외하고 개수를 기록한다.
2. 0.05 s 간격(20 Hz)으로 선형 재표본화한다. 0.5 s보다 큰 gap은 보간하지 않으며 구간 밖 extrapolation도 하지 않는다.
3. 가속도에 centered **5 sample median**(0.25 s nominal window)을 적용해 고립된 physics spike를 제거한다.
4. centered **11 sample moving average**(0.55 s nominal window)를 적용한다. 끝은 edge padding이다. 11 sample 미만인 연속 구간은 평가 불가로 표시한다.
5. filtered acceleration을 `numpy.gradient(dt=0.05)`로 미분한다. 내부는 중앙 차분, 양 끝은 단측 차분이다. 이렇게 얻은 jerk를 평가하고 raw acceleration RMS/max도 별도 남긴다.
6. steering rate는 uniform-grid measured tire angle의 중앙 차분이다. command steering rate와 구분한다.

이 필터는 짧은 spike와 일부 실제 고주파 변화를 감쇠한다. 모든 controller에 동일한 조건을 적용하고 raw/filtered 그림 및 coverage를 함께 검토한다. 장시간 데이터 누락을 정상 데이터로 메우지 않는다.

## 검증

```bash
python3 -m py_compile scripts/*.py ros2_ws/src/project_support/project_support/*.py \
  ros2_ws/src/project_support/launch/*.py
python3 -m pytest -q tests/test_experiments.py tests/test_manager.py
```

회귀 테스트는 stale route/trajectory 차단, RViz pose 검증, 원래 straight goal, 실제 Town05 driving-lane topology 연결, 결과 덮어쓰기 방지, acceleration spike와 일정 jerk의 수치 결과, gap 처리, 실패/빈 run 집계, 과거 CSV 성공 여부를 검사한다. runtime 검증 기록은 `docs/experiment_validation.md`에 정리한다.

전체 stack 종료 시 설치된 Autoware C++ container의 SIGSEGV/강제 종료가 관찰되었다. 주행/route cleanup 결과와 stack teardown 로그는 구분하며, runner는 child process crash/강제 종료를 stderr에 알린다. 상세 증거와 수정한 종료 이벤트 중복 문제는 [검증 기록](experiment_validation.md)을 참고한다. 배치 간에도 stack을 유지하려면 위 `--reuse-session` 절차를 사용한다.
