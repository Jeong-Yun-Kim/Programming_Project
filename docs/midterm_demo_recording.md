# 중간발표 영상 촬영

개발 상태: **STOPPED FOR MIDTERM**. 새 controller/weights/solver/reference 기능을
개발하지 않는다. 촬영은 성능 비교 실험이 아니다. 성공 evidence와 현재 사용자 변경을
reset/revert하지 않는다. fresh-session Adaptive HUD OFF/ON과 Stock HUD ON의 새 SUCCESS/PARKED를 확보했다.
상세 판정·원인 확정 범위는 `results/midterm_demo/repro_20261111T124517Z/README.md`를 따른다.

## 준비

모든 명령은 Ubuntu GUI 세션에서 실행한다. 터미널 4개를 준비한다.
CARLA/stack/HUD는 각각 하나만 실행한다. HUD는 mission 시작 **전에** 카메라가
연결되고 화면이 10초 이상 안정화되도록 기다린다. 주행 중 HUD 재시작/F3 전환은 피한다.
촬영 중 pytest/build/다른 GPU 작업을 동시에 실행하지 않는다.

```bash
cd ~/Programming_Project
git status --short
nvidia-smi
free -h
```

Adaptive prerequisites는 현재 source와 일치하는 기존 PASS를 재사용한다.
`results/nmpc_parking/active_full/20261110T184556_872891Z/validation.yaml`,
기존 adaptive shadow PASS 및
`results/nmpc_handoff/20261110T152058_721373Z/observe_handoff.py`가 필요하다.
이번 작업에서 current-source admission과 Main planner -O2 overlay를 확인했다.
촬영 중 `prepare`/`shadow`를 실행하거나 admission guard를 우회하지 않는다.
누락 시 촬영을 중단하고 경로/작업 트리를 확인한다.

HUD 변경 후 최초 한 번 빌드(이번 준비에서 수행):

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
cd ros2_ws
colcon build --packages-select project_support --symlink-install
```

## Preflight — 각 영상마다 새 세션

**Terminal 2/3/4 모두 `source scripts/midterm_demo_env.sh`를 먼저 실행한다.**
이 파일은 프로세스를 시작/종료하지 않고 같은 ROS 환경만 선택한다.
촬영은 domain 42, CycloneDDS loopback 인터페이스, multicast OFF,
participant index 0~99를 사용한다. XML이 lo를 지정하므로 `ROS_LOCALHOST_ONLY=0`이
정상이다. 이를 1로 다시 바꾸면 lo 중복 설정 오류가 난다. 다른 domain의 노드를 죽이지 않는다.
기존 기본 domain에서 알 수 없는 ComponentManager를 관측했고, localhost 기본
participant 0~9로는 전체 stack이 뜨지 않았다. 분리된 설정으로 두 모드 모두 검증했다.

CARLA 창이 뜬 뒤 **stack 시작 전** Terminal 2:

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
ps -C CarlaUE4-Linux-Shipping -o pid,ppid,args
ss -ltnp 'sport = :2000'
python3 scripts/midterm_rehearsal_probe.py preflight
```

`status: PASS`가 아니면 mission/stack을 시작하지 않는다. 아래 T2 명령도 preflight가
성공해야 stack을 실행하도록 연결했다. 이 helper는 자동 kill/actor 삭제를 하지 않는다.
매번 새 `results/midterm_demo/preflight_<UTC>/`에 프로세스 command/start time,
전체 actor ID/type/role/parent/pose, DDS node/publisher/QoS와 판정을 기록한다.

필수 조건: 예상 CARLA executable 1개·port 2000 소유 PID 일치, ego 0,
이전 parked MKZ/NPC/HUD sensor/static props 0, converter/controller/router 0,
예상 밖 publisher 0. 서버가 아직 없거나 RPC/DDS 연결이 실패해도 성공 처리하지 않는다.
Town05/route/start는 이후 기존 Main stack/mission이 설정한다.

Stack 준비 후, mission 시작 전 핵심 확인:

```bash
ros2 node list --no-daemon
ros2 topic info /control/command/actuation_cmd --verbose
ros2 topic info /localization/kinematic_state --verbose
```

actuation writer가 하나인지 확인한다. Stock은 `/project/nmpc/active/control_cmd`와
`/project/nmpc/context` publisher가 없어야 한다. `Unknown topic`은 이 두 topic에서
정상이다. Adaptive 실제 ownership 전환은 기존 mission admission이 검사한다.
route 입력 전 trajectory가 없는 것은 정상이다.

재발 진단이 필요할 때만 별도 터미널에서:

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
python3 scripts/midterm_rehearsal_probe.py observe
# 진단 종료: Ctrl+C (관측기만 종료)
```

state/trajectory receipt·header age·callback interval, ROS clock, CARLA frame/elapsed,
차량 pose/speed, node/QoS/owner/CPU 정보를 새 폴더에 기록한다. NMPC node 내부의
callback 나이는 기존 `control.csv`와 wall timestamp로 대응한다. Threshold는 바꾸지 않는다.

## Adaptive — Terminal 1: CARLA

```bash
cd ~/Programming_Project
~/carla/CarlaUE4.sh -quality-level=Epic -windowed -ResX=1280 -ResY=720
```

CARLA 창이 뜬 후 Terminal 2를 실행한다. Stack이 Town05를 준비한다.
임의 map/weather 조작이나 추가 tick helper를 실행하지 않는다.

## Adaptive — Terminal 2: Stack

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
python3 scripts/midterm_rehearsal_probe.py preflight && \
  bash scripts/run_full_mission_main.sh stack --controller-mode nmpc_active --rviz false
```

`STACK EVIDENCE` 아래 `stack.log`에서 ego 생성과 map 준비를 확인한다.
route 입력 전 `Waiting for route/trajectory`는 정상이다. 반복되는 map loader 대기는
준비 완료가 아니다. Adaptive는 이 NMPC container 옵션이 필요하다.

## Adaptive — Terminal 3: HUD

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
ros2 launch project_support demo_hud.launch.py \
  project_root:="$PWD" config_file:="$PWD/configs/midterm_demo_adaptive.yaml"
```

HUD 화면이 안정화된 후 녹화를 시작하고 Terminal 4에서 mission을 시작한다.
대기 중 controller `--`는 정상이다. 정적 창 제목만으로 실제 controller를 판정하지 않는다.

## Adaptive — Terminal 4: Mission

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
bash scripts/run_context_adaptive_nmpc.sh mission --weight-mode adaptive
```

Road/Parking 모두 Context-Adaptive NMPC, adaptive actual이다.
Handoff 준비 중 live context가 없으면 `NMPC ACTIVE`와 빈 수치를 표시한다.
첫 실제 context 수신 후 `Context-Adaptive NMPC`와 live 값으로 표시한다. 추가 argument 불필요.
`--keep-parking-scene`는 이 CLI가 지원하지 않으므로 전달하지 않는다.
새 `CONTEXT EVIDENCE`의 `full.log`, `full_directory.txt`, `summary.yaml`을 확인한다.
자동 분석이 끝난 후 `summary.yaml: status: PASS`, Main `SUCCESS`, parking `PARKED`,
collision=0, RED violation 없음, solver failure=0을 확인해야 새 run 성공이다.

## Stock — Terminal 1: CARLA

아래 reset 절차 후 새 CARLA 세션으로 시작한다.

```bash
cd ~/Programming_Project
~/carla/CarlaUE4.sh -quality-level=Epic -windowed -ResX=1280 -ResY=720
```

## Stock — Terminal 2: Stack

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
python3 scripts/midterm_rehearsal_probe.py preflight && \
  bash scripts/run_full_mission_main.sh stack --controller-mode stock --rviz false
```

## Stock — Terminal 3: HUD

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
ros2 launch project_support demo_hud.launch.py \
  project_root:="$PWD" config_file:="$PWD/configs/midterm_demo_stock.yaml"
```

## Stock — Terminal 4: Mission

```bash
cd ~/Programming_Project
source scripts/midterm_demo_env.sh
env -u PARKING_NMPC_PREREQUISITE -u NMPC_WEIGHT_MODE -u NMPC_ADAPTIVE_SHADOW \
  PARKING_CONTROLLER_MODE=parking_follower \
  bash scripts/run_full_mission_main.sh mission --controller-mode stock
```

Road는 Autoware Stock MPC + longitudinal PID, parking은 기존 ParkingFollower다.
환경 변수에 남은 parking active mode를 위 명령이 명시적으로 배제한다.
NMPC 파일 삭제/revert는 필요 없다. Road HUD는 `Stock MPC + PID`, parking에서는
실제 `Parking follower`로 바뀐다. α/β/Solver/Segment NMPC 항목은 숨긴다.
Stock parking target/CTE는 현재 follower telemetry를 HUD가 받지 않으므로 `--`가
정상이다. 이전 Road 값을 재사용하지 않는다. 실제 기어 D/R은 계속 표시한다.

## 동일 조건과 카메라

두 모드 모두 `configs/full_mission_main.yaml`, candidate_0136 route/start,
`configs/parking/reverse_candidate_0136.yaml`, 동일 scene geometry를 사용한다.
2413 RED 정지→GREEN 재출발→2395 GREEN→Parking Approach→F/R/F/R이다.
신호 sequence는 같지만 controller별 도착 시각까지 동일하다는 의미는 아니다.
parking은 동일 maneuver 설정으로 각 run의 실제 handoff pose에서 생성되므로
path.yaml 좌표가 byte 단위로 같다고 주장하지 않는다. 경로를 강제로 바꾸지 않는다.

CARLA Epic 1280×720 창, HUD **1152×648** UI 20Hz / RGB 1280×720 10Hz / FOV 90 / postprocess ON을
두 모드에 동일 적용한다. 새 Town05 기본 weather를 사용하며 parking result의
`runtime.weather`가 동일한지 확인한다. 수동 weather 변경은 하지 않는다.
HUD는 기존 1920×1080 logical canvas를 0.6배로 표시한다. Layout/font 설정은 유지한다.

두 촬영 config의 `hud.signal_range_m`는 **35.0 → 8.0 m**다.
기존 경로 기준 차량 앞부분→정지선 거리가 8m보다 크면 Signal/RED/GREEN을 숨기고,
8m 이내이면 실제 live `TrafficLightGroupArray`의 상태를 표시한다.
기존 정지선 통과 후 3m까지의 표시·freshness/UNKNOWN 처리도 유지한다.
이는 HUD 표시 시점만 조정하며 신호 bridge/planner의 인식·감속·정지·재출발과 무관하다.
8m 경계와 축소창 가독성을 검증해 요청 기본값을 유지했다. 이번 표시 조정에서는
CARLA 주행을 재실행하지 않았으므로 CHASE 실주행 시점의 추가 1~2m 조정은 하지 않았다.

기존 stack의 `carla_spectator_follower`: ego 뒤 8 m, 위 3.5 m, pitch −15°.
기존 `world.on_tick` 관찰로 spectator transform만 갱신한다. 별도 helper는 없다.
녹화 대상은 HUD 창의 **CHASE**: ego 뒤 6 m, 위 3.2 m, pitch −12°.
HUD는 자신의 RGB/collision 센서만 소유하며 vehicle/world 설정을 제어하지 않는다.
F3의 HIGH CHASE/SIDE/TOP은 기존 기능이지만 전체 영상은 CHASE 하나를 권장한다.
단축키는 유지: F1 HUD, F2 Full/Minimal, F3 CHASE→HIGH CHASE→SIDE→TOP→CHASE,
F4 Overlay, F5 Map, F9 Screenshot. 촬영용 compact layout 자체는 변경하지 않았다.
촬영 config는 debug overlay/minimap을 끄고 핵심 숫자만 표시한다.
compact PARKED 패널은 position만 표시한다. 기존 static scene의 yaw는 전진 슬롯
방향이므로 후진 maneuver의 완료 yaw로 사용하지 않는다. 실제 yaw 판정은 result.yaml이다. F2로 핵심
정보를 숨길 필요가 없다. stale 경고는 촬영 모드에서도 유지한다.

## 녹화와 스크린샷

현 환경에는 GNOME Shell 42.9와 ffmpeg가 있으며 OBS는 확인되지 않았다.
`gsettings get org.gnome.shell.keybindings show-screenshot-ui`는 `['Print']`다.
설치 없이 GNOME의 Print Screen 촬영 UI에서 동영상 모드/영역을 선택해 직접
시작·종료한다. HUD 창 전체를
선택하고 알림·터미널이 겹치지 않게 한다. 짧은 10초 녹화로 저장/재생을 먼저 확인한다.
오디오 설정은 필수 아니다. 원본 전체 영상을 저장하고 편집본만 필요한 길이로 만든다.
영상은 저장소 밖 `~/Videos` 등에 보관한다. 자동 녹화 프로그램은 추가하지 않았다.

F9는 HUD 합성 PNG를 `results/midterm_demo/screenshots/adaptive/` 또는 `stock/`에
새 timestamp로 저장한다. 추천 4~6장:

1. 일반 주행 + controller/Speed/Target
2. 커브 + 실제 α 상승
3. 2413 RED 완전정지
4. Parking reverse/cusp + Gear
5. final goal β 활성
6. PARKED 최종 정지

## 편집용 장면과 timestamp

| 장면 | 촬영에서 확인할 것 |
| --- | --- |
| START/직선 | Adaptive identity, β=0. 가속 때문에 α가 높을 수 있어 낮은 값을 강요하지 않음 |
| CURVE | α 상승과 정상 추종 |
| 2413 RED 접근 | Target 감소, β=0, α 상승 가능 |
| RED 완전정지 | Speed≈0, β=0, RED violation 없음 |
| GREEN | reference Target 복원과 재출발 |
| 2395 | GREEN 통과 |
| Parking handoff | ROAD/SIGNAL/APPROACH에서 PARKING으로 전환 |
| CUSP 1/2/3 | 정지→기어 확인→F/R/F/R. α≈1, β=0 |
| BETA activation | 마지막 segment 실제 goal에서만 0→증가→near 1 |
| PARKED | 최종 정지/완료. 종료 후 live 숫자는 freshness에 따라 사라짐 |

`scripts/midterm_demo_timestamps.py`는 완료 evidence만 읽는다. source를 수정하지
않고 output 기존 파일이 있으면 실패한다. Stock은 NMPC 값이 없다.

```bash
cd ~/Programming_Project
# 현재 성공 run의 실제 디렉터리를 사용한다. 아래는 보존된 accepted run 예제다.
python3 scripts/midterm_demo_timestamps.py \
  results/context_adaptive_nmpc/full_mission/20261110T185638_417295Z \
  /tmp/accepted_adaptive_edit_cues.yaml
# Stock 새 성공 run: source는 results/main_full_mission/mission_<UTC> 디렉터리
# python3 scripts/midterm_demo_timestamps.py "$STOCK_RESULT" /tmp/stock_edit_cues.yaml
```

`sim_cue`는 **simulation 경과 시간**이며 영상 00:xx와 자동으로 같지 않다.
Adaptive의 observer가 있을 때 wall epoch도 제공한다. 영상의 START/신호 전환과
wall timestamp를 맞춰 offset을 기록한다. Stock wall 자료가 없으면 시각적으로
cue를 맞추고 unavailable 이벤트는 수동 표시한다. 과거 cue를 새 영상 시각으로 쓰지 않는다.
β 전환은 매우 짧을 수 있으므로 원본을 보존하고 편집에서 일시정지/느린 재생을 쓴다.

## 발표 그래프

원본: `results/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/`.
발표용 복사본(내용·축·구간·데이터 모두 동일):

- `results/midterm_demo/alpha_beta_timeline_presentation.png` / `.svg`
- `results/midterm_demo/weights_timeline_presentation.png` / `.svg`

한 장씩 슬라이드 폭에 맞춰 사용한다. 한국어 설명은 PPT에
“α: 기동 요구도 / β: 최종 목표 정밀도 요구”로 붙인다.
그래프의 handoff 공백은 해당 controller solve가 없는 구간이다. 메우거나 삭제하지 않는다.
weights는 초기 engineering configuration이며 최적화 결과로 설명하지 않는다.

## Cleanup / Adaptive → Stock reset

가장 재현성 높은 촬영 전환은 **mission 정상 종료와 복원 확인 → HUD 종료 →
기존 owner stack 종료 → CARLA 종료 → 새 세션**이다. 동일 mode에서 stack 재사용이
가능하더라도 촬영 절차에서는 사용하지 않는다. 각 영상마다 CARLA와 stack을 모두 재시작한다.

1. Mission이 끝날 때까지 기다린다. 중단은 Terminal 4 Ctrl+C 한 번 후 cleanup이
   끝날 때까지 기다린다. mission/controller의 kill -9, 전체 ROS pkill, ego destroy는 사용하지 않는다.
2. Adaptive `controller_ownership.yaml`과 validation에서 converter restoration,
   road publisher release, parking release를 확인한다. Main result의
   `cleanup_errors: []`, parking의 `barriers_restored: true`, scene cleanup 확인.
   기존 signal controller가 원래 신호 상태를 복원한다.
3. Stack이 살아 있는 동안 Terminal 4:

   ```bash
   cd ~/Programming_Project
   source scripts/midterm_demo_env.sh
   bash scripts/run_full_mission_main.sh clean
   ```

   Main ledger에 기록된 retained parked MKZ만 제거한다. ego나 unowned actor를
   삭제하지 않는다. 기본 mission은 pair를 이미 정리하므로 대개 idempotent다.
   별도 `scene-clean`/수동 actor 삭제는 필요 없다.
4. Terminal 3 ESC 또는 Ctrl+C: HUD 소유 센서 정리 완료를 기다린다.
5. Terminal 2 Ctrl+C: stack owner의 종료를 기다린다. 다시 interface를 겹쳐 띄우지 않는다.
   Adaptive converter 복원은 standalone process를 남길 수 있다. `ros2 node list`에서
   `/autoware_raw_vehicle_cmd_converter` 중복 여부와
   `ros2 topic info /control/command/actuation_cmd --verbose`의 publisher 수를 확인한다.
   새 stack 전 이전 run의 `controller_ownership.yaml`에서 `label: restored`의 PID와
   명령을 확인하고, `ps -p <PID> -o pid,ppid,args`가 같은 **이전 복원 converter**일 때만
   `kill -INT <PID>`로 종료한다. PID를 복사해 고정하지 않는다. 정상 새 stack의
   actuation publisher는 하나여야 한다. 중복이면 mission을 시작하지 않는다.
6. Terminal 1 Ctrl+C로 CARLA 서버를 종료한다. `ps -C CarlaUE4-Linux-Shipping -o pid,stat,comm`
   및 `ss -ltnp 'sport = :2000'`으로 **process와 listener가 사라진 것을 확인**한 뒤
   새 CARLA/Stock stack/HUD/mission 순서로 시작한다. Ctrl+C 출력만으로 종료를
   판단하면 `Address already in use`가 발생할 수 있다. 종료가 멈추면 이번 촬영에서
   직접 시작한 CARLA PID를 확인해 `kill -TERM <확인한_PID>`로 종료를 요청한다.
   이번 환경에서는 TERM 후에도 서버가 남는 경우가 있었다. clean·stack 종료 완료 후
   같은 PID/executable/start time이 확실하고 TERM에도 응답하지 않을 때만 마지막으로
   `kill -KILL <확인한_PID>`를 사용한다. 포트 해제를 다시 확인한다.
   알 수 없는 프로세스나 전체 ROS에 신호를 보내지 않는다.

주차 입구 barrier 안에서 Ctrl+C로 중단하면 기존 cleanup이 barrier를 복원하는 동안
Main 접촉이 기록될 수 있다. 이를 성공/benign으로 처리하지 않는다. 정상 촬영은 PARKED와
mission cleanup 완료까지 기다린다. 중단한 영상은 폐기하고 fresh session으로 다시 시작한다.

실패해 restoration/cleanup 확인이 안 되면 다음 mission을 같은 stack에서 실행하지
않는다. 실패 evidence를 보존하고 위 정상 종료 후 새 세션으로 재시작한다.

## 촬영 직전 / 문제 확인

ROS 환경 source 후 별도 대기 터미널에서 읽기 전용 확인:

```bash
nvidia-smi
free -h
ps -C CarlaUE4-Linux-Shipping -o pid,comm
ros2 node list --no-daemon | wc -l
ros2 topic info /control/command/control_cmd --verbose
ros2 topic info /trajectory_follower/control_cmd --verbose
ros2 topic info /control/command/actuation_cmd --verbose
ros2 topic echo /parking/status --once
timeout 5 ros2 topic hz /planning/trajectory
```

node 수는 절대 고정값이 아니라 중복 stack 탐지 참고용이다. route 없는 대기 중
trajectory가 없는 것은 정상이다. Stock에서는 `ros2 node list`에 활성 NMPC
controller/gate가 없어야 하고, Adaptive 실제 값은 다음으로 확인한다.

```bash
ros2 topic echo /project/nmpc/context --once
```

Stock은 이 topic의 publisher가 없어야 한다. `ros2 topic info`로 먼저 확인하면
없는 topic을 기다리지 않는다. Stock actual NMPC command=0은 실행 topology 및
parking result의 `parking_controller_mode`와 함께 확인한다.
freshness/solver/ownership 오류는 촬영 성공으로 처리하지 않는다.
세부 stdout은 기존 runner의 새 evidence 로그에 저장된다. HUD가 이를 삭제하지 않는다.
기존 TensorRT/bevdet setup 누락 경고는 알려진 환경 경고이며 신규 기능 실패와 구분한다.

## 이번 준비의 검증 상태 (2026-11-11)

촬영 HUD 표시 후속 변경: 1152×648 / signal range 8.0m. Config load·실제 signal
callback의 8m 경계·RED/GREEN·stale·α/β·F3 순환 포함 HUD 검사 53 passed.
저장된 실제 rehearsal 값을 사용한 짧은 offline GUI 확인에서 실제 창 1152×648과
기존 font/layout 가독성을 확인했다. CARLA/ROS에 값을 재생하거나 제어하지 않았다.
새 Full Mission은 실행하지 않았다. 아래 완주 기록은 이 표시 변경 전의 evidence다.

- Adaptive HUD OFF: `20261111T124945_308350Z`, SUCCESS/PARKED.
- Adaptive HUD ON: `20261111T130132_313398Z`, SUCCESS/PARKED.
  Collision/RED violation/ownership conflict/STALE_STATE/INVALID_REFERENCE=0.
  β는 Road/signal/cusp=0, final segment에서만 활성화, maximum=1.
- Stock HUD ON: `mission_20261111T130923_460684Z`, SUCCESS/PARKED.
  Main collision=0, Parking collision=0, 신호 PASS. 154 graph samples에서
  NMPC actual/context publisher=0, NMPC node 없음, HUD α/β rows=0.
- 두 HUD 모두 attach 1회, timeout 0, 종료 후 HUD sensor 0. UI median 19.96 FPS.
  Adaptive audit의 전체 cleanup=false는 Main 소유 collision sensor 144의 정상 제거와
  겹친 결과이며 HUD 소유 센서 cleanup=true와 분리한다.
- 전체 기능 회귀 634 passed, 3 linter deselected. 최종 build/compile PASS.
- 548개 source/config/accepted 파일 hash 대조: control/accepted evidence 변경 0.
- HUD ON 실패 분리 run은 CARLA frame·ROS clock 정지와 state receipt 단절을 확인했다.
  HUD RGB 부하 감소와 timeout 시 센서 보존 후 두 촬영 run 모두 완주했다.
  엔진 내부 GPU stall의 세부 원인까지 계측한 것은 아니다.
- 과거 Stock 실패의 실제 exception은 SIGINT다. 접촉은 마지막 parking sample보다
  27~29 frame 뒤, sensor 제거·barrier 복원 순서와 맞고 복원 barrier bbox가 차량과 겹친다.
  정확한 mesh/impulse/contact point는 과거 로그에 없어 확정할 수 없다. 접촉 3건을
  무시하거나 삭제하지 않았다. 상세한 확정/추론 범위는 repro README에 기록했다.
- 완주 뒤 적용한 표시 전용 변경: handoff의 잘못된 Parking follower 이름 방지,
  compact PARKED의 전진 scene yaw 숨김. 회귀로 검증했으며 이를 위해 full mission을
  다시 반복하지 않았다. 제어·freshness·solver·geometry는 변경하지 않았다.

촬영 실행은 위 fresh-session 절차로 준비됐다. 과거 접촉의 mesh 단위 확정은 미해결
조사 항목으로 남기며, 전체 forensic acceptance가 모두 완료됐다고 주장하지 않는다.

## 최종 촬영 체크리스트

- [ ] GPU/RAM 확인, 다른 GPU 작업/테스트 종료
- [ ] 모든 ROS 터미널에서 midterm_demo_env.sh source
- [ ] fresh CARLA Epic 실행, preflight PASS
- [ ] Town05/동일 weather
- [ ] Main stack 하나, 정확한 controller mode
- [ ] Adaptive HUD CHASE 안정화, controller 실제 값 확인
- [ ] Adaptive 녹화 시작 후 mission 시작
- [ ] 직선 / 커브 / α 변화
- [ ] 2413 RED 정지 / β=0 / GREEN 재출발
- [ ] 2395 GREEN 통과
- [ ] Parking handoff / F/R/F/R / cusp 정지·기어 전환
- [ ] 최종 goal β activation / PARKED
- [ ] 새 evidence SUCCESS/PARKED·collision 0·신호·solver 확인
- [ ] Adaptive 녹화 종료
- [ ] clean 완료 / HUD 종료 / stack 종료 / 복원 converter 종료
- [ ] CARLA 종료·2000 포트 해제 / 새 CARLA / Stock preflight PASS
- [ ] Stock controller / ParkingFollower / NMPC actual command 0 확인
- [ ] Stock HUD CHASE 안정화 / α·β 가짜 값 없음
- [ ] Stock 녹화 시작 / 동일 주요 구간 / PARKED / 녹화 종료
- [ ] Stock evidence·cleanup 확인
- [ ] 스크린샷 4~6장
- [ ] α/β graph 확보 / weights graph 확보
- [ ] 영상 wall timestamp와 편집 cue 맞춤
- [ ] PPT 제작; 추가 기능 개발 중단
