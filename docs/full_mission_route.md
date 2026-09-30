# Town05 full mission 경로 조사

`python3 scripts/select_full_mission_route.py --capture`는 실행 중인 CARLA 0.9.16 Town05에서 주차 공간과 연결 경로를 조사한다. `straight_30m`, `curve_01`, baseline, 실행·분석 코드 및 `configs/scenarios.yaml`은 변경하지 않는다. `--append-scenario`는 제공하지 않는다.

## 주차와 경로 선택

- OpenDRIVE의 모든 parking lane section과 `SM_ParkingBarrier*`의 실제 transform으로 탐색 영역을 만든다. Parking lane annotation이나 barrier 좌표 자체를 parking goal로 사용하지 않는다.
- barrier를 15 m 이웃 기준으로 묶고, 주변 driving waypoint와 방향·거리를 측정한다. 인접 차로의 오른쪽 입구를 조사하며 barrier 사이와 주변을 0.75 m 간격으로 검사한다. 모든 cluster를 조사하므로 ROS x≈−55 branch와 x≈−143의 다른 barrier도 포함된다.
- 슬롯은 Lincoln MKZ 설정 치수에 여유를 더한 5.8 × 2.8 m 공간이다. footprint의 지면·높이, 건물·벽·정적 주차차량 bounding box, 여러 높이의 수평 ray와 driving lane 침범을 검사한다. Ground/Terrain은 barrier lot이라는 공간 근거가 있을 때만 허용한다. 지면 응답이 없는 공간은 검증된 공간으로 취급하지 않는다.
- 입구 및 슬롯까지 통로도 차량 폭으로 검사한다. 0.3 m 간격의 지면 표본 간 단차가 8 cm를 넘으면 `curb_review_required`, 18 cm를 넘으면 탈락한다. 이 표본 검사는 MKZ의 실제 연석 통과나 회전 궤적 성공을 보증하지 않는다.
- approach는 입구와 나란한 driving waypoint보다 도로 진행 방향으로 12 m 또는 18 m 앞이다. 실제 도로 route goal과 approach는 같은 위치이며, entrance와 parking goal은 별개다. `parking_lot_distance_m`는 approach→entrance 직선거리이고 `approach_to_entrance_road_distance_m`는 도로 진행거리다.
- 주차 조사 이후 approach에서 `previous(2 m)`를 분기 탐색하고, 결과를 뒤집어 정방향 경로를 만든다. 시작점은 Town05 driving waypoint에서 자유롭게 선택한다. baseline 시작점 일치나 static Lanelet2 연결을 주차 조사 선행조건으로 사용하지 않는다.
- 최초 직선 ≥30 m, 첫 실제 신호등 전에 완성된 커브 및 5 m 추가 주행, 첫 신호등이 전체 거리의 25–72% 구간, 신호등 이후 ≥50 m 주행 및 추가 커브를 요구한다. 200–300 m, 최초 직선 30–60 m, 신호등→후속 커브 ≥50 m, 실제 lot와 양옆 NPC 공간을 우선한다. 첫 신호등을 건너뛰고 뒤 신호등으로 바꾸지 않는다.
- Lanelet2 `following only` 결과는 `lanelet2_static`에 기록하는 참고 정보다. `disconnected`로 주차 조사를 생략하거나 후보를 탈락시키지 않는다.

## 닫힌 barrier와 조건부 미리보기

현재 Town05에는 주차장과 빈 슬롯이 실제 존재하지만, 지정된 cluster의 중앙 입구에는 내려간 barrier가 있다. 기본 조사는 닫힌 barrier를 장애물로 검사한다. 이 상태에서 출력되는 노상 parking lane 대안과 주차장 진입형 후보는 `parking.kind`로 구별한다.

barrier를 열었을 때의 경로를 **환경 변경 없이** 미리 계산하려면:

```bash
python3 scripts/select_full_mission_route.py --model-open-barriers --capture \
  --output configs/generated/conditional/full_mission_01.yaml
```

이 모드는 실제 CARLA의 지면·공간을 사용하며 확인된 parking barrier의 bounding box/ray hit만 계산에서 제외한다. 목표 슬롯과 다른 장애물 검사는 유지한다. `entrance_status: requires_barrier_open`, `required_barrier_ids`, `validation_status: conditional_barrier_open_required`, `world_modified: false`를 기록한다. **barrier를 실제로 열거나 제거하지 않으며, 현재 입구가 통과 가능하다는 뜻이 아니다.** `eligible`은 해당 조사 모드의 기하학·경로 순서 조건 통과를 뜻한다. 실행 완료나 실제 주차 성공 판정이 아니다.

## Autoware 실제 검증

기본 실행은 `/api/routing/set_route_points`를 탐색하고, 없으면 `autoware.status: not_verified`로 남긴다. 실제 요청은 다음 플래그로 실행한다.

```bash
python3 scripts/select_full_mission_route.py --validate-autoware --capture
```

ROS/Autoware workspace가 source된 셸에서 사용한다. SetRoutePoints는 요청에 start 필드가 없고 **현재 localization**에서 시작한다. 따라서 후보 start와 위치 1 m·yaw 10° 이내인 정지 차량에서만 주요 waypoint→parking approach를 요청한다. 기존 route가 있으면 보존하고 `not_verified`로 남긴다. 차량·localization을 재배치하거나 engage하지 않는다.

`route_set`은 서비스 성공, `trajectory_generated`는 요청 뒤 동일 start/goal의 새 route와 새로운 planning trajectory까지 수신한 상태다. 서비스 실패, timeout, 다른 start, stale trajectory를 성공으로 표시하지 않는다. 실제 서비스의 planner rejection만 `route_rejected`로 기록한다. trajectory 생성은 전체 주차 동작 완료를 뜻하지 않는다.

## 산출물과 화면

출력 YAML과 같은 디렉터리에 저장한다. 모든 pose는 **ROS map 좌표 m, yaw rad**로 CARLA y/yaw 부호를 반전한다.

- `full_mission_01_survey.yaml`: live 세션, map hash, parking lane·barrier cluster, 실제 거리, 지면/ray 조사 수 및 실패 원인.
- `full_mission_01_candidates.yaml`: 후보 점수·조건·탈락 이유와 3개 shortlist 요약.
- `full_mission_01_shortlist.yaml`: 후보별 start, 거리, curve, signal OpenDRIVE ID, approach/goal, Autoware 상태와 전체 reference path.
- `full_mission_01.yaml`: 추천 초안. `configs/scenarios.yaml`에는 자동 반영하지 않는다.
- `full_mission_01_overview.png`, `full_mission_01_parking_slot.png`: 측정된 경로와 확대 슬롯 평면도.
- `full_mission_01_live.png`, `full_mission_01_parking_live.png`: `--capture` 사용 시 실제 CARLA camera 이미지.

Debug 색은 START green, route blue, 첫 신호 stop red, entrance orange, approach yellow, goal cyan, slot boundary white다. spectator는 추천 경로 상공에 배치한다. 디버그 유지시간은 simulation time 600초다. 카메라 캡처에는 기존 world tick을 사용하고 임시 센서를 제거한다. 신호등 상태 변경, ego/NPC 생성 및 `world.tick()`은 하지 않는다.

```bash
python3 -m pytest -q tests/test_full_mission_route.py
```

회귀 검사는 첫 신호등 누락 방지, 초기 커브 탈락, static disconnected 비탈락, 역방향 탐색의 정방향 순서, Terrain의 근거별 취급, 지면 미응답·주행차로 침범·장애물 검출 및 baseline YAML 보존을 포함한다.

## candidate_0136 물리 검증 (2026-09-28)

`scripts/validate_full_mission_route.py`는 기존 conditional shortlist의 **128개 reference waypoint**를 그대로 읽는다. LIVE OpenDRIVE hash와 각 `road_id/lane_id/s` 좌표, 모든 controlling traffic light를 다시 대조한다. 경로를 재탐색하거나 baseline을 수정하지 않는다. 측정 결과는 `configs/generated/validation/` 아래 별도로 보존하며, 같은 출력 디렉터리가 이미 있으면 UTC suffix를 붙여 이전 증거를 보존한다.

| 위치 | 시작점부터 거리 (m) | ROS map (x, y) |
|---|---:|---|
| START | 0 | (-184.588852, 64.352577) |
| 첫 커브 시작 / 끝 | 46.000 / 85.704 | (-184.601532, 110.352570) / (-159.635635, 135.576385) |
| STOP 2413 | 95.033 | (-150.307159, 135.504333) |
| 두 번째 커브 시작 / 끝 | 155.647 / 209.614 | (-89.695114, 135.034042) / (-55.063148, 100.557823) |
| 추가 STOP 2395 | 200.851 | (-56.346180, 109.204987) |
| Parking approach | 237.523 | (-54.893486, 72.649040) |
| Entrance | approach에서 직선 13.704 | (-61.438404, 60.610279) |
| Goal | entrance에서 7.000 | (-68.438283, 60.569047) |

첫 커브 끝→2413 정지선은 **9.329 m**로 짧다. 2413→두 번째 커브는 **60.614 m**, 두 번째 커브 끝→approach는 **27.909 m**다. 두 번째 커브에는 **추가 신호 2395**가 있으므로 “신호 하나만 있는 시연”으로 설명하면 안 된다. RED 정지/GREEN 재출발의 Autoware 동작은 아직 검증하지 않았다. static following-only disconnection은 탈락 근거로 사용하지 않는다.

Barrier는 actor가 아닌 `SM_ParkingBarrier3_SM_0`, `SM_ParkingBarrier4_SM_0` environment object다. 중심 transform은 각각 ROS (-61.398449, 57.092354), (-61.478359, 64.128204). 회전된 bbox의 중앙 틈은 **0.891 m**로 MKZ 폭 **1.837 m**보다 좁다. barrier를 실제 임시 비활성화한 뒤 입구 평면의 양쪽 ray로 측정한 폭은 **8.132 m**다. 이 값은 입구 단면 측정이며 전체 주행 경로의 최소 폭을 뜻하지 않는다.

도로→slot 방향을 최대 0.5 m 간격, 중앙 및 좌우 0.92 m에서 측정한 CSV를 저장한다. 중앙 도로 z≈0.05545에서 보도 z≈0.20784로 **0.15239 m** 올라간다. slot 지면은 z≈0.19917이다. MKZ 실측 bbox 4.89238 × 1.83671 m는 5.8 × 2.8 m slot보다 길이 0.90762 m, 폭 0.96329 m 작다. 목표 자세 정렬 시 한쪽 여유는 각각 약 0.454 / 0.482 m다. 양옆 ±3.2 m에 추가 NPC 슬롯을 둘 공간은 footprint 검사를 통과하지 못했으므로, 양옆 NPC 배치 가능이라고 주장하지 않는다.

검증 모드는 cubic 곡선의 끝점·방향을 실제 approach/goal에 맞춘 저속 통과 시험이다. 경로상 차량을 teleport하지 않는다. 초기 spawn 후 simulation time 2초간 안정화하고, 충돌·pitch·roll·z·속도·진행 정체를 기록한다. goal 0.65 m 이내 도달은 **진입 통과**이며 자동 주차/최종 정렬 성공을 뜻하지 않는다. 임시 차량과 collision sensor를 제거하고 barrier 복원을 ray로 확인한 후 캡처한다. 기본 실행은 환경을 변경하지 않고, `--model-open-barriers`는 계산상 preview만 수행한다. `--drive-probe`는 별도 명시 옵션이며, synchronous world의 tick 소유권을 가져오거나 world settings를 바꾸지 않는다.

```bash
# 읽기 전용 preview
python3 scripts/validate_full_mission_route.py --model-open-barriers

# 실제 barrier 임시 처리 + 독립 MKZ 통과 측정 + 캡처
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
python3 scripts/validate_full_mission_route.py \
  --temporarily-hide-entry-barriers --drive-probe --capture --validate-autoware \
  --output-dir configs/generated/validation/candidate_0136_verified

python3 -m py_compile scripts/*full_mission*.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  tests/test_full_mission_route.py tests/test_full_mission_validation.py
```

`validation.yaml`에 해당 실행의 최종 판정·Autoware 상태·복원 여부를 기록한다. `vehicle_telemetry.csv`, `ground_profile.csv`, `probe_ground_profile.csv`는 원시 측정이다. `route_live.png` / `parking_live.png`는 원본 CARLA RGB이고, `_annotated.png`는 카메라 행렬과 저장된 측정 좌표를 투영한 설명용 overlay다. `parking_evidence.png`는 실제 주행 궤적과 높이 profile이다.

조사 중 두 차례 CARLA renderer가 캡처 단계에서 종료되었다. 첫 실패는 `configs/generated/validation/candidate_0136/validation.yaml`에 `not_verified`, 복원 확인 실패로 보존한다. 다음 실행 `candidate_0136_final`은 차량 제거·barrier 복원 후 캡처에서 실패했다. 서버 재시작으로 이전 runtime은 소멸했다. 이후 캡처보다 먼저 barrier를 복원하고, 카메라 시점을 100 m / yaw 90°로 조정하고 debug box 호출을 제외했다. 이 변경 후 두 장 캡처가 성공했다. 정확한 renderer crash 원인은 확정하지 않았다. SIGINT/SIGTERM과 일반 예외에서는 복원을 시도하지만 서버 자체 종료나 SIGKILL에서는 API 복원을 보증할 수 없다.

최종 산출물은 **`configs/generated/validation/candidate_0136_verified/`**다. 별도 Town05 world, asynchronous fixed delta 0.05초에서 전체 검증이 성공했다. 판정은 **CONDITIONALLY VERIFIED**: runtime barrier 처리 필요, Autoware route/trajectory는 `not_verified`다. 충돌 0회, 최고 속도 0.857 m/s, 최대 pitch 2.923° / roll 3.403°, z 범위 0.15232 m, goal 중심까지 최종 거리 0.636 m. 차량·센서 제거와 barrier 복원을 `cleanup_audit.yaml`에서 별도 재확인했다. `full_mission_01_validated.yaml`은 128개 waypoint를 보존한 별도 경로 산출물이며 `configs/scenarios.yaml`에 등록하지 않았다. 기존 baseline 파일은 세션 시작 상태 대비 SHA-256 동일함을 확인했고, py_compile 및 full mission 관련 **19개 테스트**가 통과했다.
