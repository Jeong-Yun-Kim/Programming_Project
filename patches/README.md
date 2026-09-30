# CARLA steering reset

`carla-steering-reset.patch`는 현재 로컬 Autoware interface에 적용하는 준비 전용
패치다. 패키지 경로에서 한 번 적용한다.

```bash
patch --forward -p1 -d ~/autoware/src/universe/autoware_universe/simulator/autoware_carla_interface \
  -i ~/Programming_Project/patches/carla-steering-reset.patch
```

현재 underlay는 symlink install이므로 interface 프로세스를 재시작하면 적용된다.
복사 설치 환경에서는 `autoware_carla_interface`도 다시 빌드해야 한다.

`/carla/steering_reset` (`std_srvs/srv/SetBool`)의 true 요청은 실제 차량 정지와
최근 gate disengage 보고를 확인한다. interface의 기존 tick/control owner가
중립 조향·throttle 0·brake 1을 적용하며 기존 조향 1차 모델(tau=0.2 s)을 사용한다.
이 준비 모드에서만 stock actuation callback을 무시한다. false 요청 또는 engage
보고로 모드를 해제하면 기존 주행 경로를 그대로 사용한다. topic remap이나 relay는 없다.

Manager는 모드 진입 응답 후 pose/velocity를 reset하고, reset 이후의 실제
SteeringReport가 0.03 rad 이내에서 0.5초 연속 유지되어야 진행한다. 중립 hold는
route 준비까지 유지하고 engage 직전에 해제 응답을 확인한다. 5초 제한은 유지한다.
timeout에는 angle, report 수신/ROS age, stamp, reset_ros/age, odometry speed,
CARLA velocity/speed, gate_engaged가 출력된다.

ROS/underlay/overlay sourcing 후 검증:

```bash
python3 -m pytest -q tests \
  ros2_ws/src/project_support/test/test_run_conditions.py \
  ros2_ws/src/project_support/test/test_steering_reset_interface.py
```

## Parking MVP ownership

`carla-parking-ownership.patch`는 위 steering-reset 패치가 적용된 interface에
추가한다. 기존 CARLA tick/control writer를 유지하고 parking 모드일 때만
Stock actuation callback을 무시한다. 주차가 끝나 정지한 뒤 소유권을 반환한다.

```bash
patch --forward -p1 -d ~/autoware/src/universe/autoware_universe/simulator/autoware_carla_interface \
  -i ~/Programming_Project/patches/carla-parking-ownership.patch
```

symlink install에서는 stack 재시작으로 반영된다. `/carla/parking_mode`
(`std_srvs/srv/SetBool`)는 disengage/실측 정지를 확인한다.
`/carla/parking/control` (`std_msgs/msg/Float64MultiArray`) 값은
`[throttle, brake, CARLA normalized steer, signed gear]`다.
기어는 +1/-1이며 정지·제동 상태에서만 변경한다. 0.75초 동안 명령이 없거나
주차 중 road engage가 들어오면 parking 소유권을 유지하면서 제동한다.

CARLA가 실행 중인 빈 Town05에서 단계별 시험:

```bash
bash scripts/run_full_mission_parking.sh plan --load-town05
bash scripts/run_full_mission_parking.sh drive
bash scripts/run_full_mission_parking.sh drive --reverse-fixture-m 0.30
```

기존 Stock ego가 있으면 fixture는 실행을 거부한다. 시험 차량과 collision sensor,
월드 tick 설정, 두 barrier 상태는 종료·오류·SIGINT/SIGTERM 때 복원한다.
실행 기록은 `results/parking/<UTC timestamp>/{result.yaml,path.yaml,telemetry.csv}`.
경로/차량 pose는 ROS map 좌표이며 실제 주차 시작 pose에서 계획한다.
barrier 외 static bbox 및 주차칸 옆·뒤 경계를 차량 footprint로 검사한다.
전진/후진 속도 상한 1.2/0.8 m/s, 기어 변경은 0.08 m/s 미만에서 제동·확인,
성공은 위치 0.30 m/방향 5도/속도 0.05 m/s 이내에서 1초 유지다.

통합 실행은 별도 터미널에서 순서대로 시작한다. CARLA는 Epic 품질로 시작한다.

```bash
~/carla/CarlaUE4.sh -quality-level=Epic -windowed -ResX=1280 -ResY=720 -nosound
```

stack 시작 후 `bash scripts/run_full_mission_parking.sh mission` 한 명령으로
신호 READY 대기 → road experiment → parking handoff를 실행할 수 있다.
아래는 각 과정을 따로 실행하는 명령이다.

parking wrapper의 stack은 `configs/parking_sensor_mapping.yaml`을 선택한다.
Stock lightweight 설정의 LiDAR/IMU/GNSS를 그대로 유지하며, 이 시연에서 사용하지
않는 RGB camera만 제외한다. Town05 두 번째 커브에서 발생한 UE4
`FSkeletalMeshSceneProxy` / `Render_CARLA` scene-capture 경로를 제외하는 설정이다.
Low 품질에서는 일반 spectator 화면에서도 같은 렌더러 충돌이 재현되어 Epic을 사용한다.
기존 baseline/signal launch의 기본 sensor mapping은 그대로다.

```bash
bash scripts/run_full_mission_parking.sh stack
bash scripts/run_full_mission_parking.sh controller -p timeout_s:=420.0
bash scripts/run_full_mission_parking.sh handoff --timeout 420
# controller의 READY: 2413 RED + 2395 GREEN received 확인 후:
bash scripts/run_full_mission_parking.sh experiment shutdown_on_complete:=true run_timeout_s:=300.0
```

handoff는 기존 manager의 성공·cleanup 완료, Approach 1.5 m/방향 0.25 rad 이내,
실측 속도 0.1 m/s 미만 0.5초 유지, gate disengage를 모두 기다린다.
road manager의 CSV/종료 절차와 주차 명령은 겹치지 않는다.
