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
