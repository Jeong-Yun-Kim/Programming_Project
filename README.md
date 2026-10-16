# CARLA / Autoware controller 실험

CARLA 0.9.16 Town05와 `vehicle.lincoln.mkz_2020`에서 Autoware stock lateral MPC + longitudinal PID baseline을 실행한다. Lincoln MKZ accel map 및 기존 vehicle command gate 설정을 사용한다.

시나리오 자동 goal, RViz 2D Goal Pose, 같은 세션의 반복 주행, run별 CSV와 headless 분석을 지원한다.

```bash
source ros2_ws/install/setup.bash
ros2 launch project_support baseline.launch.py goal_mode:=scenario scenario:=straight_30m
# 위 launch를 종료한 뒤 실행
python3 scripts/run_experiment.py --controller stock --scenario curve_01 --runs 5
python3 scripts/analyze_experiment.py --controller stock --scenario curve_01
```

[전체 실행·분석 workflow](docs/experiment_workflow.md)에서 빌드, 세션 재사용, RViz, 필터 조건과 결과 경로를 확인할 수 있다. 결과는 `results/<controller>/<scenario>/`, 그래프와 지표는 그 아래 `analysis/`에 저장한다.

[Demo HUD](docs/demo_hud.md)는 기존 Stock/full mission 위에 독립 실행하는 발표용 CARLA camera·상태 화면이다. 차량 제어나 simulation tick을 소유하지 않는다.
