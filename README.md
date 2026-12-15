# CARLA + Autoware 통합 주행과 정밀주차

Town05에서 Lincoln MKZ 2020으로 신호 대응, 정지 인계, F/R/F/R 주차를 실시간 수행한다. Autoware Stock, Fixed NMPC, Context-Adaptive NMPC를 지원한다. 12월 15일 동일 조건 한 블록에서 세 모드 모두 PARKED에 도달했다.

[발표 당일 실행 명령](docs/final_live_demo.md) · [최종 호스트 점검·리허설](docs/final_host_rehearsal.md) · [동일 조건 성능과 안전 복구](docs/adaptive_safety_recovery.md) · [의존성·지도·GitHub 제출 범위](docs/final_submission.md) · [알고리즘 발표자료](docs/presentation_nmpc.md)

## 기존 Stock 개별 실험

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

[Main Full Mission](docs/main_full_mission.md)은 NPC 없이 신호와 F/R/F/R 후진 주차를 연결하는 별도 개발용 시나리오다. 도로 속도 상한은 11.11 m/s이며, 기존 NPC 검증 시나리오와 주차 저속 설정은 유지한다.

[Common NMPC Road + Parking 통합](docs/nmpc_parking_control.md)은 동일 Core로 실제 Full Mission SUCCESS/PARKED와 strict stationary handoff를 검증했다. [최종 검증 evidence](configs/generated/validation/nmpc_full_mission_20261111/README.md)에 성공 결과와 실패→해결 과정, 테스트 결과를 보존했다. 현재 α/β 스케줄러와 도로 정지 유지는 [Adaptive 설계](docs/context_adaptive_nmpc.md)와 [12월 15일 검증](docs/adaptive_safety_recovery.md)에 기록했다.
