# 구현 검증 기록

검증일: 2026-09-20 (Asia/Seoul). 실행 중인 CARLA 0.9.16 서버에 연결했다. 처음 맵은 Town10HD_Opt였으며 기존 CARLA interface launch가 Town05를 로드했다. 검증을 위해 생성한 ROS stack은 종료했고 CARLA 서버는 유지했다.

## 정적/수치 검증

- `python3 -m py_compile`: support node, launch, scripts, tests 모두 통과.
- `colcon build --packages-select project_support --symlink-install`: 성공.
- `source ros2_ws/install/setup.bash` 후 `python3 -m pytest -q tests/test_experiments.py tests/test_manager.py`: **8 passed**.
- `git diff --check`: 통과.
- git HEAD의 logger header와 AST 비교: 기존 **30개 컬럼/순서 모두 보존**, 총 37개.
- 설치된 SetRoutePoints, ClearRoute, RouteState, LaneletRoute 정의 및 stock routing adaptor/RViz 설정을 직접 확인했다.
- 회귀 테스트에서 CARLA `get_waypoint_xodr`와 `next(2m)`로 curve의 모든 driving waypoint 및 연결을 검증했다.
- 과거 baseline CSV 1개, 실패/빈 CSV, 단일 CSV의 CARLA raw 평가 및 여러 run의 headless PNG/summary 생성을 확인했다.

## 실제 주행

| 검증 | 결과 | 결과 파일 |
|---|---|---|
| straight 초기 2회, 같은 세션 | 2/2 goal 성공 | `results/stock/straight_30m/run_001..002.csv` |
| straight 수정 후 연속 5회, 같은 세션 | 5/5 goal 성공 | `results/stock/straight_30m/run_003..007.csv` |
| curve 연속 5회, 같은 세션 | 5/5 goal 성공 | `results/stock/curve_01/run_001..005.csv` |
| curve 전체 baseline launch 1회 | 주행 및 route cleanup 성공 | `results/stock/curve_01/run_006.csv` |
| straight 전체 baseline launch 1회, 종료 이벤트 수정 후 | 주행/route cleanup 성공, runner exit 0 | `results/stock/straight_30m/run_008.csv` |

총 nominal 주행은 **straight 8/8, curve 6/6 성공**이다. 전체 결과를 분석에 포함했다. 이 수치는 기능 회귀 검증이며 controller 성능 비교 결론으로 해석하지 않는다.

초기 검증에서 CARLA client 생성 직후 actor cache가 비어 raw acceleration이 누락되는 문제를 발견했다. client를 유지하고 준비 단계에서 cache를 시작하도록 수정했다. 수정 후 straight run_003..007 및 curve run_006은 raw acceleration **전 sample 수집**을 확인했다. 초기 CSV의 누락은 보충하거나 삭제하지 않았고 `raw_acceleration_coverage` 및 warning으로 남겼다. 기본 분석 source는 모든 run에서 일관되게 localization이며 raw source를 요청해도 누락을 다른 source로 대체하지 않는다.

## RViz 및 실패 처리

`tests/runtime_rviz.py`가 실제 `/planning/mission_planning/goal`에 PoseStamped를 발행해 검증했다. GUI에서 마우스를 직접 조작하는 테스트는 하지 않았다.

- RViz mode 시작 후 5초 동안 자동 route/run/engage 없음.
- `odom` frame goal 거부.
- 도로 밖 `(10000, 10000)` goal은 AD API 오류를 출력하고 실패 run으로 저장. manager는 계속 실행.
- 유효한 curve goal로 자동 engage.
- 속도 >0.5 m/s에서 새 straight goal을 발행: 기존 run을 `superseded_by_rviz_goal`로 기록, 정지/clear 후 새 route를 설정하고 도착 성공.
- 결과: `results/runtime_checks/stock/rviz/`의 failed 2개 + success 1개. summary에도 세 run 모두 포함.

다음 실패 주입 실험도 수행했다:

```bash
python3 scripts/run_experiment.py --controller stock --scenario straight_30m \
  --runs 2 --reuse-session --timeout 1 --results-dir results/runtime_checks
```

두 run 모두 `driving_timeout`으로 기록하고 `cleanup_success=true`를 확인했다. 첫 실패 뒤 동일 차량을 reset해 두 번째 run을 수행했으며 CLI exit code는 1이다. 실패 분석은 `results/runtime_checks/stock/straight_30m/analysis/`에 남겼다. 이 별도 디렉터리는 의도적인 오류 주입 dataset이며 nominal 결과에서 실패 run을 자동 제외한 것이 아니다.

## 수정한 문제와 남은 환경 문제

1. raw CARLA 가속도 초기 cache 문제를 수정하고 전 sample 수집을 확인했다.
2. 전체 launch 종료 시 manager/logger 두 종료 handler가 Shutdown 이벤트를 중복 발행해 `Cannot shutdown a ROS adapter that is not running`이 발생했다. `context.is_shutdown` guard를 추가했고 마지막 전체 launch에서 이 오류 없이 runner exit 0을 확인했다.
3. **전체 Autoware stack 종료 단계에는 외부 stock C++ 패키지의 문제가 남아 있다.** 마지막 검증에서도 `motion_planning_container`가 SIGINT 종료 후 exit -11을, `adapi/container`가 종료 제한 시간을 초과해 exit -9를 기록했다. CARLA interface의 spin thread 종료 timeout 경고도 있다. 주행 완료, CSV flush, 차량 정지 및 route clear 이후 발생했다. runner는 이런 child process 종료를 log에 보존하고 stderr로 알린다. 성공 CSV와 별개인 stack teardown 문제다.
4. 기존 stock control/vehicle_cmd_gate/accel map을 보호하기 위해 해당 Autoware C++ 패키지나 설치 설정은 수정하지 않았다. 반복 중 stack을 종료하지 않는 `start_experiment:=false` + `--reuse-session` 경로는 실제 5회 반복에서 정상 동작했다. stack teardown 자체를 완전히 정리하려면 별도의 Autoware container 수명/종료 순서 조사가 필요하다.
5. 기존 underlay sourcing 시 일부 TensorRT 관련 setup 파일 누락 경고가 있다. 이번 build 및 주행은 성공했다.

관련 전체 launch 로그:

- `results/stock/curve_01/session_20260920_012642_164242.log`: 종료 이벤트 중복 발견 및 C++ 종료 오류.
- `results/stock/straight_30m/session_20260920_012930_614562.log`: 중복 이벤트 수정 후 runner exit 0, 남은 C++ 종료 오류.

## 변경 범위

- `configs/scenarios.yaml`: 원래 straight와 실제 Town05 topology 기반 curve 고정 좌표.
- `project_support/launch/baseline.launch.py`, `experiment.launch.py`: scenario/RViz 인자, manager/logger 실행, 세션 연결과 종료.
- `project_support/baseline_manager.py`: route lifecycle, reset, 새 trajectory 확인, engage, 완료/실패/cleanup.
- `project_support/baseline_logger.py`: 기존 필드 보존, run별 CSV/JSON, raw acceleration, ACK 기반 구간 분리.
- `project_support/scenarios.py`, `setup.py`, `package.xml`: 공통 설정/파일 유틸리티와 설치 의존성.
- `scripts/generate_scenarios.py`, `run_experiment.py`, `analyze_experiment.py`: 재현 가능한 생성/실행/평가.
- `tests/`, `README.md`, `docs/experiment_workflow.md`, `requirements.txt`, `.gitignore`.

Lincoln accel map, Autoware/CARLA control source, 기존 vehicle_cmd_gate 변경 사항은 건드리지 않았다.
