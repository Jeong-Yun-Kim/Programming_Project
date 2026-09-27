# CARLA 화면 끊김 점검 — 2026-09-24

## 확인한 원인과 적용한 수정

추적 카메라의 독립적인 0.05초 ROS wall timer와 CARLA의 0.05초 simulation tick이 서로 다른 시점에 실행됐다. 차량은 일정하게 이동하는데 카메라는 같은 위치를 반복한 뒤 두 프레임 분량을 한 번에 따라갔다.

카메라를 `world.on_tick()`의 해당 프레임 actor snapshot으로 갱신하고 spectator를 캐시하도록 수정했다. 연결 확인용 타이머는 0.5초마다 실행하며 화면 위치 갱신에는 관여하지 않는다. 종료 시 tick callback을 해제한다. 차량 제어와 simulation timestep은 그대로다.

## 전후 측정

카메라 비교에는 속도 >2 m/s, 연속 CARLA frame, 차량 XY 이동량 0.05~1 m인 sample만 사용했다. 이 조건으로 spawn 낙하와 reset teleport를 제외했다. 카메라 XY 이동량 <0.001 m를 반복, 카메라 이동량/차량 이동량 >1.5를 점프로 집계했다.

| 측정 | 수정 전 | 카메라 수정 후 |
|---|---:|---:|
| 비교 가능한 주행 frame | 566 | 565 |
| 카메라 위치 반복 | 22 | 0 |
| 카메라 두 프레임 점프 | 22 | 0 |
| curve 완료 시간 (simulation s) | 33.90 | 33.85 |
| 최고속도 (m/s) | 4.311 | 4.307 |

수정 전 결과는 `results/stutter_before/stock/curve_01/run_001.csv`, `results/stutter_before/frames.csv`에 있다. 카메라 수정만 적용한 결과는 `results/stutter_after/stock/curve_01/run_001.csv`, `results/stutter_after/frames.csv`에 있다. 두 주행 모두 목표 도착과 route cleanup에 성공했다.

runner 도입 전 정상 baseline `logs/baseline/autoware_stock_20260920_003544.csv`의 최고속도는 4.327 m/s였다. 이번 재현에서는 실제 최고속도 저하가 확인되지 않았다. legacy/수정 전 주행 모두 simulation/wall 진행률은 약 1.0이었다. 이 측정으로 모든 환경의 프레임 저하가 없다고 보장할 수는 없다.

계측 도구 `tests/runtime_spectator.py`는 actor를 생성하거나 제어하지 않고 snapshot과 spectator 상태를 읽는다. 테스트는 프레임별 카메라 이동, 중복 frame 무시, callback 해제와 재연결을 검증한다.

최종 코드에서 `python3 -m pytest -q tests ros2_ws/src/project_support/test/test_run_conditions.py`는 **46 passed**, `git diff --check`도 통과했다. 전후 비교 수치는 `results/stutter_after/camera_comparison.json`에 저장했다.

## 추가 검증에서 확인한 기존 문제

같은 세션의 두 번째 곡선 주행은 준비 단계에서 `steering_reset_timeout`으로 실패했다(`results/stutter_after/stock/curve_01/run_002.json`). manager의 직접 `apply_control()`과 interface의 주기적 제어가 경쟁한다. 설치된 Autoware gate는 pause + disengage 상태에서 측정된 조향을 유지하며, AD API motion 노드가 정지 시 pause를 설정한다. 따라서 새 route 전달이나 EXTERNAL 중립 명령만으로는 초기화가 해결되지 않았다.

준비 순서, operation-mode 피드백, gate를 통한 중립화 실험 결과는 `run_003..008`과 해당 session 로그에 보존했다. 모두 두 번째 준비 검증에 실패했으므로 이 시험용 제어 변경은 되돌렸다. 이번 변경은 추적 카메라에 한정되며 **연속 주행의 조향 초기화 실패는 남아 있다.**

기존 Autoware `motion_planning_container`의 SIGINT 종료 후 exit -11 및 interface spin-thread 종료 경고도 관찰됐다. 주행과 route cleanup 후 stack을 종료하는 단계의 문제이며 로그에 보존했다.
