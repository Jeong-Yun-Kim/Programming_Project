# CARLA + Autoware 통합 주행과 정밀주차

Town05에서 Lincoln MKZ 2020으로 신호 대응, 정지 인계, F/R/F/R 주차를 실시간 수행한다. Autoware Stock, Fixed NMPC, Context-Adaptive NMPC를 지원한다. 12월 15일 동일 조건 한 블록에서 세 모드 모두 PARKED에 도달했다.

[발표 당일 실행 명령](docs/final_live_demo.md) · [최종 호스트 점검·리허설](docs/final_host_rehearsal.md) · [동일 조건 성능과 안전 복구](docs/adaptive_safety_recovery.md) · [의존성·지도·GitHub 제출 범위](docs/final_submission.md) · [알고리즘 발표자료](docs/presentation_nmpc.md)

## 최종발표와 제출 자료

[코드 기반 NMPC 기술 명세](docs/final_nmpc_technical_reference.md) · [발표 예상 질문](docs/final_nmpc_qa.md) · [편집 가능한 SVG·고해상도 PNG 6종](docs/studies/final_nmpc/README.md) · [Ablation PPT와 개별 시행](docs/studies/nmpc_ablation/README.md) · [제출 범위·검증](docs/final_freeze_submission.md)

|근거 수준|이번 제출에서 확인할 내용|
|---|---|
|구현 완료|공통 Euler 자전거 NMPC, 일곱 가중치의 α 보간, 실제 주차 목표의 β 비용, 신호·정지·기어·소유권 감독, 네 실험 모드|
|CARLA 실측|공식 한 블록 Stock/Fixed/Adaptive 각 1회 PARKED. R2는 F/A 각 2회, A에서 횡오차 평균 6.1 mm 감소와 명령 jerk 약 28% 증가. 주차 ablation actual은 계획 16건 중 3건 시도, P1/A 1건 주차 완료|
|오프라인 검증|양수 목표 게이트 42개 상태 × 4모드 재생. β ON에서 예측 위치 오차 3.0–4.4 cm 감소. P3 시작 yaw 변화는 F/R/F/R 경로 계획으로 확인|
|미검증·미달성|실제 주차 10 cm·반복 성공률 90%, 폐루프 β 효과와 상호작용, R3 속도 조건, 타 PC Docker 완주, 실제 차량 검증|

대표 표와 그림은 메인 저장소에 있다. 별도 결과 저장소의 제출 버전은 main의 `02780b0`, 대표 경로는 `final_nmpc_submission_20261216/`다. 두 저장소는 비공개다. 원격 반영 후 읽기 권한이 있는 계정으로 해당 버전을 열람할 수 있다. [결과 저장소](https://github.com/Jeong-Yun-Kim/Programming_Project_Results) · [고정 버전의 재분석 입력](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/02780b0be41c76a66ccce79612996b9118a84b9a/final_nmpc_submission_20261216)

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
