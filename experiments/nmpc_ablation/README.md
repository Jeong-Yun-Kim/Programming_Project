# Town05 α/β 요인 실험

모든 명령은 프로젝트 루트에서 `source scripts/midterm_demo_env.sh` 후 실행한다. 실험 중에는 같은 호스트의 테스트·빌드와 다른 CARLA 세션을 종료해 둔다. 실행기는 GPU에서 Epic 960×540, HUD OFF의 새 월드를 시작하고 본인이 띄운 프로세스를 정리한다.

## 비교 조건

| 시나리오 | 달라지는 조건 | 실제 비교군 | 완료 기준 |
|---|---|---|---|
| R1 | candidate 0136 출발점부터 최초 20 m 직선 | F, A | 기존 C 단계 경계에서 안전 정지 |
| R2 | 동일 출발점부터 첫 회전을 포함한 85 m | F, A | 기존 D 단계 경계에서 안전 정지 |
| P1 | 측정된 `handoff_actual` 시작점 | F, A, B, AB | 자연 정지 인계, 통제된 시작 자세 설정, 세 번의 변속과 PARKED |
| P2 | P1에서 ROS map x 방향 +0.15 m | F, A, B, AB | P1과 동일 |
| R3 / P3 | 기준 속도 / 시작 yaw | 추가 조건 | 핵심 반복 이후 별도 등록 필요 |

R1과 R2는 Town05의 동일 도로망을 이용하는 중첩 거리 조건이다. 주행 시간·신호 노출·곡률이 함께 달라지므로 시나리오 간 차이만으로 곡률의 인과효과를 추정할 수 없다. A와 F는 같은 시나리오 안에서 비교한다.

실험 파일의 `StudyContext`는 기존 scheduler가 계산한 가중치와 유효한 목표 항을 받아 두 요인만 선택한다. F/B는 기존 Fixed 가중치(w(0.5)), A/AB는 원래의 일곱 가중치 보간이다. F/A에서는 목표항을 솔버에 전달하지 않는다. B/AB는 기존 GoalPrecision의 선택 노드와 β를 그대로 쓴다. 실제 비용은 후륜축 좌표의 해당 예측 상태에서 wrapped yaw, 위치·속도 오차로 계산한다. 후보 계산과 실제 제어의 α, β, 가중치, 비용을 구별해 기록한다.

## 실행과 승인

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
.venv/nmpc/bin/python -m pytest -q tests/test_nmpc_ablation_study.py
.venv/nmpc/bin/python experiments/nmpc_ablation/check_paths.py --out results/nmpc_ablation/NEW-paths
.venv/nmpc/bin/python scripts/run_ablation_road.py --campaign results/nmpc_ablation/NEW-road --blocks 2
.venv/nmpc/bin/python scripts/run_ablation_parking.py --campaign results/nmpc_ablation/NEW-parking --blocks 2
.venv/nmpc/bin/python scripts/analyze_ablation_study.py --road results/nmpc_ablation/NEW-road --parking results/nmpc_ablation/NEW-parking --out results/nmpc_ablation/NEW-analysis
.venv/nmpc/bin/python scripts/plot_ablation_study.py results/nmpc_ablation/NEW-analysis results/nmpc_ablation/NEW-plots
```

도로는 원래 C/D 실행기의 지도·신호·footprint 감독, actuator 변환, 스택 정리를 사용한다. 주행 후 기록된 제어 주기에서 β=0 및 실제 가중치를 대조한다. 시나리오별 출발점은 같고 planner가 차량 상태에 따라 참조를 실시간으로 갱신한다.

주차는 `build_study.py`가 독립 폴더에 native 스크립트와 실험 어댑터를 조립한다. 변경되는 원본 구문이 사라지거나 중복되면 조립이 중단된다. 주차 어댑터 본문을 parking/full 해시에 포함시키고, 시나리오·arm 상수를 full 해시에 포함시킨다. 실험 소스와 모든 결과는 각 캠페인의 `inputs/`와 `attempts/` 아래에 있다.

- 실험 트리에서 기존 단계 승인 함수가 영수증의 실제 범위 해시를 대조한다. Road E는 도로 바이트가 같은 경우에만 재사용한다. 새 parking 해시로 shadow와 네 active 단계를 수행한다. 동일한 parking 바이트의 genuine fixed 승인서는 다른 arm도 대조할 수 있다.
- 각 시나리오·arm의 full 해시로 Fixed actual과 해당 후보 shadow가 전 임무를 완주해야 actual이 허용된다. 실제 네 모드 모두 도로를 동일한 Adaptive 설정으로 수행한다. `study_actual_arm`은 실제 주차 솔버에 전달한 arm이다.
- 단독 주차 단계는 기존 fixed 전용 정책을 유지한다. 실험 arm은 도로의 정지·disengage·정리까지 증명된 진짜 통합 handoff에서만 선택한다. 연구용 위치 재설정은 도로 제어가 해제되고 주차 소유권을 획득하기 전에 수행한다. 통제 초기화 전후의 pose와 frame을 기록한다. 이 구간의 이동은 주차 추종 거리에서 제외한다.
- 경로는 각 실행에서 다시 생성하고 충돌·공간 경계·방향 전환을 검사한다. 주차 효과 계산에서는 서버 기동 옵션(로그 경로 제외), 네 세그먼트, 동일 FinalGoal, 각 세그먼트 길이와 중심선 차이 ≤2 cm, 물리 yaw 차이 ≤1°, 기준 속도 차이 ≤0.05 m/s인 짝만 포함한다. 비교는 각 세그먼트의 정규화된 호 길이 201점에서 수행한다. 성공률에서는 경로 생성과 승인 중단을 별도로 나타낸다.

## 지표

CTE는 actor origin과 그 주기에 제어기가 받은 투영 참조의 위치·물리 yaw에서 계산한다. 오차 제곱을 시뮬레이션 시간으로 사다리꼴 적분한다. 0.2 s 초과 공백, 세그먼트 경계, 감독기 HOLD를 가로질러 적분하지 않는다. 이전 Stock 비교의 전 프레임 독립 관측기와는 샘플링 주기가 다르다. 속도는 차체 방향의 부호 속도다. Jerk와 조향률은 해당 측정 스트림의 유효 인접 표본 차분이다. p95는 표본 분위수다. 최종 접근 오차는 마지막 세그먼트 FOLLOW에서 목표 거리 0.60 m 이내의 표본으로 계산한다.

준비·shadow와 실측 actual을 별도로 기록한다. 실패·중단은 시행 분모에 포함하며 완료 오차 평균과 분리한다. 표준편차는 실행 간 표본 표준편차(ddof=1)다. 짝이 한 개면 표준편차는 비워 둔다. β 양수 노출이 없는 B/AB 실행은 β 효과 계산에서 제외한다. 셀별 평균과 블록 내 대비를 따로 제공한다. 모든 짝이 있는 블록에서만 상호작용 (AB−A)−(B−F)를 계산한다.

첫 P2/AB actual 준비 중 기본 월드의 UE4 Vulkan EvictSurface에서 서버가 SIGSEGV로 끝났다. 이후 주차 실험 실행기는 동일한 Epic·960×540 렌더러를 Town05 맵으로 직접 시작한다. ROS 스택의 지도·차량·tick·준비 승인, fresh 프로세스 정리 및 제어기는 기존 경로를 그대로 거친다. 실제 서버 명령행은 시행별 state.json의 server_argv에 기록한다. 같은 서버 크래시가 재발하면 캠페인을 중단한다.

보완 분석과 발표용 파일은 다음 순서로 생성한다. PATHS는 새 출력 디렉터리를 가리켜야 한다.

```bash
.venv/nmpc/bin/python scripts/replay_ablation_goals.py "$ANALYSIS" "$NEW_REPLAY"
.venv/nmpc/bin/python scripts/export_ablation_tables.py "$ANALYSIS" "$NEW_TABLES" --planned-blocks 2
.venv/nmpc/bin/python scripts/plot_ablation_study.py "$ANALYSIS" "$NEW_FIGURES" --replay "$NEW_REPLAY"
```

재생기는 완료한 주차 actual 및 shadow의 모든 양수 β 게이트 FOLLOW 기록을 입력으로 쓴다. 매 기록에서 동일한 실측 상태를 네 번 cold start하며 차량 명령은 발행하지 않는다. 목표 노드까지의 예측 오차를 비교하고 PARKED 오차는 해당 CARLA 실행에서만 집계한다.
