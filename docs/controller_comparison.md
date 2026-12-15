# Town05 제어기 비교 재현 방법

Main은 같은 신호 두 개, 같은 진입 경로와 주차 목표를 사용한다. Stock은 도로에서 Autoware 횡방향 MPC와 종방향 PID, 주차에서 ParkingFollower를 쓴다. Fixed와 Adaptive는 도로와 주차에 같은 기구학 NMPC를 적용한다. 비교에서 Fixed는 실제 고정 가중치만 사용한다. 12월 12일의 Fixed Actual + Adaptive Shadow는 당시 안전 승인 및 과거 로그 회귀 확인에 사용한다.

## 네이티브 실행

저장소 루트, 설치된 CARLA 0.9.16·Humble·Autoware underlay, Epic 그래픽 세션과 현행 소스의 Road E, Parking Active Full, Adaptive Shadow 승인이 필요하다. 첫 명령은 서버 및 스택이 종료된 상태에서 실행한다. 각 실험은 새 서버와 새 스택을 기동하고 종료한다. 기존 인계·안전 판정은 각 모드의 원래 실행기가 수행한다.

```bash
source scripts/midterm_demo_env.sh
campaign="results/final_comparison/$(date -u +%Y%m%dT%H%M%SZ)"
python3 scripts/run_controller_comparison.py "$campaign" stock --block 0
pilot=$(find "$campaign" -maxdepth 1 -name '00-stock-*' -type d)
python3 scripts/controller_comparison_series.py "$pilot" --blocks 5
python3 scripts/summarize_controller_comparison.py "$campaign" --output "$campaign/report-$(date -u +%Y%m%dT%H%M%SZ)"
```

각 호출이 출력한 고유 trial ID로 서버·스택·Main·NMPC FULL·context와 해당 계측을 연결한다. 여러 파일럿이 있으면 `pilot`에 성공한 하나의 절대 경로를 지정한다. 본실험의 첫 블록은 Stock → Fixed → Adaptive 순이며 다음 블록마다 한 칸씩 순환한다. 같은 블록의 승인된 실행 하나가 이미 있으면 재시작 시 그 위치를 건너뛴다. 실패와 준비 중단은 각자 시도 기록에 남는다. 요약 파일은 실행 전체, 준비만 시도한 경우, 파일럿, 세 모드가 모두 확인된 블록의 수를 구분한다.

## 평가 표본과 단위

도로 참조를 결합할 때는 ROS 시각과 헤더 시각을 정수 나노초로 비교한다. 같은 틱의 부동소수점 반올림 차이는 0 ns다. 비교 시각보다 1 ns라도 앞선 참조는 `future_reference`로 분류한다. 헤더 나이가 2초를 넘거나 벽시계 수신 나이가 0~2초 밖이면 `stale_reference`다. 헤더가 일치해도 아래의 메시지 내용 및 CARLA 프레임 대조를 모두 거친다.

| 대상 | 결합 근거 | 보고하는 값 |
|---|---|---|
| 도로 engage 구간 | Main의 ROS 시각에서 계획 헤더 age를 빼서 같은 헤더의 단일 메시지 내용을 찾는다. 당시 Main이 관측한 최근접점 속도, CTE, yaw 오차와 궤적 최대 속도를 대조하고 CARLA world·ego·frame·elapsed를 확인한다. | actor origin의 선분 투영 CTE, 부호 속도 오차, 실측 가속도와 jerk. RED 대기 포함 |
| 도로 제어기 내부 horizon | NMPC의 solve 시각과 trajectory ID, Stock의 MPC resampled trajectory 및 OSQP 진단을 정확히 같은 ROS 시각으로 연결한다. 동일 시각이 여러 horizon을 가리키는 경우를 센다. | 별도 `road_controller_horizon` 및 프레임별 내부 참조 ID. 서로 다른 solve 주기와 미래 시작점에 유의 |
| 주차 FOLLOW | 해당 실행의 `reference.json`을 run ID, `path.yaml`, 속도 설정과 목표에서 생성한 전체 참조점과 대조한다. 고정 경로의 활성 segment와 실측 gear가 일치해야 한다. | 전진·후진 모두 물리 차체 헤딩의 왼쪽이 양수. BRAKE·SHIFT·HOLD와 각 세그먼트의 첫 FOLLOW 프레임 제외 |
| 종단 | 최종 PARKED_HOLD 행, 같은 프레임의 actor origin, 목표 자세 | 평면거리 m, 래핑된 절대 yaw 오차 °, 원래 승인서의 충돌·주차 swept clearance 및 신호 통과 |
| Solver | OSQP 진단 인덱스 18(반복), 19(OSQP 내부 초), NMPC 실제 solve CSV의 wall time·상태·반복수 | ms, 성공/실패 수, p50/p95/p99/최대. Stock 주차에는 최적화 solve가 없다. 주차 IPOPT 반복수는 현행 로그에서 미기록 |
| 제어 지연 | Stock 횡·종 모듈 처리 시간과 NMPC 도로 콜백 시간 | 계산 단계의 지연. 상태 수신부터 액추에이터 적용까지 동일 명령을 식별할 수 없는 구간은 null |

세 모드에 ROS map의 동일 actor origin, CARLA 평면 속도·가속도의 차체 종축 성분을 사용한다. `body_lateral_accel_rms_mps2`는 횡축 성분이다. 전륜 각도는 동일 프레임으로 확인한 좌우 실측각에서 환산한다. jerk·조향률은 유효한 이웃 시각 사이의 1차 차분이며 별도 저역통과 필터를 쓰지 않는다. 도로 관측 간격은 통상 0.2초, 주차는 0.05초다. 주행 모드끼리는 같은 구간·주기를 사용하며 도로와 주차의 jerk를 직접 합산하지 않는다.

전륜각은 스냅샷 직후 CARLA 액터에서 따로 조회하고 조회 직후의 프레임을 대조한다. 프레임이 바뀌거나 좌우 각도로 하나의 유효한 자전거 조향각을 구할 수 없으면 각도 칸을 비운다. 새 관측기는 `frames.csv`의 `wheel_angle_exclusion`에 원인을 남긴다. `wheel_rate_valid_time_s`는 양 끝 각도가 모두 있는 구간의 시간이다. 차체 자세·가속도 및 CTE는 같은 프레임에서 계속 사용할 수 있다.

### 보조 지표

- `road_motion_groups`는 도로 주 지표에 들어간 표본을 실측 차체 종속도의 절댓값으로 구분한다. 0.15 m/s 이상은 이동, 그 미만이고 2413번 신호가 적색이며 앞범퍼가 선 전방 0~15 m에 있으면 적색 대기다. 다른 저속 표본과 신호·거리 미확인 표본도 각각 센다. 같은 그룹의 인접한 두 표본 사이만 적분하므로 그룹 전환 시간은 그룹별 RMSE에서 빠진다. 이는 정차 검증기의 연속 2초 판정과 별도로 계산한 기술통계다.
- `filtered_body_jerk_20hz`는 유효 도로·주차 구간 안에서 0.05초 간격의 실제 CARLA 프레임에 프로젝트의 중앙값 5점, 이동평균 11점 필터와 중앙차분을 차례로 적용한다. 결측 프레임, 시계 불연속, 세그먼트 전환에서 구간을 나누고, 각 끝의 8프레임을 버려 패딩의 영향을 없앤다. 두 점 이상 남은 구간에서 jerk 제곱을 사다리꼴 적분한다. 결과에는 표본 수와 유효시간이 들어간다. 원시 jerk와 이 값은 각자의 대역폭과 함께 보고한다.

RMSE는 이웃한 유효 오차 제곱의 사다리꼴 시간적분을 유효 시간으로 나눈 뒤 제곱근을 취한다. 허용 최대 간격은 도로 0.31초, 주차 0.076초다. CTE p95는 유효 표본의 절대오차 백분위수다. 큰 오차 자체를 제외하는 거리 상한은 없다. `eligible`, `matched`, `excluded`, `eligible_time_s`, `valid_time_s`를 함께 본다. 최종 정지 위치에는 기존 supervisor의 0.20 m HOLD 진입 조건이 영향을 준다.

계획기 출력은 폐루프 상태에 따라 매번 갱신되며, 주차 경로도 실제 인계 자세에서 다시 생성된다. 같은 장면에서 각 시스템이 실제 받은 참조에 대한 추종 성능으로 해석한다. 각 세그먼트의 반복을 독립 미션 수로 세지 않는다. 블록별 Adaptive−Fixed 및 Adaptive−Stock 차이, 산술평균, 표본 표준편차와 범위를 제공한다. 유효 블록이 한 개면 표준편차는 null이다.

## 기존 로그와 결측

원본과 별도의 새 출력 경로에 분석한다. 기존 11월 Stock·12월 Fixed Shadow·Adaptive는 원자적 관측기가 없어 도로 공통 CTE가 결측이다. 주차의 아카이브 결과는 루프에서 읽은 actor 자세라는 계측 방식을 기록한다. 신규 계측 결과와 합쳐 반복 횟수를 늘리지 않는다.

```bash
python3 scripts/evaluate_controller_comparison.py results/main_full_mission/mission_20261212T075010_148220Z \
  --road-run results/nmpc_active/FULL/20261212T075001_332053Z \
  --output "results/final_comparison/archive-adaptive-$(date -u +%Y%m%dT%H%M%SZ)"
.venv/nmpc/bin/python -m pytest -q tests/test_controller_comparison.py
```

슬롯 통과·신호·변속의 안전 판정과 계측 유효성은 각각 원래 실행 결과 및 `evaluation/<trial>/admission.json`에서 확인한다. `paired.json`은 블록을 단위로 계산하고 `individual.csv`에는 준비 실패·중단도 남긴다. 보호된 제어 코드는 기존 v2 identity에 포함되며 수동 계측 파일의 SHA-256은 별도로 trial에 기록한다.

번호 0의 Stock은 파일럿, 번호 0의 NMPC는 중단 뒤 복구 확인 용도다. 실제로 시작한 본실험 위치에서 실패하면 새 실행으로 그 위치를 채우지 않는다. 원인을 기록하고 새 월드에서 복구를 확인한 후 `--first-block`으로 다음 블록을 시작한다.

재분석 결과와 새 CSV를 원본과 별도 디렉터리에 둘 때 `summarize_controller_comparison.py --evaluation <재분석 폴더> --output <새 폴더>`를 사용한다. 각 trial 이름 아래에 같은 평가기의 metrics와 해당 자료의 admission을 둔다. 적색 신호는 정지 판정 때의 여유 거리와 적색 구간 전체의 최소 부호 거리를 모두 기록한다. 최소 거리의 음수는 앞범퍼 침범을 뜻한다. [12월 15일 전체 시도와 중단 원인](final_comparison_20261215.md)
