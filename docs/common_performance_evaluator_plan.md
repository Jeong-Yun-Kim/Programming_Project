# Stock · Fixed · Adaptive 공통 성능 평가기 개발 계획

> 공통 평가기를 설계할 때 검토한 기록이다. 최종 평가 구간·단위와 비교 실행 방법은 [제어기 비교 기준](controller_comparison.md)을 따른다.

## 보존된 Stock 주차 자료

Town05 Main 성공 기록 `results/main_full_mission/mission_20261025T073850_765021Z/parking/20261025T073859_851818Z/`를 확인했다. `path.yaml`에는 ROS map 기준 CARLA actor origin의 물리 헤딩, 635개 경로점, F/R/F/R 세그먼트와 전환점이 있다. `telemetry.csv`의 3,408행에는 CARLA frame·경과 시각·x/y/yaw·실제 기어·부호 속도·목표 부호 속도·segment·phase와 출력 명령이 있다. 첫 프레임 70216부터 마지막 73650까지 역전은 없고 가장 긴 간격은 0.75 s다.

**첫 성능 대조에는 11월 2일 Stock을 사용한다.** Gemini가 찾은 Main 성공 실행 `mission_20261102T083932_783807Z`의 주차 기록을 Codex가 대조했다. 11월 Stock과 12월 Adaptive의 `parking_speed_profile`은 전진 1.5 m/s, 후진 크기 1.0 m/s, 가감속 0.6 m/s² 등 8개 항목이 일치한다. 11월 Stock에는 `reference.json`과 635점 경로, 연속된 2,380개 프레임(24462–26841, 간격 0.05 s)이 있다. 10월 Stock은 목표 속도 범위가 −0.55~+0.85 m/s라서 구형 입력·결측 처리 검증에 사용한다. [11월 Stock 주차 기록](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/main_full_mission/mission_20261102T083932_783807Z/parking/20261102T083941_953830Z/result.yaml) · [활성 참조](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/main_full_mission/mission_20261102T083932_783807Z/parking/20261102T083941_953830Z/reference.json)

한 주차 실행에서는 생성한 경로가 고정된다. 따라서 같은 디렉터리의 경로와 행의 segment를 결합하면 FOLLOW 구간의 당시 참조를 복원할 수 있다. `scripts/run_parking.py`는 supervisor 호출 후의 segment/phase를 행에 쓴다. 변속 경계에서는 전후 상태를 나누고 새 방향 FOLLOW 시작을 실측 gear와 대조한다. 향후 기록기는 snapshot의 actor 상태, 사용한 segment, 참조 ID와 명령 시각을 한 행으로 묶는다. 지금 자료의 pose는 같은 루프에서 개별 actor RPC로 읽었으므로 프레임 단위 원자성은 확인할 수 없다.

11월 Stock의 프레임 25106은 새 segment 1과 BRAKE를 기록했지만 실측 기어는 아직 전진이다. 25119는 이미 후진 FOLLOW를 기록했지만 브레이크는 1.0이다. 이 경계행은 정지·변속 지표에 남기고, 새 방향 추종 지표는 확인 이후 실제 FOLLOW 명령과 움직임이 대응하는 구간에서 계산한다. 정확한 참조에 매칭된 큰 횡오차는 평가에 포함하고, 운전 중 경로 이탈 한계를 넘은 횟수·시간도 따로 센다. [11월 Stock 프레임과 명령](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/main_full_mission/mission_20261102T083932_783807Z/parking/20261102T083941_953830Z/telemetry.csv)

같은 Stock 도로 기록에는 자세 330개와 참조 110개가 있다. `road_telemetry.csv`와 `road_reference.jsonl`의 최소 기록 간격은 각각 0.19 s와 0.5 s다. 참조를 기록할 때도 당시 최근접 점부터 잘라 저장한다. 모든 자세에 당시의 전체 참조를 배정할 수 없어 과거 도로 기록의 근사값에는 그 한계와 매칭률을 표시한다. 새 비교에서는 각 계획 수신·교체 시각과 전체 참조, 각 평가 프레임에서 사용한 참조 ID를 기록한다. 공통 시나리오·지도·기하 경로를 고정하고 closed-loop planner가 생성한 속도·궤적의 실행 간 차이도 기록한다. 고정 참조 기준 성능과 각 제어기의 실제 입력 기준 성능을 별도 열로 낸다.

기존 Fixed Actual + Adaptive Shadow의 주차 `comfort.acceleration.max_abs` 20.33 m/s²와 `comfort.jerk.max_abs` 271.47 m/s³는 CARLA 가속도를 차체 종축으로 투영한 값과 그 시각 차분에서 나왔다. 같은 보고서의 `command_comfort.acceleration_rms_mps2` 0.757 m/s²는 도로·주차 NMPC 명령의 RMS다. 측정 대상, 평가 구간 및 통계량이 모두 다르므로 새 평가표에는 각각을 명시한다. Fixed 통합 원본 통계[^local-1]

## 구현 단위와 평가 계약

1. **입력 및 좌표.** 읽기 전용 어댑터가 run ID, scenario/지도/경로 SHA, phase, world/frame, CARLA elapsed, ROS stamp, monotonic 수신 시각, 기준점, 실제 자세·속도·기어, active trajectory ID를 공통 형식으로 변환한다. 주 지표는 기존 Stock 데이터가 직접 제공하는 actor origin, ROS map, m·s·rad, 물리 body yaw로 고정한다. rear axle 데이터는 검증된 모델 오프셋으로 자세와 참조를 같은 기준점으로 변환한다. 후진 차량의 물리 yaw를 유지한다.
2. **투영.** 현재 유효한 polyline의 인접 두 점 사이에 직교 투영하고 위치·목표 속도·unwrap한 헤딩을 보간한다. 주차는 segment ID와 방향을 강제한다. 평행선·교차선·중복 cusp점에서 이전 진행거리와 연속되는 후보를 고른다. 동률·단일점 정지·길이 0의 선분은 명시적으로 처리한다. signed CTE의 양수 방향은 참조의 물리 헤딩 기준 왼쪽으로 고정한다.
3. **시각·구간.** 움직임 비교는 동일한 시나리오 사건(도로 engage→release, 주차 첫 FOLLOW→종단 HOLD)에 맞추고, RED 정지·GREEN 출발·handoff·cusp 제동/변속·최종 정렬과 HOLD는 별도로 집계한다. 한 실행의 world/frame에 대해 양쪽 시계를 짝지으며 /clock reset에서 구간을 분할한다. ROS stamp와 CARLA elapsed를 직접 빼지 않는다. 안전·완주 판정은 전체 미션을 대상으로 한다.
4. **추종·종단.** 유효한 이웃 표본의 `Δt`로 `RMSE = sqrt(Σ[Δt·(eᵢ²+eᵢ₊₁²)/2] / ΣΔt)`를 계산한다. CTE(m) 및 signed 목표 속도 오차(m/s)에 같은 마스크를 쓴다. 최종 정지 유지 구간에서 goal과의 평면 거리, wrap한 yaw 차이, 최종 속도, 유지 시간을 기록한다. 최초 HOLD 진입 오차도 별도로 기록해 0.20 m 문턱 영향을 확인한다.
5. **승차감·연산.** 같은 프레임의 실측 종가속도·jerk와 실제 전륜 조향률을 산출한다. 명령 미분과 실측 미분, 타이어 각도(rad)와 CARLA 정규화 steer를 구분한다. 새 기록에서 세 모드에 같은 측정·단위·필터를 적용하고 공통 주기와 필터를 메타데이터로 남긴다. 기존 Stock 주차 CSV만으로 실제 타이어 조향률을 확정할 수 없다. Solver wall-time·상태·반복수와 상태 수신→명령 발행→인터페이스 적용 지연을 각각 monotonic clock으로 기록한다. 서로 다른 프로세스의 명령은 같은 호스트의 monotonic 시각 및 명령/프레임 ID로 연결한다. solver가 없는 Stock 주차 follower는 해당 없음으로 표시한다.
6. **결측·실패.** 도로·주차별 유효 시간 비율, 제외 사유, 누락 프레임 수·지속시간을 보고한다. reset, segment 전환, 참조 불명, 허용 간격 초과를 건너 대입하거나 미분하지 않는다. 허용 간격·집계 조건은 세 모드의 정상 기록 주기를 측정해 반복 시험 전에 고정한다. 실패/중단도 시작한 전체 횟수의 분모에 포함하고, 완주 지표와 실패 전 구간 지표의 분모를 따로 표기한다. 동시성이나 단위가 입증되지 않은 값은 null과 사유를 남긴다.
7. **검증·출력.** 직선·역주행·교차/cusp·yaw ±π·불규칙 Δt·시간 리셋의 해석해와 대조한다. 같은 기록을 세 모드 어댑터에 넣은 결과가 같고, 표본을 균등 복제해도 시간 가중치가 변하지 않아야 한다. 이후 동일 월드/차량/날씨/seed/속도 프로파일/실행 환경으로 모드 순서를 번갈아 반복한다. 새 출력 경로에 run별 지표, 유효 구간, 참조 매칭률, 실패 이유, 전체 분모 및 설정을 쓴다. 각 목표는 오프라인 평가기와 수동 관측기에서 검증한다.

먼저 오프라인에서 이미 저장한 Stock 주차 한 회와 같은 장면의 NMPC 주차 한 회를 같은 투영기로 재계산한다. 구간별 매칭 시간과 버린 경계 프레임을 사람이 원본으로 대조할 수 있어야 한다. 이후 읽기 전용 관측기에서 world/frame과 활성 참조의 버전, 적용 명령을 같은 시계에 연결한 새 Stock 한 회로 도로 및 조향률·지연 계측을 점검한다. 목표 속도가 supervisor 지령인지 경로에 붙은 프로파일인지 필드별로 남긴다. 세 모드의 적용 시각이 확보되지 않으면 수신→발행까지만 비교한다. 반복 실험에서는 주행 한 회를 독립 표본으로 삼아 같은 seed의 모드별 차이를 짝지으며, 프레임 수를 독립 반복 횟수로 쓰지 않는다.

## 로컬 원본 경로

아래 경로는 개발 환경에서 보관한 기록으로, 별도 Results 저장소를 Main 아래에 둔 경우를 기준으로 한다.

[^local-1]: `results/context_adaptive_nmpc/shadow/20261212T074453_366016Z/summary.yaml`
