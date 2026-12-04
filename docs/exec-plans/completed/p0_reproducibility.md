# 실행·검증 재현성 1차 안정화

2026-12-05 기준 P0 실행·승인·재분석 검증을 마쳤다. 최종 코드 커밋은 `75dfed6`이다. 전체 회귀 `python -m pytest -q -rfs tests ros2_ws/src/project_support/test`는 827 passed, 2 failed, 1 skipped였다. 두 실패는 기준 HEAD에서도 실패한 저장소 전체 flake8과 pep257이고, 한 건은 기존 copyright 검사 생략이다. 새 클론 집중 검증은 238 passed였다. 현행 소스로 구동하려면 아래의 live 승인 단계를 다시 실행해야 한다.

기준은 `main@dab5245`다. 시작 시 추적 파일의 변경은 없었고, 미추적 초안 세 개는 아래에 기록했다. 기존 미션의 모델·가중치·구동 보정·정지·변속·충돌·소유권 기준과 과거 결과는 보존한다.

## 이전 계획 초안

| 단계 | 인수 기준 |
|---|---|
| 실행·재분석 | 도로/주차 관측·판정 코드를 소스에서 불러오고, 원본 읽기와 새 결과 쓰기 경로를 분리한다. 재배치한 기존 승인 로그를 재분석해 판정·숫자를 비교한다. 재분석 결과는 새로운 구동 승인으로 사용할 수 없다. |
| 선행 단계 승인 | 도로·주차·안전·보정·검증 소스와 설정이 바뀌면 과거 PASS를 거부한다. 도로 노드 변경 회귀를 추가한다. |
| 전환 판정 | 단계별 기대 cusp 전부에 근거가 있어야 하며 일부·전체 누락, 프레임 이상을 테스트한다. |
| 비교 평가 | 같은 경로·좌표·구간·시간 정의에서 세 모드의 도로/주차 CTE를 별도로 재계산하고 기존 로그와의 차이와 실패 집계 기준을 기록한다. |
| 통합 | 변경 전후 회귀, 빌드 필요 여부, 원본 보존, Docker 이식 장애, CARLA 검증 가능 여부와 결과를 구분해 기록한다. |

Codex는 관측·분석기와 공통 평가, 통합 검증을 맡는다. Claude는 source identity 및 cusp 판정과 회귀 검사를 맡는다. Gemini에는 읽기 전용 독립 검토를 요청한다.

## 2026-12-05 승인 범위와 인수 기준

위 표는 이전 초안이다. 이번 승인 범위는 실행·재분석, 선행 단계 승인, cusp 증거까지다. 공통 CTE 평가와 제어 성능 변경은 후속 작업이다. 시작 시 HEAD는 `dab5245`이고 이 계획 및 `scripts/observe_nmpc_handoff.py`, `scripts/nmpc_mission_audit.py`가 미추적 상태였다.

- 빈 checkout에서 날짜 고정 audit import의 실패를 먼저 재현하고, 같은 checkout 구조와 재배치한 원시 로그로 실제 승인 지표를 재계산한다. 재분석은 전용 새 출력만 쓰고, 과거 실패와 미완료를 별도 표시한다.
- 도로·주차·통합 단계가 실제 사용한 소스 및 보정의 식별자가 달라지거나 구형 승인서인 경우 live 후속 단계에 진입할 수 없어야 한다. 무관한 문서 변경은 승인을 만료시키지 않는다.
- F/R/F/R 및 부분 단계의 실제 도달 cusp를 대조한다. 누락·비유한 값·잘못된 기어/구간/순서/종단 속도를 거부한다. 관측 부재와 관측된 β=0을 분리한다.
- 기존 성공·실패 원본의 SHA-256을 대조하고, 집중/전체 회귀와 ROS 패키지 빌드를 기록한다. 새 주행 승인은 별도 live 단계를 거쳐야 한다.

## 변경 근거

| 경로 및 함수 | 재현한 문제 | 변경 후 확인할 조건 |
|---|---|---|
| `scripts/run_context_adaptive_nmpc.py`의 `full_mission`, `require_shadow_proof` 및 `scripts/observe_nmpc_handoff.py`의 `Observer` | 관측 프로그램이 날짜가 고정된 결과 디렉터리에만 있었다. | 체크아웃의 수동 관측기를 구동하고 첫 그래프 기록을 확인한다. observer 실패 시 Main 시작을 중단한다. |
| `scripts/analyze_context_adaptive_nmpc.py`의 `check_run_links`, `replay_run` 및 `scripts/nmpc_mission_audit.py`의 `audit_mission` | 깨끗한 기준 HEAD에서 과거 결과 아래의 handoff 스크립트를 열다가 FileNotFoundError가 발생했다. 기존 미추적 감사 초안이 주차 분석기에 넘기는 replay 인자도 기존 함수에는 없었다. | context → FULL → Main → parking 식별자를 대조한다. 원시 관측, 제어, 정지·소유권 기록을 한 실행에서 읽고 새 출력에만 판정과 그래프를 쓴다. |
| `scripts/nmpc_source_identity.py`의 `source_identity`, `scripts/run_nmpc_active.py` 및 `scripts/nmpc_parking_validation.py`의 `require_prerequisite` | Road의 선행 PASS는 기존 보정 해시만 같으면 통과했다. | Road·Parking·Full의 버전, 단계, 현장 증거 종류, 현재 파일 해시를 확인한다. 보존한 구형 보고서는 재분석에 사용한다. |
| `scripts/nmpc_parking_validation.py`의 `cusp_evidence` 및 context 분석기의 `cusp_beta_evidence` | cusp에 행이 없어도 빈 집합에서 `all()`이 참이 되고 β의 최댓값은 0으로 표시됐다. | 각 기대 세그먼트의 접근 표본, 종단 속도, 실제 정지와 요청·확인·이동 순서를 대조한다. 관측 부재는 `null`로 기록한다. |
| `scripts/main_full_mission.py`의 `stack_signal_map`, signal launch, bridge/controller와 `traffic_signal_mapping.load_mapping` | 생성된 매핑과 PCD 링크가 특정 사용자의 디렉터리를 가리켰다. | Main 스택은 새 실행 디렉터리에서 현재 체크아웃의 OSM·projector와 외부 PCD를 연결한다. bridge/controller는 매핑 파일 기준으로 OSM을 찾아 기존 해시와 대조한다. |

## 보존 기록과 비교

| 원본 실행 ID | 원래 판정 | 현재 검토에서 대조할 수치 또는 실패 근거 |
|---|---|---|
| Adaptive `20261110T185638_417295Z` | PASS | solve 1,734개, 위치 오차 0.19183356753637998 m, cusp 표본 11/13/11개, 각 β 최대 0 |
| Fixed actual + Adaptive shadow `20261110T185129_942594Z` | PASS | 평가 solve 1,686개, 위치 오차 0.19449602964446958 m, cusp 표본 13/10/17개, 각 β 최대 0 |
| Adaptive `20261111T125505_395977Z` | FAILED | Road 원시 CSV에서 `STALE_STATE` 확인 |
| Parking `20261110T183638_542807Z` | FAILED | `lease_fault_zero`가 거짓 |
| Adaptive `20261111T143235_304498Z` | 최상위 판정 없음 | 재분석 상태 `INCOMPLETE`, 종료 코드 2 |

두 성공의 원본 전체 입력을 재분석해 Road·Parking 추종, solver, 신호, handoff, 주차 종단 및 command comfort의 기존 필드가 일치했다. 최초 shadow 보고서에는 없던 `active_injection_mismatch`도 현재 판정에 함께 기록한다. 이 수치의 측정 시점은 11월 현장 실행이다.

주차 단계 독립 승인서는 `scripts/analyze_nmpc_parking.py`의 `replay_stage`가 원시 판정과 결합한다. 37건 중 승인 26건과 실패 11건의 최종 판정이 보존됐다. Shadow `20261109T131237_616487Z`는 주행 원시 판정이 PASS여도 당시 `current_source` 검사가 실패했으므로 최종 FAILED다. 시뮬레이터 연결 시간 초과로 주차 원시 기록이 없는 `20261109T130723_484036Z`의 재계산 상태는 비어 있으며 원래 실패가 기록된다.

## 검증 환경 및 명령

프로젝트 루트에서 ROS Humble, Autoware, 프로젝트 설치 환경을 차례로 source했다. Python은 기존 `.venv/nmpc/bin/python`을 사용했다. 아래의 `T`는 이번 검증용 새 임시 디렉터리다. ROS 로그와 Matplotlib 캐시는 쓰기 가능한 `$T/ros-logs` 및 `$T/mpl`로 지정했고 `ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1`을 사용했다.

| 실행 | 관측 결과 |
|---|---|
| 기준 HEAD를 `git archive`로 꺼내 기존 Context 분석 시작 | 날짜가 고정된 handoff 분석 파일이 없어 FileNotFoundError |
| 변경 전 `python -m pytest -q tests/test_context_evidence.py tests/test_nmpc_parking.py` | 67 passed |
| 변경 전 `python -m pytest -q tests ros2_ws/src/project_support/test` | 642 passed, 6 failed, 1 skipped. 4건은 기본 ROS 로그 디렉터리 쓰기 오류였고, 쓰기 가능한 경로에서 해당 4건 모두 통과했다. 나머지는 flake8과 pep257이다. |
| `cd ros2_ws && colcon --log-base "$T/colcon-log" build --packages-select project_support --symlink-install --build-base "$T/build" --install-base "$T/install"` | project_support 1개 빌드 성공, 빌드 stderr 비어 있음 |
| 독립 ROS 도메인에서 `python scripts/observe_nmpc_handoff.py "$T/passive-observer"` 후 stop sentinel 발행 | 종료 코드 0, 그래프 2행, Road·Parking 명령 관측 수 각 0 |
| `python -m pytest -q tests/test_nmpc_mission_replay.py tests/test_nmpc_source_identity.py tests/test_nmpc_parking.py tests/test_context_evidence.py` | 중간 통합 119 passed. 두 성공 기록에서 과거 Python을 제거하고 읽기 전용으로 만든 데이터 트리의 SHA-256이 실행 전후 일치했다. |
| `python -m pytest -q tests/test_nmpc_parking_cusp.py` | 중간 통합 56 passed |
| `python -m pytest -q ros2_ws/src/project_support/test` | 중간 통합 30 passed, 2 failed, 1 skipped. 저장소 전체를 대상으로 하는 기존 flake8·pep257 실패 재현 |
| `ament_flake8`로 Context 실행기·분석기, 주차 재분석 CLI, mission audit, observer, replay 회귀 파일을 지정 | 6개 파일 통과 |
| 실제 현재 checkout의 `python scripts/run_nmpc_active.py --stage B`와 `python scripts/run_context_adaptive_nmpc.py mission --context-results "$T/gate-check"` | 보존된 구형 승인만 있는 상태에서 각각 현행 Road A, Parking active_full 부재로 종료 코드 2. 구동 시작 전 차단 |
| 로컬 `7ac81d6`의 새 `git clone --no-local`에서 `NMPC_TEST_RESULTS="$PROJECT/results" "$PROJECT/.venv/nmpc/bin/python" -m pytest -q tests/test_nmpc_mission_replay.py` | 10 passed. 클론에 과거 results 디렉터리가 없다. 같은 사전 빌드 overlay와 설치된 인터페이스를 제공했을 때 세 범위 identity가 원본 checkout과 같았고 Road B가 선행 승인 부재로 종료됐다. |
| `python -m pytest -q -rs tests ros2_ws/src/project_support/test` | 1차 통합에서 755 passed, flake8·pep257 2 failed, 기존 copyright 1 skipped. |
| `python -m pytest -q tests/test_nmpc_mission_replay.py tests/test_context_evidence.py tests/test_traffic_signals.py` | observer·승인·검증·지도 경로 회귀 50 passed |
| `python -m pytest -q tests/test_nmpc_source_identity.py tests/test_nmpc_parking_cusp.py tests/test_nmpc_parking.py tests/test_nmpc_mission_replay.py tests/test_context_adaptive_nmpc.py tests/test_context_evidence.py tests/test_nmpc_handoff.py tests/test_nmpc_active.py tests/test_nmpc.py tests/test_traffic_signals.py` | 2차 시스템 구현의 독립 집중 검증 430 passed |
| `python -m pytest -q -rfs tests ros2_ws/src/project_support/test` | 주차 모드 검증 통합 826 passed, 저장소 기존 lint 2 failed, 기존 copyright 1 skipped. 중간 작업 트리에서 실패했던 모드 fixture 및 import 범위 회귀 3건도 통과했다. |
| Git 변경 목록의 모든 Python 모듈에 `python3 -m py_compile`, 5개 진입 스크립트에 개별 `bash -n`, `git diff --check dab5245` | Python 파일 22개, shell 진입점 5개, Git 공백 검사 통과. Shell 대상은 `run_nmpc_active.sh`, `run_context_adaptive_nmpc.sh`, `run_nmpc_parking.sh`, `run_full_mission_main.sh`, `run_full_mission_parking.sh`이다. |
| `git clone --no-local`로 만든 `9dbd998` 클론에서 `python -m pytest -q tests/test_nmpc_mission_replay.py tests/test_nmpc_parking_cusp.py tests/test_nmpc_source_identity.py tests/test_nmpc_parking.py` | 클론 내 results 없이 237 passed. 현재 실험의 설치 의존성과 planner 산출물을 제공했을 때 parking 59개, road 85개, full 110개 입력의 identity가 원래 checkout과 같았다. Road B와 직접 adaptive FULL 요청 모두 CARLA import 전 종료 코드 2였다. |

원본 보존 검사는 `results/`의 일반 파일을 상대 경로 순으로 정렬해 경로 바이트와 해당 파일의 SHA-256 다이제스트를 다시 SHA-256으로 합산했다. 심볼릭 링크와 내장 `.git`은 제외했다. 전후 모두 7,732개, `a5861bc938e99a246de030883e5ddd487a033383b10c07b897051296b91aaded`였다.

## 승인 만료와 현장 재실행

새로운 주행 비교를 시작하기 전에 Road A–E, Parking shadow부터 active_full까지, fixed actual + adaptive shadow FULL 순으로 현재 소스 승인을 확보한다. 아래 범위의 해시가 달라진 단계는 다시 승인받는다.

| 변경 예 | 만료 범위 |
|---|---|
| Road 노드·gate·manager, 조향 보정, 검증된 OSM/projector, 실제 planner 라이브러리 | Road와 Full |
| Parking supervisor, 주차 단계 검증기, 주차 장면·기동 설정 | Parking과 Full |
| 공통 NMPC 모델·설정, 설치된 CARLA 제어 인터페이스 및 공통 가속·제동 보정 | Parking, Road, Full |
| Context 실행기, 수동 observer, 통합 audit | Full |
| 문서·테스트·일반 결과 파일 또는 같은 바이트로 빌드한 planner의 생성 경로만 변경 | 해당 소스 승인 유지 |

manifest는 `nmpc-source-v2:<scope>:sha256:<digest>` 형식이다. 경로가 다른 빌드를 구분할 때는 실제 planner 라이브러리 두 개의 바이트를 사용한다. PCD는 외부 데이터이며 스택 보고서에 경로·크기·SHA-256을 남긴다. 현재 설치 환경에서 ROS launch 세 파일과 road gate·manager·신호 bridge의 console entry point가 가리키는 모듈 바이트를 checkout과 대조했다. 다른 설치 환경에서는 프로젝트를 symlink-install로 다시 빌드하고 해당 설치를 source한 뒤 스택을 시작한다.

## 독립 리뷰 후 보강

| 경로와 함수 | 검증할 수 있는 동작 |
|---|---|
| `scripts/run_nmpc_active.py`의 `adaptive_admission`, `evidence_scope`, `road_predecessor` | 상위 실행기를 거치지 않고 C/D/E/FULL에 adaptive 실제 제어를 요청해도 현재 Full shadow 증명을 CARLA import 전에 검사한다. Fixed A–E 승인의 범위는 Road, adaptive 실제 제어의 범위는 Full이다. |
| `scripts/run_nmpc_parking.py`, `scripts/run_parking.py`의 `adaptive_handoff_admission`, `scripts/nmpc_parking_validation.py`의 `weight_request`, `weight_evidence` | 독립 단계는 Fixed 실제 제어로 제한한다. 통합 handoff의 adaptive 실제 주차는 현재 Full shadow 및 Parking active_full 승인에 연결한다. 실제 solve마다 모드·shadow 여부와 시각·세그먼트·phase를 대조한다. |
| `scripts/run_context_adaptive_nmpc.py`의 `full_mission`, `record_full_run` | observer가 시작되지 않으면 미션을 띄우지 않는다. 주행 중 종료되면 기존 child 정지 절차에 SIGINT를 보내고 종료 시 FULL 디렉터리 식별자를 보존한다. |
| `scripts/nmpc_mission_audit.py`의 `road_source_receipt`, `scripts/analyze_context_adaptive_nmpc.py`의 `replay_run` | 도로·주차 각각의 설정·보정 스냅샷을 기록된 SHA-256과 대조한다. 데이터만 반출한 경우 생략된 Python 파일 수를 상위 결과에 기록한다. 원래 실패 원인은 하위 실행이 미완료이거나 연결되지 않아도 보존한다. |
| `scripts/nmpc_parking_validation.py`의 `cusp_evidence` | 접근 거리는 동일 tick의 위치에서 세그먼트 polyline에 투영해 재계산한다. 원래 경로를 따른 남은 거리와 직선 거리는 다르므로, 직선 거리 비교로 발생했던 기존 정상 기록의 오판을 해소했다. |

과거 주차 기록의 `context.csv` 부재는 당시 소스 해시 목록과 대조한다. 기록기가 포함된 11월 10일 active_full 사본에서 해당 CSV 하나를 생략한 경우를 재현해, 이전의 잘못된 PASS가 `weight_mode_measured: false`와 FAILED로 바뀌었다. 기록기 도입 전 실행은 가중치 모드를 미기록으로 표시한다. 이 구분은 재분석에만 적용한다.

다른 변경 파일에는 `scripts/nmpc_parking_runtime.py`의 ParkingRuntime(보정 경로와 스냅샷), `scripts/analyze_nmpc_parking.py`의 CLI, `scripts/prepare_full_mission_signals.py`의 `prepare`, `full_mission_signal.launch.py`, `carla_traffic_light_bridge.py`, `carla_traffic_light_test_controller.py`, `configs/generated/traffic_signals/traffic_signal_mapping.yaml`이 있다. 지도 관련 변경은 매핑 파일을 기준으로 데이터를 찾아 기존 해시를 대조한다. 회귀 테스트는 `tests/test_nmpc_{mission_replay,source_identity,parking_cusp,parking}.py`와 `tests/test_traffic_signals.py`에 있다. 사용 절차는 `docs/context_adaptive_nmpc.md`, `docs/nmpc_actual_road_control.md`에 있다.

현재 설치된 ROS/Autoware underlay와 외부 지도·planner 산출물이 있는 환경에서 검증했다. 새 CARLA 주행 승인과 별도 머신에서의 완전 재설치는 이번 검증에 포함되지 않았다.

최종 코드 `75dfed6`을 다시 `git clone --no-local`한 뒤 위 네 테스트 파일을 같은 명령으로 실행해 238건이 모두 통과했다. 이 클론에서도 세 범위 identity가 작업 checkout과 일치했고, Road B와 adaptive FULL의 선행 승인 부재가 각각 종료 코드 2로 확인됐다. 재분석 입력은 `NMPC_TEST_RESULTS`가 가리키는 별도 기록 트리다. 원본 Python을 제거한 데이터로 검사하는 사례에서는 당시 실행 코드의 생략분까지 해시 대조할 수 없음을 요약에 기록한다.

로컬 ROS 설정을 source하면 기존 선택 패키지 `autoware_tensorrt_common`, `autoware_tensorrt_classifier`, `autoware_tensorrt_plugins`, `bevdet_vendor`의 setup 파일 부재 메시지가 출력됐다. `project_support` 최종 빌드는 종료 코드 0이고 패키지 stderr는 0바이트였다.

## 후속 공통 성능 평가기의 범위

1. Stock·Fixed·Adaptive의 동일한 시각에 동일 기준점(예: rear axle) 차량 자세와 그때 유효했던 참조 polyline을 추출한다. 도로의 동적 참조 버전, 주차의 segment와 진행 방향, 좌표계 및 시계 보정량을 보존한다. Stock 주차의 상태·참조 기록 가능 여부를 먼저 확인한다.
2. 활성 세그먼트에 한정한 선분 투영으로 부호 있는 CTE를 정의한다. 후진에서도 물리 yaw는 그대로 사용하고, 기어 대기·handoff·cusp 정지·최종 HOLD 표본을 분리한다.
3. 표본 시간 가중 RMS·p95·최댓값과 참조 매칭률을 산출한다. 누락 구간, 실패·중단 횟수, 실행별 분모를 함께 남긴다. 반복 비교는 같은 경로·초기 조건을 고정한 뒤 실행 단위로 집계한다.
