# P0 CARLA 재승인과 공통 평가기 준비

> 12월 12일의 선행 승인 기록이다. 이후 실행 결과와 당시 실패에 대한 조치는 [12월 15일 보고서](../../adaptive_safety_recovery.md)에 있다.

**판정.** 2026-12-12 Town05에서 Road 5단계, Parking 5단계, Fixed Actual + Adaptive Shadow 및 Adaptive Actual 통합 미션이 모두 현행 소스의 live 승인을 받았다. Adaptive Actual은 PARKED, 실제 solve 1,689/1,689, p95 9.77 ms, 최종 0.17268 m / 0.11542°였다. 신호·인계·변속·충돌 기준을 충족했다. 이 PC에서 세 모드의 공통 계측 예비 실험을 시작할 수 있다. 발표에 사용할 모드 간 성능 비교에는 아래 평가기의 동일 시각·참조 매칭 검증이 필요하다.

2026-12-12 시작 HEAD `3cd54e98de83608997a2f13f37dfcd3a628916aa`, main 작업 트리 깨끗함. 실행 묶음 `results/p0_reapproval/20261212T070733_911502Z`.

- 동일한 Town05, Epic, 차량과 현행 소스에서 Road A–E, Parking shadow → active_segment0 → active_segment01 → active_segment012 → active_full, Fixed Actual + Adaptive Shadow FULL, Adaptive Actual FULL 순으로 확인한다.
- 각 단계는 원래 실행기의 live 승인, 선행 증명 및 안전 검사를 사용한다. 중단과 재시도는 별도 ID로 보존한다. 승인 실패 시 원인을 확인하고 승인 복구를 먼저 시도한다.
- 승인된 Adaptive 미션이 생기면 11월 승인 `20261110T185638_417295Z`의 측정 정의·장면·시계와 대조한 후 종단, 신호, 인계, 변속, 추종, solver, 충돌·중첩·freshness를 비교한다.
- 기존 Stock 자료의 자세·참조 동기화 가능 여부와 공통 평가기 설계를 정리하고, 실제 PC 및 Docker 이식 의존성을 기록한다. 제어 모델·가중치·보정·감독 임계값은 보호한다.

## 실행 환경과 복구 기록

첫 스택 `stack_20261212T070836_791591Z`은 Epic 1280×720, Town05, 기존 프로젝트 스택, Fast DDS 기본 도메인으로 시작했다. A 통과 후 첫 B는 변환기 교체 후 `list_parameters` 응답 timeout으로 중단됐다. Stock 변환기와 소유권을 복구한 뒤 같은 설정으로 B를 통과했다. 첫 C는 Main의 disengage/freshness 검사에서 멈췄고 두 번째 C는 69회 성공 solve와 계획된 정지를 기록했다.

첫 D는 새 경로 UUID 수신 후 Autoware behavior_planning_container가 SIGSEGV로 종료됐다. 정지된 ego, 정지 인계, converter 복구를 확인한 뒤 같은 설치 XML과 preset으로 종료된 컨테이너만 복구했다. 초기 및 복구 스택 로그에서 동일한 behavior_path_planner·behavior_velocity_planner 두 컴포넌트와 traffic_light 모듈이 로드됐다. 후속 D에서 같은 SIGSEGV를 다시 관측했다. `behavior-recovery/`에 원본 launch 해시와 crash 진단을 저장했다. 실패 사이에 단일 publisher 탐색과 정지 상태 freshness에 실패한 D 시도도 모두 보존했다.

이후 문서화된 촬영 세션 환경 `scripts/midterm_demo_env.sh`로 전환했다. CycloneDDS domain 42에서는 기존 구성과 같은 Epic, 물리 간격, 제한값 및 원래 승인기를 사용한다. 초기 Fast DDS 세션의 증거와 독립 세션의 승인 경로를 구분한다. 세션 종료는 Main clean·스택 owner·해당 증명의 restored converter·직접 시작한 서버 순으로 수행한다.

## Road 재승인

아래 시각은 모두 UTC이다. 각 보고서는 `results/nmpc_active/<단계>/<ID>/validation.yaml`에 있다. Road identity는 `ae84f6ccba30ecc9d5d389aea742d2f948e9276b73b6113fa1836994334be1fc`이며 단계를 진행할 때마다 실행기가 직전 단계의 live 승인과 보정 해시를 대조했다.

| 단계 | 승인 ID | 실제 주행 solve 성공/시도 | p95 (ms) | 측정 결과 |
|---|---|---:|---:|---|
| A | 20261212T072751_956124Z | 해당 없음 | — | dry run 명령 범위 통과. 실제 발행 0은 실행기가 기록한 고정값 |
| B | 20261212T072755_890345Z | 해당 없음 | — | 정지 시험에서 −2.4 m/s² 수신, 이동 0 m |
| C | 20261212T072807_906818Z | 69/69 | 9.20 | CTE RMSE 0.00022 m, 단계 경계 정지 |
| D | 20261212T072959_365296Z | 192/192 | 9.01 | CTE RMSE 0.12433 m, 단계 경계 정지 |
| E | 20261212T073159_811011Z | 210/210 | 9.59 | CTE RMSE 0.12186 m, 단계 경계 정지 |

C·D·E의 Main 자식은 정해진 경계에서 상위 승인기가 중단시킨다. 세 단계 모두 상위 보고서에 safe_stop, 충돌 0, 소유권 충돌 0, 원래 converter 복구가 기록됐다. 두 번째 A 시도에서는 idle gate의 출력 샘플이 없어 `KeyError: 'applied'`로 실패했다. 표의 A에서는 실제 정지와 disengage를 확인하고 gate의 기존 정지 서비스를 호출한 뒤 실제 출력 샘플을 받은 상태에서 dry run을 시작했다.

Road의 추가 PASS ID는 A `20261212T070909_991811Z`, B `20261212T071018_425371Z`, C `20261212T071127_147842Z`다. 실패 ID는 B `070914_154415Z`(서비스 timeout), C `071030_399034Z`(disengage 전제), D `071217_974171Z`와 `071812_923851Z`(planner 종료), D `071611_987706Z`(fresh stopped 전제), D `071659_144979Z`(publisher 구성), A `072232_211038Z`(gate 출력 부재)다. 이 단축 ID의 날짜는 모두 `20261212T`다. 준비 중 포트 점유 또는 최초 ego 정지 전제에서 멈춘 시도도 실행 묶음의 세션 로그에 남겼다. 스택을 분리한 뒤 D가 통과했지만 동일 스택에서 연속 경로를 교체할 때 발생한 native planner SIGSEGV의 코드 원인은 미확정이다.

## Parking 재승인

Parking identity는 `3b4cedc6fb71af2a51d670c774b6b0fa295bcca2968d19f1db1e1b56ab4e7bde`다. 아래는 모두 live PASS이며 각 실행의 충돌 수는 0이다. Shadow의 실제 명령은 기존 parking follower가 내고 NMPC 실제 발행은 0건이었다. 부분 단계의 종료 목표는 해당 cusp에서의 정지다.

| 단계 | 승인 ID | 성공/시도 | p95 (ms) | 확인한 변속 | 최소 여유 (m) |
|---|---|---:|---:|---:|---:|
| Shadow | 20261212T073359_215265Z | 1206/1206 | 9.10 | 3 | 0.540 |
| Active segment 0 | 20261212T073629_611938Z | 340/340 | 6.65 | 0 | 0.765 |
| Active segment 01 | 20261212T073731_121894Z | 457/457 | 7.24 | 1 | 0.757 |
| Active segment 012 | 20261212T073844_774603Z | 542/542 | 7.68 | 2 | 0.762 |
| Active full | 20261212T074131_982578Z | 1150/1150 | 8.26 | 3 | 0.673 |

Shadow 최종 오차는 0.18514 m / 0.19937°, Active full은 0.19577 m / 0.00623°였다. 첫 Active full `20261212T074007_382491Z`는 준비 중 정지 조향 초기화가 거부됐다. 이 실행에는 solve 및 주차 오차 측정치가 없다. 상위 prepare `20261212T073357_855941Z`가 FAILED로 종료한 후 스택을 정리했다. 새 세션의 prepare `20261212T074130_615047Z`는 이번 캠페인의 같은 소스 선행 승인 네 개를 확인하고 Active full을 새로 실행해 통과했다. 서비스 응답의 상세 거부 사유는 기존 실행기가 보존하지 않는다.

## 통합 미션

Full identity는 `1a1c86027bf8c2dab2b791fa6982302487495a0cbd53238b9e17be548ad9d3cc`다. Fixed Actual + Adaptive Shadow는 `20261212T074453_366016Z`에서 PASS였다. 자식 Road FULL `20261212T074455_304325Z`, Main `mission_20261212T074503_836520Z`, Parking `20261212T074513_051738Z`다. Context 검사 23개와 별도 인계·안전 검사 33개를 통과했다.

- Fixed 실제 solve 1,773/1,773, p95 9.764 ms. 같은 주기의 Adaptive shadow solve 1,773/1,773, p95 9.478 ms.
- 실제 도로·주차 CTE RMSE 0.08675 / 0.08543 m, 최종 0.19728 m / 0.19144°, 충돌 0, 세 번 변속, 최소 여유 0.67913 m.
- RED에서 2.00 s 정지, GREEN 후 1.35 s에 재출발, 두 신호 모두 녹색 통과. 적색에서 가장 가까울 때 정지선까지 0.02275 m였다. 반복 검증 시 정지 여유거리의 분포도 기록한다.
- 인계 전 1.00 s 정지, release/acquire 상태 표본 나이 33.2 / 3.3 ms, 명령 중첩 0. 중간 cusp 세 곳 모두 shadow β=0이며 최종 구간에서 β가 활성화됐다.

Adaptive Actual `20261212T074959_202720Z`도 PASS다. 자식 Road FULL `20261212T075001_332053Z`가 위 Shadow의 승인 경로를 기록했다. Main `mission_20261212T075010_148220Z`는 SUCCESS, Parking `20261212T075019_321823Z`는 PARKED다. Context 검사 23개와 엄격 안전 검사 33개가 모두 참이었다. 각 중간 cusp에서 β 최대 0, 최종 세그먼트에서 목표까지 0.593 m일 때 첫 활성, 잘못된 활성 0회가 관측됐다.

### 과거 발표 기준 Adaptive와의 비교

| 측정값 | 2026-11-10 승인 | 2026-12-12 새 승인 |
|---|---:|---:|
| Main / 주차 | SUCCESS / PARKED | SUCCESS / PARKED |
| RED 정지 유지 / GREEN 재출발 지연 (s) | 2.00 / 0.45 | 2.00 / 0.35 |
| 적색 정지선 잔여거리 / 적색 중 최소거리 (m) | 0.495 / 0.427 | 1.037 / 0.984 |
| 인계 전 정지 유지 (s) / road release 속도 (m/s) | 1.10 / −0.000112 | 1.00 / −0.000181 |
| release / acquire 상태 표본 나이 (ms) | 9.37 / 2.21 | 47.84 / 3.36 |
| 도로 제어 발행 시 최대 상태 수신 나이 (ms) | 60.38 | 61.91 |
| 기어 순서 (실측) | F→R→F→R | F→R→F→R |
| 도로 CTE RMSE / 최대 (m) | 0.08618 / 0.25141 | 0.08835 / 0.21026 |
| 주차 CTE RMSE / 최대 (m) | 0.06991 / 0.26268 | 0.06792 / 0.26866 |
| 목표 속도 RMSE 도로 / 주차 (m/s) | 0.29655 / 0.62586 | 0.28155 / 0.62753 |
| 최종 위치 (m) / 방향 (°) | 0.19183 / 0.01816 | 0.17268 / 0.11542 |
| 주차 최소 여유 (m) / 최종 정지 유지 (s) | 0.69455 / 1.00 | 0.68710 / 1.00 |
| 실제 solver 성공/시도, p95 (ms) | 1734/1734, 10.73 | 1689/1689, 9.77 |
| 충돌 / 명령 중첩 / planning stale | 0 / 0 / 0 | 0 / 0 / 0 |

두 실행 모두 적색 침범 없이 두 정지선을 녹색에 통과했다. 새 실행의 세 번 변속은 각각 정지 후 요청됐고, 확인 속도는 모두 0.00048 m/s 이하였다. 각각 실제 기어 확인을 0.20 s 유지한 뒤 다음 방향 FOLLOW가 시작됐다. 도로 명령을 마지막으로 보낸 뒤 주차가 소유권을 받았으며 이후 도로 명령은 0건이다. 도로 주기 초과·누락, 동일 주차 FOLLOW 구간에서 유도한 누락 주기도 모두 0이었다.

동일성 대조에서 모델·가중치·장면·보정·감독 관련 15개 입력 바이트가 일치했다. 서버는 두 실행 모두 0.9.16, 물리 및 목표 wall 간격은 각각 0.05 s였다. 주차 경로는 모두 627점·F/R/F/R이고 목표가 같았으나 새 실행의 주차 시작점이 4.80 cm 달라 경로는 61.7618 m에서 61.8116 m로 길어졌다. 위 CTE는 각 실행의 native 표본 기반 진단이다. 도로는 발행된 제어행, 주차는 FOLLOW행으로 계산한다. 정량 지표에서는 도로 CTE RMSE와 종단 yaw, release 표본 나이가 늘었고 주차 CTE RMSE와 최종 거리는 줄었다. 이번 한 번의 승인에서는 기능·안전 회귀가 관측되지 않았다. 경로 및 초기 조건 차이가 있어 통계적 성능 동등성이나 개선 효과를 판정할 수 없다.

## 독립 검토와 해석 범위

Claude는 마지막 Adaptive Actual `20261212T074959_202720Z`의 안전 증거를 독립적으로 검토해 최종 PASS를 인정했다. Road FULL의 선행 승인은 Road E이며, Road FULL과 통합 주차가 기록한 Adaptive Shadow 승인 경로가 일치한다. 요청·실측 모드는 모두 Adaptive Actual이다. 변속 세 번의 실측 속도는 0.00033~0.00048 m/s였고, 주차 인계 뒤 도로 명령은 0건이었다. Road FULL 승인서[^local-1] · 통합 주차 실행 기록[^local-2]

주차 선행 승인 경로는 prepare 보고서에서 확인할 수 있다. 거기에 기록된 `active_full/20261212T074131_982578Z`는 통합 미션 시작 전에 보관된 승인서 중 당시 parking identity와 fixed·live PASS 조건을 만족한 유일한 실행이다. 통합 미션 자체의 기록에는 사용한 active_full 경로가 생략되어 있어, 두 기록의 대응은 이 조건으로 확인했다. 준비 단계 보고서[^local-3] · 단독 주차 승인서[^local-4]

Claude는 Road A–E 및 Fixed Actual + Adaptive Shadow까지의 선행 승인, 독립 Active full과 통합 주차의 실제 변속, 보호 가중치·제약을 읽기 전용으로 대조하고 해당 범위의 PASS를 인정했다. Road B의 자동 판정에는 인과성 한계가 있다. 정렬 중 −1.5 m/s²였고, 이후 CSV 69~73행에서 기존 −2.4 명령의 수신 나이가 0.192→0.592 s로 늘었다. 74행은 새 stamp의 −2.4를 수신했고 나이는 0.093 s였다. 이 시계열은 watchdog 제동과 일치하지만, 자동 검사에는 제동을 새로 수신했는지와 그 발생 원인을 구분하는 조건이 없다. Road B 제어 원본[^local-5] · [Road B 판정 코드](../../../scripts/run_nmpc_active.py)

Gemini는 공통 기준점, 방향별 선분 투영, 시간 가중 오차, 실패 실행 분모를 검토했다. Codex가 11월 2일 Stock 기록을 대조한 결과, 이 주차 실행의 속도 프로파일 8개 항목은 새 Adaptive와 일치했고 2,380개 연속 프레임과 활성 참조가 남아 있었다. 평가기 첫 대조에 이 실행을 선정했다. 10월 25일 기록은 구형 속도 프로파일과 0.75 s 간격 누락을 처리하는 사례로 쓴다.

## 현재 PC와 Docker 이식 조건

- 호스트에서 Ubuntu 22.04.5, Humble, CARLA 0.9.16, Python 3.10.12, 기존 NMPC venv의 CasADi 3.7.2·NumPy 1.26.4를 확인했다. NVIDIA 580.196.07, RTX 4070 Laptop 8,188 MiB이며 CARLA 시작 직전 가용량은 7,018 MiB였다.
- Docker 29.10.1 client/server가 연결됐다. 로컬의 기존 ROS Noetic 이미지에서 `--pull=never --network none --read-only --device nvidia.com/gpu=all`로 `nvidia-smi -L`이 같은 GPU를 읽었다. GPU 연결 테스트용 이미지만 사용했고 Humble + Autoware + CARLA 통합 이미지 실행은 미검증이다. 드라이버는 호스트에 두고 CDI 장치, Vulkan/디스플레이, ROS DDS와 포트를 컨테이너에서 각각 확인해야 한다.
- Autoware 상위 checkout `1071878`, Universe `6e477c6`. Universe의 accel_map.csv, raw_vehicle_cmd_converter 파라미터, 인터페이스 launch, package.xml, carla_ros.py, carla_state_publisher.cpp에 로컬 차이가 있다. 저장소의 steering-reset·parking-ownership 패치 두 개만 적용하면 전체 바이트가 재현된다고 가정할 수 없다. 포팅 시 설치된 실행 파일·보정 해시와 실제 파라미터를 대조한다.
- Town05 외부 PCD는 344,193,028바이트, SHA-256 `ac91aca5a37ad0e01ace3c9aef269b94afb280bf461884feba7c02bb76269a4a`다. 신호 OSM/projector와 PCD를 같은 지도 루트로 묶고 `-O2` planner 공유 라이브러리 두 개, NMPC 조향표, 인터페이스 accel/brake/steer map, 장면·기동 설정의 실제 해시를 맞춰야 한다.
- 버전·설치 경로·바이너리 증거는 실행 묶음의 `platform.txt`, `installed-runtime.json`, `docker-host.txt`, `*_manifest.json`에 있다. Underlay source 시 기존 TensorRT·BEVDet 선택 패키지의 setup hook 부재가 출력된다. 도로·주차 모드가 실제 사용하는 의존성은 새 컨테이너에서 확인해야 한다.
- 디스크 여유는 시작 시 약 15 GiB였다. 이 저장소에서 통합 Dockerfile을 확인하지 못했다. 포팅 순서는 고정된 Humble/Autoware underlay와 로컬 interface 재빌드, project_support 및 planner overlay 빌드, 지도와 보정 파일의 읽기 전용 마운트, 컨테이너 내 identity 및 ROS 인터페이스 비교, 동일 단계 재승인이다. GPU가 보이는 것과 Epic 렌더링·DDS·시뮬레이션 주기를 함께 만족하는지는 각각 측정해야 한다.
- Road B가 DDS로 전달받은 PID를 사용하므로 컨테이너에서는 runner와 router가 같은 PID 네임스페이스에 있고 그 PID가 실제 router인지 확인해야 한다. CARLA의 loopback 주소도 실행기에서 같은 서버를 가리켜야 한다. converter가 별도 세션으로 복원되므로 Stock 시작 전 실제 writer 수를 확인한다. 호스트 종료 점검에서는 이 캠페인의 복원 converter를 포함한 세션 소유 PID 잔류가 0이었다. gate 파라미터·바이너리와 C++ 상태 발행기의 설치 바이트는 v2 identity가 모두 포괄하지 않으므로 이식 검증에서 따로 대조한다. 호스트 종료 점검[^local-6]

## 증거 및 다음 실험 판정

보존 대상 7,732개 파일의 상대 경로 및 내용 합산 SHA-256은 전후 모두 `a5861bc938e99a246de030883e5ddd487a033383b10c07b897051296b91aaded`였다. 시작 및 종료의 Road/Parking/Full identity 세 개가 일치한다. 마지막 clean은 성공했고 호스트에서 실험 server 포트와 기록한 세션 소유 프로세스가 종료된 것을 확인했다. 검증에 사용한 HEAD는 `3cd54e98de83608997a2f13f37dfcd3a628916aa`다.

비교표의 11월·12월 Adaptive 원본을 현행 분석기로 각각 새 출력 경로에 재분석했다. 둘 다 `historical_replay: PASS`였으며 실제 solver 통계, 도로·주차 추종, 최종 오차, 신호 값이 각 원본과 정확히 일치했다. 현장 승인 근거는 별도 live 보고서다. 11월 재분석[^local-7] · 12월 재분석[^local-8]

- 전체 단계별 실행·선행 승인·오차·solver·안전 판정[^local-9]
- 두 Adaptive 실행의 수치 및 경로 조건[^local-10]
- 기존 파일 전수 해시[^local-11] · 최종 소스 및 live Shadow 확인[^local-12]
- Adaptive Actual 엄격 안전 판정[^local-13] · [공통 평가기 개발 계획](../../common_performance_evaluator_plan.md)

현재 PC의 네이티브 환경은 반복 실험의 계측 예비 주행을 시작할 수 있다. 본 비교의 선행 작업은 공통 평가기를 구현하고 Stock·Fixed·Adaptive 세 모드에서 같은 시각의 자세, 활성 참조, 속도, 명령·적용 시각의 기록률을 확인하는 것이다. 부족한 기존 로그 항목은 결측으로 표시한다. 이번 작업은 승인 및 평가 설계까지이며 보호 대상 제어 파일과 실험 기준의 변경은 없다.

## 로컬 원본 경로

각주는 Main의 로컬 `results/` 아래에 별도 보관한 실행 원본을 가리킨다. [제출용 Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)에는 선별한 자료만 담았다.

[^local-1]: `results/nmpc_active/FULL/20261212T075001_332053Z/validation.yaml`
[^local-2]: `results/main_full_mission/mission_20261212T075010_148220Z/parking/20261212T075019_321823Z/result.yaml`
[^local-3]: `results/context_adaptive_nmpc/active/20261212T074130_615047Z/preparation.yaml`
[^local-4]: `results/nmpc_parking/active_full/20261212T074131_982578Z/validation.yaml`
[^local-5]: `results/nmpc_active/B/20261212T072755_890345Z/control.csv`
[^local-6]: `results/p0_reapproval/20261212T070733_911502Z/after_cleanup.json`
[^local-7]: `results/p0_reapproval/20261212T070733_911502Z/replay_baseline/summary.yaml`
[^local-8]: `results/p0_reapproval/20261212T070733_911502Z/replay_new_adaptive/summary.yaml`
[^local-9]: `results/p0_reapproval/20261212T070733_911502Z/stage_inventory.yaml`
[^local-10]: `results/p0_reapproval/20261212T070733_911502Z/adaptive_comparison.json`
[^local-11]: `results/p0_reapproval/20261212T070733_911502Z/original_hash_verification.json`
[^local-12]: `results/p0_reapproval/20261212T070733_911502Z/final_identity_verification.json`
[^local-13]: `results/context_adaptive_nmpc/full_mission/20261212T074959_202720Z/strict_audit/acceptance.yaml`
