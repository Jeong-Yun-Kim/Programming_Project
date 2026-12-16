# 12월 15일 도로 정지 유지와 신호 검증기 복구

> [공식 비교 CSV](studies/final_nmpc/data/comparison.csv)에서 블록 1의 승인 행 세 개가 이 보고서 마지막 표에 해당한다. [복구 전 시도](final_comparison_20261215.md)는 별도 실행이다.

시작 버전은 `main@c3dce7d`다. 12월 12일의 live 승인은 해당 버전에 적용되는 소스 해시 기준으로 유효했다. 12월 15일 비교에서는 동일한 해시에서도 Adaptive가 두 번 중단됐다. 이번 결과의 원본 루트는 복구 캠페인[^local-1]이다.

## 수정 전 증거

- **2413번 적색선 침범.** 정지선의 ROS map 좌표 양 끝은 약 (−150.294, 137.254), (−150.321, 133.754) m다. 후보 경로에 투영한 정지선 위치는 95.03275 m다. 신호 검증기는 정지선과 앞범퍼 투영의 차이를 −2.832 mm로 기록했고 도로 노드의 후속 표본은 −4.385 mm였다. 정지선 6 m 안의 발행 행 105개를 분석했다. 전방 21개 노드의 목표 속도가 모두 0이고 실측 종속도 절댓값이 0.05 m/s 미만인 행은 47개였다. 같은 ROS 스탬프로 연결한 발행 가속도는 최대 +0.33248 m/s²였다. 그날 기록에는 CARLA가 보고하는 실제 페달 값이 없어, 변환기 출력과 동일 명령의 물리 입력을 직접 연결할 수 없다. 시각·참조·명령 대조 CSV[^local-2] · [부호·재생 근거](final_comparison_20261215.md)
- **Odometry 감시 중단.** 두 신호를 녹색으로 통과한 뒤 검증기 자체의 마지막 콜백 이후 1초 조건에서 실패했다. 같은 시간 다른 수신기에는 120행이 남았고 최대 수신 간격은 0.058초다. 검증기의 원래 단일 실행기에서는 시뮬레이터 RPC, 경로 투영과 저장이 끝날 때까지 구독 콜백도 대기한다. 실제 ROS 격리 시험에서 검증 타이머를 1.15초 점유하자 독립 발행자가 보낸 23개 동안 기존 실행 방식의 수신 콜백은 0회였고 수신 나이는 1.200초였다. 분리한 콜백에서는 23회 수신하고 나이는 0.041초였다. 실제 과거 실패 순간에 느렸던 호출이나 DDS 내부 도착 시각은 미기록이다. 재현 결과[^local-3]

## 구현과 판정 근거

도로 솔버는 부호 있는 실측 속도를 첫 상태에 넣고 전진 구간의 다음 상태에는 음수가 아닌 속도를 요구한다. 이산 모델에서 첫 가속도 하한은 −v₀/0.1이다. 실측 속도가 작은 음수일 때 정지 horizon에서도 양의 가속도가 나오는 것은 이 제약과 일치한다. 같은 입력으로 Fixed와 Adaptive를 재생해 양쪽에서 확인했다. 도로 감시기와 신호 검증기는 침범을 실제로 검출했다.

신호 검증기는 두 작업 스레드를 사용한다. 경로·궤적·신호 갱신과 검증 타이머는 같은 콜백 그룹에서 차례로 실행한다. odometry와 ROS 시계는 타이머가 CARLA 응답을 기다리는 중에도 갱신된다. odometry의 헤더, 콜백 시각, 헤더가 마지막으로 진행한 시각, 스트림 단절 이력은 하나의 수신 기록으로 전달한다. 기존 1초 기한을 유지한다. 실제 수신 단절, 오래되거나 진행하지 않는 헤더, arm 이후 기록된 단절과 역행을 검사한다. `odometry_receipts.csv`에는 헤더·콜백 시각이, `signal_timer.csv`에는 각 타이머의 시작·종료와 진입·탈출 시점의 수신 순번이 남는다. Humble 구독 인터페이스에서 콜백 처리 전에 DDS 안에서 대기한 시간을 직접 측정하지 못했다.

실제 검증기와 시뮬레이션 시계를 별도 ROS 도메인에서 실행했다. 타이머 1.2초 지연 중 24건을 받았고, 검사 때 콜백 나이는 0.036초였다. 이어 발행을 중단하고 시계만 진행하자 헤더 나이 1.150초, 콜백 나이 1.187초에서 stale을 반환했다. 실제 검증기 정상·단절 시험[^local-4]

비교 관측기는 CARLA `get_control()`의 throttle·brake·steer·gear를 프레임이 유지된 경우에만 기록하고, 스냅샷 자세에서 구한 차량 꼭짓점도 보존한다. NMPC, vehicle gate, raw converter의 ROS 명령은 각각 원본 스탬프와 관측기 monotonic 수신 시각을 기록한다. 서로 다른 주기의 메시지를 같은 command ID로 단정하지 않고, 일치 스탬프의 유일성과 실제 프레임 차이를 표시한다. [관측기](../scripts/comparison_observer.py)

도로에서는 21개 노드가 모두 전진 정지 참조이고 실측 종속도 절댓값이 기존 정지 기준 0.05 m/s 미만이면 종방향 브레이크 유지를 시작한다. 유효한 전진 정지 horizon이 유지되는 동안 속도 0과 기존 가속 하한 −1 m/s²를 발행한다. 움직이는 참조가 하나라도 나타나면 그 주기부터 원래 solver 명령을 사용한다. 매 주기 solve·제약·freshness·소유권 검사와 조향 경로는 그대로 실행한다. 12월 15일 정지선 침범 실행을 재생하면 59.55초에 유지가 시작되고 79개 정지 주기에서 제동이 선택된다. 세 개의 다른 기록에서 GREEN 후 첫 이동 horizon에서 유지 해제를 확인했다. 이는 기록된 상태를 그대로 사용한 명령 재생이며 차량의 변경 후 물리 거동은 별도 CARLA 시험으로 판정한다. 4개 실행 재생[^local-5]

## 검증 및 소스 범위

- 신호 검증기·관측기 변경은 `9bda3eb`, 정지 유지와 전용 테스트는 `ed28d50`에 기록했다. 12월 12일의 승인 영수증과 대조해 도로 및 전체에서 신호 검증기, 도로 제어 노드, 도로 명령 모듈 세 파일이 달라졌고 주차에서는 차이가 없었다. 기존 검사가 선택한 fixed live 주차 선행 승인은 `20261212T074131_982578Z`다. 범위별 입력과 해시[^local-6]
- `project_support` 빌드와 프로젝트 회귀 847건이 통과했다. 패키지 자체의 별도 검사는 30건 통과, 1건 skip, flake8과 pep257 실패였다. 비교 기준 로그의 코드 스타일 경고 415건이 이번에는 426건이다. 초기 sandbox의 ROS 로그 쓰기·DDS 소켓 실패와 잘못된 작업 경로에서 중단한 패키지 lint 실행도 보존했다. 전체 회귀[^local-7] · 패키지 검사[^local-8] · 빌드[^local-9]
- 최초 C `20261215T035658_321257Z`는 1.60 m/s 주행에서 게이트가 0.200초 된 명령을 거부해 FAILED였다. solve 23/23, 정지 유지 발행 0, 충돌 0, 안전 정지를 확인했다. 정리 시 해당 서버가 SIGTERM 기한을 넘겼고 PID와 전용 로그 경로를 대조해 SIGINT로 종료했다. 이 시도는 분모에 남긴다. C 판정[^local-10] · 서버 정리[^local-11]

## CARLA 도로 선행 승인

최종 제어 소스는 `ed28d50`다. A는 정지 상태의 명령 구성, B는 독립 감시기의 정지 응답을 검사한다. C–E의 오차는 도로 제어 노드가 기록한 해당 단계의 횡오차다.

| 단계 | UTC 실행 ID | 판정 | solve 성공/시도 | p95 (ms) | 횡오차 RMSE (m) |
|---|---|---|---:|---:|---:|
| A | 20261215T040143_472823Z | PASS | 0/0 | — | — |
| B | 20261215T040147_490204Z | PASS | 0/0 | — | — |
| C | 20261215T040416_391997Z | PASS | 69/69 | 8.60 | 0.00069 |
| D | 20261215T040602_401899Z | PASS | 193/193 | 8.23 | 0.12552 |
| E | 20261215T040758_316462Z | PASS | 210/210 | 8.34 | 0.12307 |

B에서 감시기가 적용한 가속도는 −2.4 m/s²였다. C–E는 단계 경계에서 안전 정지를 확인했고 충돌은 모두 0건이었다. 중간 소스의 A·B를 통과한 뒤 C에서 명령 나이로 중단됐고, 이어 시작한 독립 C 세션은 출발 전 해시 불일치로 종료됐다. 최종 소스로 A부터 다시 시작했다. 최종 소스 C의 첫 시도 `20261215T040159_440403Z`는 명령 lease 만료로 중단됐다. 3/3 solve 성공, 제동 유지 개입 0건, 충돌 0건, 안전 정지였다. 첫 제어 주기의 벽시계 시간은 약 274 ms였다. 단독 스택에서 재시작한 C가 표의 PASS다. 두 주행 중단 모두 감시기가 작동한 기록이며 지연의 단일 원인은 특정하지 못했다.

## Full Mission 재승인

| 항목 | Fixed Actual + Adaptive Shadow | Adaptive Actual |
|---|---:|---:|
| Context 실행 ID | 20261215T040955_447912Z | 20261215T041458_365336Z |
| Road FULL 실행 ID | 20261215T040957_367426Z | 20261215T041500_486954Z |
| Main 실행 ID | 20261215T041006_178455Z | 20261215T041509_208584Z |
| 결과 | PASS / PARKED | PASS / PARKED |
| 2413 RED 최소 여유 (m) | 0.954 | 0.868 |
| GREEN 후 재출발 (s) | 1.45 | 1.45 |
| 실제 solve 성공/시도 | 1,695/1,695 | 1,693/1,693 |
| 실제 solve p95 (ms) | 9.59 | 9.57 |
| 최종 위치 오차 (m) | 0.198 | 0.172 |
| 최종 방향 오차 (°) | 0.089 | 0.032 |
| 엄격한 안전 검사 | 33/33 | 33/33 |

Adaptive는 2413에서 2.00초 정지한 뒤 출발했고 2395도 녹색에서 통과했다. 도로 제어권 해제 전 정지는 1.05초, 해제 속도는 −0.000132 m/s, 해당 상태의 수신 나이는 0.0294초였다. 주차 획득 뒤 도로 명령과 명령 중첩은 모두 0건이다. F/R/F/R의 세 변속에서 실측 기어가 바뀐 프레임의 속도는 각각 0 m/s였으며 엄격한 cusp 검사도 통과했다. 최소 여유는 0.697 m, 최종 속도는 0.000090 m/s였고 1.00초간 주차 정지를 유지했다. 충돌은 0건이었다. Adaptive 승인[^local-12] · 정지 인계와 변속[^local-13] · Fixed + Shadow 승인[^local-14]

Adaptive의 RED 구간에서 저속과 정지 참조 조건을 만족한 20행 모두에 유일한 같은 스탬프의 도로·게이트·변환기 명령이 있었다. 원래 solver 가속도는 −0.1603~+0.0279 m/s²였고, 도로 발행값은 전부 −1.0 m/s², 게이트 출력은 −1.5~−1.0 m/s²였다. 변환기 brake는 0.300~0.600이었다. 직전 CARLA 프레임과의 시각 차이는 최대 51.5 ms였고 이 프레임들의 적용 스로틀은 전부 0, 브레이크는 0.296~0.600, 기어는 전부 전진이었다. 첫 저속 신호 표본부터 RED 종료까지 정지선 여유는 0.8697 m에서 최소 0.8677 m로 변했다. 과거 실패에는 실제 페달도 공통 command ID도 없어 사후에 같은 수준으로 인과를 복원할 수 없다. 프레임별 명령·물리 입력[^local-15]

신호 검증기는 odometry 수신 1,431행을 기록했고 최대 콜백 간격은 0.128초, 최대 검증 타이머 실행시간은 0.228초였다. 일반 주행에서는 stale 중단이 없었고, 별도 실제 ROS 발행 중단 시험에서는 stale이 검출됐다. 12월 12일과 같은 분석기의 도로 횡오차 RMSE는 0.08835 → 0.08833 m, 주차 횡오차 RMSE는 0.06792 → 0.06963 m, solver p95는 9.77 → 9.57 ms였다. 공통 평가기가 이번 복구 주행에서 계산한 도로·주차 CTE RMSE는 각각 0.08831 m, 0.07242 m다. 두 분석기는 참조 연결과 시간 가중 방식이 다르다. 같은 분석기에서도 단일 실행 차이로 반복 성능의 개선이나 동등성을 판정할 수 없다. 공통 평가 원본[^local-16] · 12월 12일 승인[^local-17]

## Docker와 배포

이 PC의 r11 호스트 의존 컨테이너에서는 CARLA 0.9.16/Town05 정지 스택과 오프라인 IPOPT 24/24가 확인됐다. 이번 복구 커밋의 Full Mission은 네이티브 환경에서 실행했다. 휴대용 이미지 빌드와 타 PC 주행은 미검증이다. 도로 검증 중 루트 파일시스템 일반 사용자 가용 공간은 3.29 GiB였고 외부 마운트는 발견하지 못했다. 기존 빌드 조사에서 공식 base의 압축·해제 용량 합계만 10.48 GB였다. 파일이나 이미지 삭제는 수행하지 않았다. 외부 저장장치에서 새 Docker 데이터 루트를 사용할 수 있을 때 고정 Autoware 수정 6개와 보정 파일, Town05 PCD 체크섬, ROS 컴포넌트 공유 라이브러리 로드를 점검한 뒤 컨테이너 안에서 새 소스 해시로 승인해야 한다. [호스트 의존 실행과 휴대용 이미지 상태](../docker/README.md) · 스토리지 측정[^local-18]

## 같은 소스와 시나리오에서 시행한 짝 비교

별도 Stock 파일럿 `041931_777733Z`로 측정 계약을 확인한 뒤, 한 블록의 순서를 Stock → Fixed → Adaptive로 고정했다. 세 실행 모두 동일한 커밋, Town05 지도, 차량, 물리 시간 간격, 경로·목표 및 속도 프로파일 조건으로 등록 검사를 통과했다. 주차 경로는 각 실행의 실제 인계 자세에서 생성되며 평가기는 그 실행의 활성 세그먼트를 사용한다. 각 모드에서 실제 시작한 본 미션은 1회, 완주는 1회, 충돌·RED 침범은 0회였다.

| 블록 1 실측 | Stock | Fixed | Adaptive |
|---|---:|---:|---:|
| 실행 ID (2026-12-15 UTC) | 042509_895516Z | 043002_468660Z | 043459_132039Z |
| 도로 CTE RMSE (m) | 0.2050 | 0.0907 | 0.0887 |
| 주차 CTE RMSE (m) | 0.0385 | 0.0728 | 0.0735 |
| 도로 목표 속도 RMSE (m/s) | 0.4804 | 0.3131 | 0.2814 |
| 주차 목표 속도 RMSE (m/s) | 0.5651 | 0.6290 | 0.6275 |
| 최종 위치 오차 (m) | 0.1982 | 0.1778 | 0.1902 |
| 최종 방향 오차 (°) | 0.2658 | 0.1736 | 0.1257 |
| RED 최소 여유 (m) | 1.929 | 0.829 | 0.921 |
| 필터 적용 차체 종방향 jerk RMS, 도로 / 주차 (m/s³) | 1.470 / 0.709 | 1.845 / 1.118 | 1.758 / 1.093 |
| solve 시간 p95 (ms) | 0.362¹ | 9.38 | 9.89 |
| NMPC solve 성공/시도 | — | 1,691/1,691 | 1,696/1,696 |

¹ Stock은 도로 횡제어 OSQP의 내부 보고 시간이다. NMPC는 도로·주차의 solver 호출 시간을 집계했다. 세 모드의 상태 수신부터 물리 액추에이터 반영까지 전체 지연은 공통 명령 ID가 없어 미측정이다. Jerk는 20 Hz 연속 CARLA 프레임의 가속도에 같은 median·mean 필터와 차분을 적용했다. 원시 jerk와 time coverage는 각 실행의 metrics.json에 있다. 도로 오차와 주차 오차의 순위가 달랐고 이 한 블록으로 우월성, 분산, 장기 성공률이나 α·β의 개별 효과를 추정할 수 없다. 개별 실행표[^local-19] · 짝 비교 집계[^local-20] · 오차 그림[^local-21]

첫 Stock 본 블록 준비 시도 `042426_141485Z`는 서버 SIGSEGV와 스택 준비 실패로 미션 시작 전에 끝났다. 포트와 GPU 반환을 확인하고 같은 블록에서 새 실행 ID를 사용했다. RED 복구를 위한 독립 Adaptive 1회와 등록 Adaptive 1회는 각각 완주했다. 수정 전 Adaptive 2회 중단, 재승인 C 주행 중단 2회, 해시 불일치로 주행하지 않은 준비 1회 및 Stock 기동 실패 1회는 목적과 소스별로 보존했다. 과거 입력 파일 1,327개의 SHA-256을 종료 시 다시 계산해 시작 명세와의 일치를 확인했다. 선행 단계별 영수증[^local-22] · 과거 증거 명세[^local-23]

## 역할과 검증 한계

Claude가 도로 정지 명령과 전용 테스트를 작성했다. Codex가 신호 검증기의 콜백과 시계 처리, 비교 관측기의 CARLA·ROS 계측, 소스 동결, 회귀 시험, 승인 및 짝 비교를 통합했다. 동결한 소스에서는 2초 RED 대기와 GREEN 출발, 정지 인계, 세 번의 변속을 재현했다. 더 긴 RED 대기, 다른 노면·차량·지도, 반복 성공률은 별도 실험이 필요하다.

### 최종 독립 검토

- **Claude**는 신호 검증기와 페달 계측 코드를 검토하고 Adaptive 복구 실행 `20261215T041458_365336Z`의 엄격한 안전 판정을 확인했다. 제동 유지는 RED와 경로 끝에서 각각 한 번 진입했다. 경로 끝에서도 도로 명령 해제와 주차 제어권 획득 순서가 지켜졌다. 이 판정은 해당 복구 주행 1회에 대한 것이다. 이후 완료된 짝 비교 블록은 Codex가 별도로 검증했다. 정지 인계 감사[^local-13]
- **Gemini**는 최종 요약을 한 차례 검토해 두 수정의 기술적 근거와 동일 조건 추종 비교 기준이 충분하다고 판단했다. RED 실패 당시 페달 상태는 간접 근거이며, 수정 후 20개 표본의 페달은 인접 CARLA 프레임에서 관측한 값이다. Odometry 시험은 콜백 지연을 재현했으며, 과거 지연을 일으킨 특정 RPC와 GIL 점유 여부는 미확인이다. 신호·궤적 콜백은 검증 타이머와 그룹을 공유하므로 장시간 타이머 지연에 대한 별도 검증 여지도 있다.
- **발표 범위.** 등록 블록에서 Adaptive의 도로 CTE RMSE는 Fixed보다 약 2 mm 작았고, 주차 CTE RMSE는 Stock에서 가장 작았다. 한 블록으로 반복 성능이나 장시간 RED 안전성을 일반화할 수 없다. Stock의 OSQP 내부 시간과 NMPC의 IPOPT 호출 시간은 각 계측 범위를 붙여 제시한다.

## 로컬 원본 경로

각주는 Main의 로컬 `results/` 아래에 별도 보관한 실행 원본을 가리킨다. [제출용 Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)에는 선별한 자료만 담았다.

[^local-1]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc`
[^local-2]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/before_stop/chain.csv`
[^local-3]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/executor_probe.json`
[^local-4]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/validator_probe.json`
[^local-5]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/replay_hold.json`
[^local-6]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/frozen_ed28d50.json`
[^local-7]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/final_suite.log`
[^local-8]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/package_root.log`
[^local-9]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/candidate_build.log`
[^local-10]: `results/nmpc_active/C/20261215T035658_321257Z/validation.yaml`
[^local-11]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/20261215T035523Z-ABC/cleanup_recovery.json`
[^local-12]: `results/context_adaptive_nmpc/full_mission/20261215T041458_365336Z/summary.yaml`
[^local-13]: `results/context_adaptive_nmpc/full_mission/20261215T041458_365336Z/strict_audit/acceptance.yaml`
[^local-14]: `results/context_adaptive_nmpc/shadow/20261215T040955_447912Z/summary.yaml`
[^local-15]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/actual_evaluation/00-adaptive-20261215T041423_362715Z/stop/chain.csv`
[^local-16]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/actual_evaluation/00-adaptive-20261215T041423_362715Z/metrics.json`
[^local-17]: `results/context_adaptive_nmpc/full_mission/20261212T074959_202720Z/summary.yaml`
[^local-18]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/storage_during_recovery.json`
[^local-19]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/paired_summary/individual.csv`
[^local-20]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/paired_summary/paired.json`
[^local-21]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/paired_summary/paired_errors.png`
[^local-22]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/stage_receipts.json`
[^local-23]: `results/adaptive_safety_recovery/20261215T034716Z_nOjDAc/historical_inputs.json`
