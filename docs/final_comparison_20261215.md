# 12월 15일 Town05 실험 결과

> 이 보고서는 12월 15일 **안전 복구 전** 시행을 보존한다. 제출용 세 모드 완주 블록은 이후의 [재승인과 짝 비교](adaptive_safety_recovery.md) 및 [공식 표](studies/final_nmpc/data/comparison.csv)에 있다.

**세 제어기의 우열은 미판정이다.** 기본 블록에서 Stock과 Fixed가 완주하고 Adaptive가 도로에서 중단됐다. 별도의 Adaptive 복구 시도에서 적색 정지선 침범이 재현성 검증의 차단 사유가 됐다. 오늘 실제 미션 5회 중 3회 완주, 2회 실패다. 준비만 진행한 2건도 기록했다. 12월 12일의 12단계 승인은 당시 조건의 실증이며 12월 15일 결과와 함께 보존한다. 전체 개별 실행 CSV[^local-1] · 짝 통계와 분모[^local-2] · [이전 승인](exec-plans/completed/p0_live_reapproval_20261212.md)

## 새로운 CARLA 실행

CARLA 0.9.16 Town05, Lincoln MKZ 2020, Epic, 물리 step 0.05 s, 도로 상한 11.11 m/s, 주차 순항 +1.5/−1.0 m/s를 사용했다. 각 시도마다 월드와 스택을 새로 시작했다. Stock 파일럿과 본실험의 완주 2건은 지도·속도·초기 자세·목표·신호·날씨·장면 입력 대조를 통과했다. 목표와 계획기 설정을 공유해도 실제 차량 상태에 따라 도로 계획과 주차 진입 경로는 달라진다.

| 역할 | 실행 ID | 결과 | 도로 유효/대상 행 | 주차 유효/대상 행 |
|---|---|---|---:|---:|
| 기동 점검 | 00-stock-20261215T012430_383705Z | 준비 실패. 스택 준비 전 종료 | — | — |
| 기동 점검 | 00-stock-20261215T012602_104394Z | 준비 중 세션 중단. 미션 시작 기록 없음 | — | — |
| Stock 파일럿 | 00-stock-20261215T013537_622065Z | PARKED | 272/272 | 2354/2358 |
| 블록 1 Stock | 01-stock-20261215T014055_367776Z | PARKED | 273/273 | 2315/2319 |
| 블록 1 Fixed | 01-fixed-20261215T014550_951659Z | PARKED, Fixed Actual | 289/289 | 2224/2228 |
| 블록 1 Adaptive | 01-adaptive-20261215T015053_696769Z | 두 신호 녹색 통과 후 odometry 검사 실패 | 234/234 | 0/0 |
| 독립 Adaptive 복구 | 00-adaptive-20261215T015416_568345Z | RED 침범 검출, 안전 정지 | 153/153 | 0/0 |

## 공통 기준의 실측값

CTE와 속도 오차는 actor origin을 ROS map의 활성 참조 선분에 투영한 시간가중 RMSE다. CTE p95·최대는 절대오차 기준이다. 주차에서는 FOLLOW 경계 네 행이 제외됐다. 완주 2건의 도로 유효시간 비율은 모두 100%, 주차는 각각 99.83%, 99.82%다. 두 Adaptive 행은 중단 시점까지의 도로만 포함한다. 3개 모드 모두 완주한 짝이 없어 짝별 차이의 평균·표준편차·범위는 산출할 수 없다. [평가기 정의와 재현 명령](controller_comparison.md)

| 실행 | 도로 CTE RMSE / p95 / 최대 (m) | 도로 속도 RMSE (m/s) | 주차 CTE / 속도 RMSE (m, m/s) | 최종 위치 / yaw (m, °) | 최소 주차 여유 (m) |
|---|---|---:|---|---|---:|
| Stock 파일럿 | 0.210 / 0.478 / 0.490 | 0.476 | 0.038 / 0.570 | 0.190 / 0.377 | 0.531 |
| Stock 본실험 | 0.207 / 0.462 / 0.486 | 0.505 | 0.037 / 0.567 | 0.196 / 0.253 | 0.540 |
| Fixed 본실험 | 0.089 / 0.212 / 0.222 | 0.312 | 0.090 / 0.634 | 0.184 / 0.066 | 0.678 |
| Adaptive 본실험, 부분 도로 | 0.095 / 0.198 / 0.214 | 0.282 | — | — | — |
| Adaptive 복구, 부분 도로 | 0.096 / 0.204 / 0.215 | 0.282 | — | — | — |

같은 블록의 완주 2건에서 Fixed는 도로 CTE가 0.118 m 작았고 주차 CTE는 0.054 m 컸다. 최종 위치오차는 Fixed에서 0.012 m 작았다. 최종 위치에는 공통 supervisor의 0.20 m HOLD 조건이 관여한다. 한 번씩의 관측으로 일반적인 성능 순위나 α·β의 기여도를 추정할 수 없다. Stock과 Fixed 모두 두 신호를 녹색에 통과했고 세 번 정지 변속했다. GREEN 재출발은 각각 1.35 s, 0.60 s였고 RED 구간 최소 앞범퍼 여유는 1.907 m, 0.506 m였다. Fixed의 엄격 감사에서 인계 명령 중첩은 0건이었다. 오늘 미션 5회 모두 미션 기록의 충돌은 0건이다. Fixed 인계 감사[^local-3]

| 본실험 완주 | 도로 종가속도 / jerk RMS (m/s², m/s³) | 주차 종가속도 / jerk RMS | 도로 / 주차 전륜 조향률 RMS (rad/s) |
|---|---|---|---|
| Stock | 1.232 / 5.840 | 2.688 / 81.708 | 0.0187 / 0.2615 |
| Fixed | 1.608 / 9.509 | 4.226 / 122.335 | 0.0384 / 0.1327 |

Jerk는 실측 종가속도의 시간차분이다. 정규화된 throttle, 명령 jerk 및 CARLA 실제 적용 시각은 측정 정의가 다르다. 주차의 큰 차분에는 저속 제동 과도응답이 포함된다. 제어기별 내부 horizon을 같은 ROS 틱으로 엄격히 매칭한 별도 분석에서 본실험 Stock은 273/273, Fixed는 214/289였다. 표의 주 지표는 모두 Main에서 확인된 계획기 출력을 쓴다.

### 독립 검토 후 재분석

Gemini의 시각·프레임·통계 검토와 Claude의 적색 대기·jerk 검토를 반영해 원본 다섯 실행을 다시 계산했다. 도로 평가 대상 1,221행 중 음수 헤더 나이는 0건이었다. 이전 평가 결과에 있던 모든 지표가 일치했고 개별 실행 CSV와 짝 통계 JSON도 바이트 단위로 같았다. 새 관측기의 전륜각 결측 처리는 반대 부호·비유한 각도 다음에 정상 표본이 들어오는 모의 입력으로 검증했다. 다섯 실행의 원본 입력 해시는 재분석 전후가 같았고, 세 제어 소스 identity는 12월 12일 승인값과 일치했다. 검증 영수증[^local-4] · 재분석 코드[^local-5]

| 실행 | 이동 중 도로 CTE RMSE (m) | 2413 RED 저속 대기 유효시간 (s) | 대기 중 속도 RMSE (m/s) | 20 Hz 필터 jerk RMS 도로 / 주차 (m/s³) |
|---|---:|---:|---:|---:|
| Stock 파일럿 | 0.223 | 1.80 | 0.351 | 1.381 / 0.698 |
| Stock 본실험 | 0.220 | 1.80 | 0.491 | 1.585 / 0.686 |
| Fixed 본실험 | 0.096 | 4.05 | 0.049 | 1.847 / 1.010 |
| Adaptive 본실험, 중단까지 | 0.100 | 1.80 | 0.029 | 1.795 / — |
| Adaptive 복구, 중단까지 | 0.111 | 4.20 | 0.038 | 1.759 / — |

이 표는 사후 보조 분석이다. 이동 기준은 실측 차체 종속도의 절댓값 0.15 m/s 이상이다. 적색 대기의 유효시간은 이 문턱 미만이고 선 전방 15 m 이내인 인접 표본만 포함한다. 반복 크리프 사이의 대기 시간도 합산될 수 있어 2초 연속 정지를 입증하는 수치로 사용할 수 없다. Stock 본실험에서는 대기 중에도 선분 투영 목표 속도와 실측 속도의 차이가 컸다. 20 Hz 필터 jerk는 두 모드의 완주 데이터를 같은 대역에서 비교할 수 있지만 차량 승차감 평가와 반복 간 분산 추정에는 추가 측정이 필요하다. [필터·표본 정의](controller_comparison.md) · 다섯 실행별 유효시간과 표본 수[^local-6]

새 관측기를 네이티브 Town05의 정지 Lincoln에서 실행했다. 3176~3286 프레임(5.50초)이 연속이었고 111/111에서 전륜각이 기록됐으며 실측 종속도 절댓값의 최대는 0.031 m/s였다. 관측기 종료 코드는 0이었다. 전체 점검은 **FAILED**다. SIGINT 이후 스택의 `motion_planning_container`가 −11로 종료됐고, CARLA 서버가 25초 종료 기한을 넘겼다. 이후 서버에 SIGTERM을 보냈고 종료 시점에 점유된 RPC 포트와 잔여 converter는 없었다. 이 정지 점검은 주행 횟수에서 제외했다. 정지 점검 영수증[^local-7] · 스택 종료 로그[^local-8]

종료 문제를 분리하기 위해 기본 월드 Town10HD_Opt에서 차량 0대, ROS 스택 없이 CARLA 서버만 새로 시작했다. SIGTERM 후 1.57초 만에 종료 코드 143을 반환하고 RPC 포트를 해제했다. 이 실측으로 확인한 범위는 서버 단독 종료다. Town05 스택의 종료 장애 원인은 미확정이다. 서버 단독 종료 기록[^local-9]

## 중단 원인

1. **본실험 Adaptive**는 2413·2395 신호를 녹색에 통과한 후 신호 검증기가 1초 odometry 신선도 조건에서 중단했다. 같은 시각 전후 3초의 별도 관측기에는 120행이 있었고 최대 수신 간격은 0.058 s였다. 검증기 자체의 콜백 지연 원인은 더 확인해야 한다. 도로 NMPC 473회 모두 수렴했고 안전 정지했다. 원본 FULL 판정[^local-10]
2. **독립 Adaptive 복구**에서는 2413번 적색 신호에서 앞범퍼가 정지선을 **2.832 mm** 넘었다. 정지 판정 시점에는 16.925 mm의 여유가 있었고 이후 미세한 전진이 누적됐다. 신호 검사기와 NMPC 도로 감시기가 각각 침범을 검출했다. 안전 정지와 소유권 복원이 기록됐다. 신호 판정 원본[^local-11] · 도로 감시기 판정[^local-12]

복구 실행에서 신호 검증기의 최소 여유는 −2.832 mm다. 별도로 기록한 도로 노드는 67.65 s의 명령 미발행 행에서 −4.385 mm를 관측했다. 두 값 모두 앞범퍼 침범을 가리키며 각각의 시각과 기록원을 유지한다. 도로 소유권 복원은 성공했다. Main의 속도 상한 복원은 `velocity_smoother_container` 서비스 시간 초과로 `restored: false`였고, Main에는 Python 인자 변환 오류도 남았다. 도로 프레임 기록[^local-13] · 소유권 기록[^local-14] · Main 정리 결과[^local-15]

복구 실행의 67.05 s에서 21개 참조 속도 모두 0, 실측 부호 속도 −0.02995 m/s, NMPC 가속도 +0.29948 m/s², 명령 속도 0, 관측된 converter throttle은 0.464였다. 전진 구간 제약과 이산 모델은 첫 스텝에 `v₁ = v₀ + 0.1a₀ ≥ 0`을 요구한다. 시각 60초 이후 정지 horizon과 `v₀ < −0.001 m/s`가 함께 관측된 발행 주기 20개를 기존 solver에 입력했다. 당시 기록된 상태·경로·이전 입력으로 매번 cold start했을 때 **Fixed와 Adaptive 양쪽 모두 20/20에서 +0.193~+0.332 m/s²**를 산출했다. 각 모드에서 15/20이 이론 하한의 0.002 m/s² 안에 있었고, 고정·적응 출력의 최대 차이는 0.0072 m/s² 이하였다. 이는 음의 순간 속도 입력이 양의 가속도 요구로 이어지는 과정을 설명한다. 실제 차량에 적용된 pedal 값을 같은 명령 ID로 직접 연결하지 못했으므로 2.832 mm 전체를 이 원인 하나에 귀속할 수 없다. β는 해당 도로 horizon에서 0이었다. 동일 입력 재생 결과[^local-16] · 재생 코드[^local-17]

![적색 신호에서 측정한 정지선 여유, 속도, converter 출력](figures/comparison_20261215/red_stop.png)

## Solver와 시간

| 실행 | 측정 수 | 평균 / p50 / p95 / p99 / 최대 (ms) | 도로 반복수 p50 / p95 | 도로 NMPC 콜백 p95 (ms) |
|---|---:|---|---|---:|
| Stock 본실험, 도로 OSQP 내부 | 1094건 진단 | 0.259 / 0.237 / 0.350 / 0.459 / 1.132 | 25 / 50 | — |
| Fixed, 도로+주차 IPOPT | 1736/1736 성공 | 7.061 / 7.179 / 9.856 / 10.934 / 19.404 | 8 / 12 | 14.020 |
| Adaptive 본실험, 중단 전 도로 IPOPT | 473/473 성공 | 6.459 / 5.987 / 9.380 / 13.251 / 39.042 | 7 / 11 | 14.267 |
| Adaptive 복구, 중단 전 도로 IPOPT | 302/302 성공 | 6.385 / 6.210 / 9.527 / 11.257 / 18.698 | 9 / 11 | 14.160 |

Fixed 도로만의 p95는 9.455 ms, 주차는 9.941 ms다. Fixed 최대 사후 제약 위반은 4.19×10⁻⁹였다. 세 NMPC 기록에서 100 ms에 도달한 solve는 0건이다. 실주행 Fixed의 cold 316회·warm 1420회는 구간 구성이 다르며 p95는 각각 9.496·9.864 ms였다. Stock은 도로 횡방향 QP 내부 시간만 제공하며 주차에 solver가 없다. 주차 IPOPT 반복수, Stock 전체 solver 실패 분모 및 공통 상태 수신→액추에이터 적용 지연은 로그로 확정할 수 없다. 도메인별·warm/cold별 전체 분포[^local-18]

OSQP의 기본 입력은 볼록 QP이며 이 프로젝트의 도로·주차 NMPC는 CasADi가 표현한 비선형 문제를 IPOPT로 푼다. 두 구현의 solve 시간을 표에서 직접 속도 배수로 환산할 수 없다. [OSQP 문제 정의](https://osqp.org/docs/solver/index.html) · [CasADi 문서](https://web.casadi.org/docs/) · [IPOPT 저자 알고리즘 설명](https://optimization-online.org/2004/03/836/)

같은 IPOPT 설정의 오프라인 반복 벤치에서는 합성 직선·곡선·정지·후진 4조건 × 2가지 초기화 × 20회가 모두 수렴했다. warm 그룹 첫 cold solve를 빼면 집계 156건의 평균 4.364 ms, p95 5.659 ms, 최대 6.521 ms다. 직선·곡선·정지·후진 순으로 cold/warm p95(ms)는 5.863/4.362, 4.392/3.511, 5.528/5.377, 3.619/3.159였다. 실주행 안전 실패는 이번 두 경우 모두 solver 성공과 양립했다. 벤치 원본[^local-19]

## 과거 승인과 발표 자료

11월 2일 Stock의 주차 CTE는 0.038 m였다. 12월 12일 Fixed Actual + Adaptive Shadow는 0.089 m, Adaptive Actual은 0.071 m였다. 당시 Adaptive는 PARKED, 종단 오차 0.173 m / 0.115°, 1689/1689 solve 성공, p95 9.773 ms였다. 날짜·계측·주차 진입 자세가 달라 이 기록은 오늘의 Adaptive 주차 결측을 채울 수 없다. 동일 v2 identity에서 성공과 실패 모두 관측됐으므로 재현 가능한 Adaptive 완주가 확보될 때까지 안전 검증을 우선한다. 이전 실행 재분석[^local-20]

- [측정 궤적 영상, 12초 MP4](figures/comparison_20261215/block01_measured.mp4)에는 블록 1의 도로와 주차 실측 궤적을 구간별 경과시각에 맞춰 표시했다. Adaptive 중단 이후 주차 궤적은 비어 있다.
- [발표용 요약과 질의응답](presentation_nmpc.md)은 모델·제약·비용, 같은 NMPC core의 도로/후진 적용, α·β 조건 및 문헌 근거를 담았다.
- 세 모드 짝 비교 최소 3블록, α 단독·β 단독 분리, 속도·곡률 확장 및 대체 solver 비교는 보류다. 안전 정지와 HOLD·기어·모델·보정·가중치·stale 기준은 보호 대상이다. 정상 도로 정지 명령 처리의 수정에는 별도 범위 승인이 필요하다.

차량 속도와 도로 곡률에서 MPC 가중치를 조정한 선행 연구는 PSO-BP로 학습한 조정기를 사용했다. 이 프로젝트의 α는 참조 속도 변화·곡률·후진·cusp에서 계산하고, β는 최종 주차 목표를 실제로 포함한 horizon에서 사용한다. 이 설계 차이와 성능 개선의 실증은 별도로 평가한다. [선행 연구 원문](https://www.mdpi.com/1424-8220/23/1/412)

## 소스, 환경 및 시험 범위

네이티브 실험 시작 시 `main`은 `f89b259`였다. 기존 사용자 `.vscode/`는 추적 대상에서 제외했다. 계측·평가기·자동화 커밋은 `5f97ef8`, 중단 데이터 및 짝 통계 커밋은 `31f9439`다. 실측 시각자료와 정지선 지표는 `71be179`, Docker 구성·진단과 알고리즘 발표 설명은 `8c49db5`에 보존했다. 모든 시도에 Git HEAD를 기록했다. 본실험 3건과 독립 복구 1건의 계측기 SHA-256 및 3개 v2 해시를 기록했고 네이티브 manifest와 대조했다. Stock 파일럿의 초기 trial manifest에는 계측기·v2 해시 필드가 없다. 파일럿은 짝 통계에서 제외했다. 새 관측기와 평가기는 보호된 실행 파일 목록 밖에 있다. 도로·주차·전체의 보호 파일 해시는 아래와 같고, 12월 12일 단계 승인과 일치했다. 네이티브 해시 manifest[^local-21]

| 범위 | SHA-256 |
|---|---|
| road | `ae84f6ccba30ecc9d5d389aea742d2f948e9276b73b6113fa1836994334be1fc` |
| parking | `3b4cedc6fb71af2a51d670c774b6b0fa295bcca2968d19f1db1e1b56ab4e7bde` |
| full | `1a1c86027bf8c2dab2b791fa6982302487495a0cbd53238b9e17be548ad9d3cc` |

공통 평가기는 시간·헤더/ID·프레임·월드·차량·segment가 맞는 자료만 사용한다. Stock의 기존 로그에서 원자적 프레임을 입증할 수 없는 도로 표본은 제외했고, 새 관측기에서 Stock 도로·주차의 동일 시각 자세를 확인했다. 제어·tick 발행 권한은 기존 시스템이 유지한다. [평가기 CLI](../scripts/evaluate_controller_comparison.py) · [읽기 전용 계측기](../scripts/comparison_observer.py) · [실험 자동화](../scripts/controller_comparison_series.py) · [회귀 검사](../tests/test_controller_comparison.py)

ROS 패키지 루트 검사에서 30건 통과, 기존 `ament_flake8`·`pep257` 2건 실패, 생성 소스 copyright 검사 1건 skip을 확인했다. ROS underlay를 source할 때 TensorRT 관련 3개와 bevdet_vendor의 local_setup 파일 누락 경고가 남는다. 이 작업은 native ROS 패키지에 배포하는 코드를 변경하지 않았다. 셸 문법 검사·Python 바이트컴파일 및 새 평가기 Ruff 검사를 통과했다. 처음 sandbox에서 프로젝트와 패키지를 한꺼번에 실행한 로그에는 실패 표시 7건이 남았다. 프로세스가 SIGTERM으로 끝나 해당 실행의 개별 실패명은 확정할 수 없었다. 이후 호스트에서 프로젝트와 패키지를 각각 끝까지 재실행했다. 패키지 회귀 로그[^local-22] · 중단 로그[^local-23]

독립 검토 반영 전에는 `tests/` 전체 811건, 공통 평가기 집중 검사 14건이 통과했다. 반영 후에는 전체 814건이 통과했다. 공통 평가기 17건은 같은 ROS 틱의 시각 반올림, 각도 결측 후 정상 프레임 수집, 결측·구간 경계에서의 20 Hz 필터 단절, 속도·신호별 구분, 각 실패 실행의 복원 결과를 포함한다. 이전 전체 로그[^local-24] · 최종 전체 로그[^local-25] · 공통 평가기 테스트[^local-26]

## Docker 이식 검증

공식 Autoware 1.9.0 이미지 digest, Universe 0.52.0 소스와 로컬 변경 6개, 지도 PCD 344,193,028 B, Lincoln 보정, 두 planner 라이브러리, GPU와 전용 loopback 설정을 지정했다. 호스트 검사는 단일 소유권·지도 해시·GPU·X11·native identity에 통과했다. 컨테이너 selftest에서 RTX 4070 Laptop과 두 컨테이너 간 127.0.0.1:2000 통신을 확인했다. 패치된 파일 체크섬과 Dockerfile/Compose 정적 검사를 통과했다. [Docker 설치·검사 방법](../docker/README.md) · 호스트 점검[^local-27] · GPU·네트워크 selftest[^local-28]

공식 이미지의 `project` target 빌드를 실제 시작했고, 기본 레이어를 받던 중 중단했다(종료 코드 130). 시작 여유 공간은 10.352 GB였다. 기본 이미지 다운로드는 2.556 GB이고 레이어별 압축 해제 크기 하한 합계는 7.926 GB였다. 이를 함께 저장하면 시작 여유를 넘고 소스·컴파일·Python 런타임용 공간도 더 필요해 기존 데이터 보존을 우선했다. 디스크가 찰 때까지 진행한 결과는 아니며 공식 이미지의 빌드 성공 여부는 미검증이다. 레이어 크기 근거[^local-29] · 빌드 로그[^local-30] · 중단 영수증[^local-31]

원본 보존 확인으로 12월 12일 캠페인이 해시를 기록한 파일 7,732개의 SHA-256을 다시 계산했다. 누락·불일치 0건이었다. 이전 캠페인과 이번 캠페인의 수치는 각각의 원본 폴더에 있다. 원본 해시 대조 결과[^local-32]

같은 PC의 호스트 설치를 읽기 전용으로 연결하는 별도 경로에서는 Ubuntu 22.04 검사 이미지 자체를 빌드했다(78.7 MB). 이 경로에서 CARLA 0.9.16 RPC, Town05 로드, Lincoln 1대와 정지 속도 0.0 m/s, ROS map odometry, trajectory follower·planning validator·behavior path planner·path optimizer·주차 costmap·IMU를 확인했다. 기존 IPOPT 오프라인 24/24 성공, 컨테이너 안에서 계산한 세 v2 identity는 네이티브와 같았다. ROS 스택에는 호스트 GDAL·OpenNI·acados·BLAS 라이브러리가 필요했다. 컨테이너에서 차량을 주행시키는 전체 미션 및 다른 PC 재현성은 미검증이다. 정지 스택과 해시[^local-33] · 컨테이너 solver 시험[^local-34]

Docker 점검 중의 실패도 단계별 폴더에 보존했다.

| 시도 | 관측 및 처리 |
|---|---|
| 최초·r2 | NVIDIA CDI의 GLX 심볼릭 링크 쓰기가 읽기 전용 호스트 마운트와 충돌했다. 그다음에는 컨테이너 ldconfig가 개별 마운트된 캐시 파일을 교체할 수 없었다. 전용 라이브러리 경로와 컨테이너 캐시로 복구했다. |
| r3~r5 | 기본 시작 월드는 Town10HD_Opt다. Town05 부트스트랩 전에 기다리는 순서, 종료 시 컨테이너 이름 반환 지연, 초기 CARLA 클라이언트 연결 시간 초과를 확인했다. 월드 로드는 기존 스택이 담당하도록 하고 준비 검사마다 RPC를 다시 연결했다. |
| r6 | Town05와 odometry가 동작했지만 4개 planning/map 컴포넌트 로드가 실패했다. 단순 노드 생존만 검사한 r6의 stack PASS는 통합 인수에서 제외했다. |
| r7·r8 | Unreal 서버가 시작 중 SIGSEGV로 종료됐다. 종료 시각의 직접 원인은 확인하지 못했다. |
| r9 | 차량 구동 전 라이브러리 검사에서 `libblas.so.3`를 찾지 못했다. 네이티브 atlas 경로를 확인했다. |
| r10 | 동일 입력 바이트에서 정지 스택과 오프라인 solver가 동작했다. 시도 종료 시 SIGINT 뒤 motion planning container가 코드 −11로 종료된 것을 별도 기록했다. |
| r11 | 지도 pointcloud 및 behavior velocity planner까지 포함한 8개 기동 항목, map odometry, 실측 속도 0.0 m/s, ament 공유 라이브러리 4/4 로드, 오프라인 IPOPT 24/24와 3개 v2 해시 일치를 확인했다. 정상 SIGINT 전달 후에도 motion planning container가 −11로 종료됐다. |

| 요청한 Docker 단계 | 공식 이식용 이미지 | 같은 PC의 호스트 설치 연결 |
|---|---|---|
| GPU | CDI selftest 통과 | RTX 4070 Laptop 통과 |
| Image Build | 기본 이미지 전송 중 중단 | Ubuntu 22.04 경량 이미지 빌드 통과 |
| CARLA | 미검증 | 0.9.16 Town05 통과 |
| ROS/Autoware | 미검증 | 정지 기동 통과. 종료 시 SIGSEGV 잔존 |
| NMPC 전체 미션 | 미검증 | 미실행. 오프라인 solve만 통과 |
| 다른 PC | 미검증 | 현 PC의 설치 경로에 의존 |

r11의 종료 오류가 기록된 뒤 호스트에서 CARLA 포트와 소유 프로세스를 다시 확인했다. 잔류 소유권은 0이었다. r11 실행·종료 기록[^local-35] · 공유 라이브러리 4개 검사[^local-36] · 종료 후 호스트 점검[^local-37]

## 발표와 재개 판정

발표에서 사용할 수 있는 근거는 12월 12일의 단계별 승인, 오늘의 Stock·Fixed 완주 개별값, Adaptive 중단·안전 정지 원본, 공통 평가기의 측정 범위다. Adaptive의 재현 가능한 주차 개선과 Docker 타 PC 이식 완료를 주장할 근거는 아직 부족하다. 정상 도로 정지 시 양의 구동 명령이 전달되는 경로의 수정 범위를 승인받고, 정지선 여유·신선도·GREEN 재출발·인계에 대한 검증을 복구해야 한다. 소스가 바뀌면 해당 범위의 선행 단계부터 새로 승인받고 별도 캠페인에서 최소 3블록을 시작한다. 오늘 실패한 두 건은 기존 캠페인에 유지한다.

## 로컬 원본 경로

각주는 Main의 로컬 `results/` 아래에 별도 보관한 실행 원본을 가리킨다. [제출용 Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)에는 선별한 자료만 담았다.

[^local-1]: `results/final_comparison/final_review_20261215T0203Z/tables/individual.csv`
[^local-2]: `results/final_comparison/final_review_20261215T0203Z/tables/paired.json`
[^local-3]: `results/context_adaptive_nmpc/full_mission/20261215T014631_821532Z/strict_audit/acceptance.yaml`
[^local-4]: `results/final_comparison/review_20261215T022834Z_HoCdsc/verification.json`
[^local-5]: `results/final_comparison/review_20261215T022834Z_HoCdsc/replay.py`
[^local-6]: `results/final_comparison/review_20261215T022834Z_HoCdsc/evaluation`
[^local-7]: `results/final_comparison/review_20261215T022834Z_HoCdsc/stationary/smoke.json`
[^local-8]: `results/main_full_mission/stack_20261215T023202_123061Z/stack.log`
[^local-9]: `results/final_comparison/review_20261215T022834Z_HoCdsc/server_shutdown/result.json`
[^local-10]: `results/nmpc_active/FULL/20261215T015143_210948Z/validation.yaml`
[^local-11]: `results/main_full_mission/mission_20261215T015504_317530Z/signal/20261215T015511_181754Z/traffic_signal_validation.yaml`
[^local-12]: `results/nmpc_active/FULL/20261215T015455_136646Z/validation.yaml`
[^local-13]: `results/nmpc_active/FULL/20261215T015455_136646Z/control.csv`
[^local-14]: `results/nmpc_active/FULL/20261215T015455_136646Z/controller_ownership.yaml`
[^local-15]: `results/main_full_mission/mission_20261215T015504_317530Z/result.yaml`
[^local-16]: `results/final_comparison/final_review_20261215T0203Z/stop_replay/result.json`
[^local-17]: `results/final_comparison/final_review_20261215T0203Z/stop_replay/replay.py`
[^local-18]: `results/final_comparison/final_review_20261215T0203Z/evaluation/01-fixed-20261215T014550_951659Z/metrics.json`
[^local-19]: `results/nmpc_shadow/offline/20261215T020046_863143Z/summary.yaml`
[^local-20]: `results/final_comparison/archive_20261215T014220Z/adaptive/metrics.json`
[^local-21]: `results/docker_validation/native_receipt_20261215_final.json`
[^local-22]: `results/final_comparison/package_20261215T0201_bBx6RP/package.log`
[^local-23]: `results/final_comparison/regression_20261215T015807Z/pytest.log`
[^local-24]: `results/final_comparison/final_suite_20261215_QhLzSh/project.log`
[^local-25]: `results/final_comparison/review_20261215T022834Z_HoCdsc/project_tests.log`
[^local-26]: `results/final_comparison/review_20261215T022834Z_HoCdsc/focused_tests.log`
[^local-27]: `results/docker_validation/20261215T020052_765493Z/host_check.json`
[^local-28]: `results/docker_validation/20261215T015322Z-selftest/selftest.txt`
[^local-29]: `results/final_comparison/docker_size_20261215T014808Z.json`
[^local-30]: `results/docker_validation/20261215T020225_241771Z-project-build/build.log`
[^local-31]: `results/docker_validation/20261215T020225_241771Z-project-build/capacity_decision.json`
[^local-32]: `results/final_comparison/final_review_20261215T0203Z/archived_files.json`
[^local-33]: `results/docker_validation/20261215T0219Z-host-backed-r10/smoke.json`
[^local-34]: `results/docker_validation/20261215T0219Z-host-backed-r10/offline/20261215T021951_929629Z/summary.yaml`
[^local-35]: `results/docker_validation/20261215T0220Z-host-backed-r11/smoke.json`
[^local-36]: `results/docker_validation/20261215T0220Z-host-backed-r11/ament_component_check.txt`
[^local-37]: `results/docker_validation/20261215T022226_587238Z/host_check.json`
