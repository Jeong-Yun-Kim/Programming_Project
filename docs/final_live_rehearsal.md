# 12월 15일 최종발표 실시간 리허설

> 12월 15일 첫 리허설 기록이다. 이어진 [반복 검증](final_demo_stability.md)과 [당일 최종 집계](final_host_rehearsal.md)에 이 시행들이 포함된다.

**발표 기본안은 Ubuntu 개발 PC에서 HUD OFF로 준비하고, 조교 요청 시 수동 시작하는 방식이다.** 새 CARLA 서버에서 실제 Adaptive Full Mission이 두 번 PARKED에 도달했다. 다음 실행의 완주 여부는 현장의 신선도·제어권 검사에 달려 있다. HUD ON은 도로에서 안전 중단돼 발표 기본안에서 제외했다. [발표자 명령 한 장](final_live_demo.md)

## 완주한 실행

두 실행 모두 Lincoln MKZ 2020 / Town05 / Epic, CycloneDDS domain 42, 승인된 현행 Adaptive Actual을 사용했다. 2413번 RED 정지 후 GREEN 재출발, 2395번 GREEN 통과, 정지 후 도로 제어권 해제, F/R/F/R 세 번의 실측 변속, PARKED와 종료 정리를 확인했다.

| HUD OFF 실측 | 첫 완주 | 새 세션 재완주 |
|---|---:|---:|
| 세션 UTC (2026-12-15) | 073602_418514Z | 074709_152233Z |
| CARLA 기본 창 | 1280×720 | 960×540 |
| RED 최소 정지선 여유 / GREEN 재출발 지연 | 0.842 m / 1.50 s | 0.881 m / 1.40 s |
| 인계 전 연속 정지 / 명령 중첩 | 1.05 s / 0건 | 1.05 s / 0건 |
| 최종 주차 위치 / 방향 오차 | 0.197 m / 0.024° | 0.192 m / 0.032° |
| 주차 최소 여유 / 충돌 | 0.681 m / 0건 | 0.690 m / 0건 |
| 도로·주차 합산 solver 성공 / p95 | 1700/1700 / 10.27 ms | 1704/1704 / 10.05 ms |
| 도로 제어 주기 p95 / 놓친 주기 | 100.65 ms / 0 | 100.74 ms / 0 |

첫 완주의 strict summary[^local-1] · 재완주의 strict summary[^local-2] · 전체 실행 인덱스[^local-3]

## 전체 시도와 중단

UTC 날짜는 모두 2026-12-15다. 11개 새 세션 중 수동 미션을 시작한 세션은 6개다. 2개는 완주했고 4개는 안전 중단했다. 아래 표에는 출발 이전 준비 실패와 정차 종료 시험도 포함했다. 실행 중 표시 설정과 자식 프로세스 할당기 설정을 조정했으므로 이 횟수로 성공률을 추정하기 어렵다.

| 세션 (UTC 시각) | 운영 결과 |
|---|---|
| 072014_664905Z, 072745_861494Z | 초기 통합·정차 진단. 검사기 CLI가 두 준비 단계를 아직 지원하지 않아 미션 시작 전 종료. 단계 인터페이스를 맞춘 뒤 재검증. |
| 072907_269690Z | HUD OFF. 정차 READY 재검사·수동 시작 통과. 도로 명령 나이 0.150000002 s가 0.150 s 한계를 넘어 게이트 정지. 144/144 solve 성공. 같은 PC에서 독립 리뷰 담당자가 전체 회귀 테스트를 동시에 실행했다. |
| 073252_933742Z | HUD OFF. 미션 프로세스를 시작했으나 출발 전 신호 검증기가 Bridge readiness lost로 중단. 도로 solve 0회. |
| 073602_418514Z | HUD OFF. SUCCESS / PARKED. |
| 074150_365637Z | HUD OFF. 두 신호 통과 후 적용 명령 나이 0.428 s로 0.3 s 기준 초과. 510/510 solve 성공, 안전 중단. |
| 074613_057784Z | CARLA 서버 PID 356421의 Vulkan SIGSEGV. 스택·미션 시작 전 종료. |
| 074709_152233Z | HUD OFF. SUCCESS / PARKED. |
| 075322_435230Z | HUD 요청 세션. CARLA 서버 PID 364369의 같은 Vulkan SIGSEGV. HUD 시작 전 종료. |
| 075445_164029Z | HUD ON. 2413번 GREEN 재출발 후 적용 명령 나이 0.402 s로 안전 중단. 333/333 solve 성공. |
| 075850_946042Z | 정차 HUD 검증. HUD만 종료한 뒤 같은 preview UUID에서 planning·정차·소유권 재검사 PASS. 발표자 stop으로 종료. |

네이티브 미션을 시작한 6개 모두 도로 충돌 0, safe_stop=true였다. 모든 세션에서 소유 프로세스 정리 검사가 통과했다. 스택을 시작한 9개 세션에서 shutdown 중 motion_planning_container의 SIGSEGV가 각각 기록됐다. 정상적인 종료 코드와 잔류 자원 회수 여부는 별도 항목으로 확인했다.

독립 리뷰에서 072907 주행과 전체 회귀 실행이 겹쳤다고 보고했다. 부하가 실패를 일으켰는지는 확인하지 못했다. 해당 시도는 전체 운영 이력에 포함하며 단독 실행의 성능 비교에는 사용하지 않는다. 동시 테스트가 알려진 이 한 건을 제외해도 수동 미션은 5회로, 완주 2회와 안전 중단 3회다. 출발 전 bridge 중단도 이 분모에 포함한다.

두 완주 세션의 스택 로그에서도 launch의 종료 요청이 SIGSEGV보다 먼저다. 첫 완주는 로그 630행에서 SIGINT, 728행에서 컨테이너 종료 코드 −11을 기록했고, 재완주는 각각 639행과 738행이었다. 두 UE4 시작 크래시는 위 표의 서버 PID와 진단 디렉터리의 PID가 일치했다. 첫 완주 스택 로그[^local-4] · 재완주 스택 로그[^local-5]

두 적용 명령 중단 직전 독립 관측기의 odometry 최대 수신 간격도 각각 0.366 s, 0.377 s였다. 두 HUD 조건에 공통된 수신 지연이 있었다. 호스트에서 bridge 중단 구간과 겹쳐 swap-out 및 44%의 I/O 대기를 관측했으나, 해당 지연의 단일 원인을 특정하지 못했다. 서버 시작 중의 두 SIGSEGV는 UE4 진단에서 같은 FVulkanSurface::EvictSurface 호출 위치를 확인했다. 신선도 중단 수치[^local-6] · 서버 크래시 진단 지문[^local-7]

## HUD와 조작 검증

- 준비 단계는 경로 설정 전 정차 검사 후 미션 경로를 preview로 요청한다. READY는 실제 갱신된 궤적, 해당 UUID, 해제된 engage, 정지 속도, 준비된 소유권 및 선행 승인으로 판정한다. 별도 start가 자체 UUID를 확인해 preview를 해제하고 기존 미션이 새 경로와 제어권을 확보한다. 준비 중 start와 실행 중 중복 start는 각각 종료 코드 2로 거부됐다.
- HUD ON 미션의 시작 이후 마지막 표시까지 카메라 heartbeat 76개가 진행했고 연속 중복·역행은 0건이었다. 그중 ROAD/SIGNAL이며 Controller가 Context-Adaptive NMPC인 35개에서 표시 FPS 중앙값은 19.92, 카메라 수신 나이 최댓값은 0.101 s였다. heartbeat는 약 1초 간격으로 표본화한다. HUD ON 도로 solver p95는 중단 전 9.36 ms, HUD OFF 완주 도로 p95는 9.86 / 9.19 ms였다. 노출 구간과 실행 조건이 달라 HUD의 지연 효과는 확정할 수 없다.
- 정차 시험의 HUD 노드는 제어 토픽을 발행하지 않았고 카메라·충돌 센서는 ego에 붙었다. hud-off 전후 같은 경로에서 실제 궤적 FRESH와 ego 0 m/s를 확인했다. 종료 후 HUD 노드·프로세스·소유 센서는 모두 0이었다. 움직이는 차량에서 HUD를 닫은 뒤의 연속 solve와 PARKED, HUD ON 전체 완주는 미검증이다. 종료 전 검사[^local-8] · 종료 후 검사[^local-9]
- 최종 기본 창과 할당기 설정은 두 번째 HUD OFF 완주 조건이다. UE4 시작이 실패하거나 도로 안전 검사가 정지시키면 FAILED를 표시하고 증거를 남긴다. 현장에서는 종료 정리 확인 후 새 세션을 준비한다. 주행 중 보호 조건을 변경하는 복구는 사용하지 않는다.

## 승인 및 배포

검증 시작 HEAD는 e825a66이다. 발표 실행 파일별 SHA-256은 각 state.json에 있다. parking 3b4cedc6…, road 01645e04…, full 3d93ab7f…로 보호 소스 해시 3개가 전후 일치했다. 이전 보존 목록 1,327항목과 추가 영수증 23항목을 재해시해 각 목록에서 불일치 0건을 확인했다. 소스 저장소와 원본 증거 저장소를 따로 제출하는 방법은 제출 문서에 있다. 소스 해시[^local-10] · 이전 증거 대조[^local-11] · [제출 범위](final_submission.md)

`project_support`의 colcon symlink build와 저장소 tests/ 회귀 924건이 통과했다. 별도 ROS 패키지 test/는 30건 통과, 1건 skip, 기존 flake8·pep257 검사 2건 실패였다. 패키지 flake8 보고는 이번 425항목, 이전 안전 복구 기록 426항목이다. 네이티브 Autoware setup 시 옵션 TensorRT/BEVDet 네 패키지의 local_setup 경로 경고도 남는다. 빌드[^local-12] · 전체 회귀[^local-13] · 별도 패키지 검사[^local-14]

## 로컬 원본 경로

각주는 Main의 로컬 `results/` 아래에 별도 보관한 실행 원본을 가리킨다. [제출용 Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)에는 선별한 자료만 담았다.

[^local-1]: `results/context_adaptive_nmpc/full_mission/20261215T073727_648075Z/summary.yaml`
[^local-2]: `results/context_adaptive_nmpc/full_mission/20261215T074856_029502Z/summary.yaml`
[^local-3]: `results/final_demo/rehearsal_20261215T071231_400944Z/sessions.json`
[^local-4]: `results/main_full_mission/stack_20261215T073622_749483Z/stack.log`
[^local-5]: `results/main_full_mission/stack_20261215T074733_393489Z/stack.log`
[^local-6]: `results/final_demo/rehearsal_20261215T071231_400944Z/freshness_failures.json`
[^local-7]: `results/final_demo/rehearsal_20261215T071231_400944Z/ue_renderer_crashes.json`
[^local-8]: `results/final_demo/20261215T075850_946042Z/check-ready-20261215T080011_762143Z.json`
[^local-9]: `results/final_demo/20261215T075850_946042Z/check-ready-20261215T080036_072899Z.json`
[^local-10]: `results/final_demo/rehearsal_20261215T071231_400944Z/final_identities.json`
[^local-11]: `results/final_demo/rehearsal_20261215T071231_400944Z/preservation.json`
[^local-12]: `results/final_demo/rehearsal_20261215T071231_400944Z/build.log`
[^local-13]: `results/final_demo/rehearsal_20261215T071231_400944Z/final_regression.log`
[^local-14]: `results/final_demo/rehearsal_20261215T071231_400944Z/package_checks.log`
