# 최종발표 주행 신선도 조사 및 HUD OFF 반복 검증

> 12월 15일 중간 집계다. 수동 출발 10회까지 합친 결과는 [당일 최종 점검](final_host_rehearsal.md)에서 확인한다.

## 기존 수동 시작 6회

12월 15일 첫 리허설의 전체 11개 세션 가운데 수동 시작은 6회였다. 두 회는 주차를 완료했고 아래 네 회는 중단됐다. 나머지 다섯 세션은 준비 검사 CLI 버전 불일치 2회, Unreal 서버 기동 중 SIGSEGV 2회, 정차 상태에서 HUD를 닫고 종료한 시험 1회였다. 세션 11개 원장[^local-1]

| 시작 세션 UTC | 단계와 중단 기록 | 당시 관측값 |
|---|---|---|
| 072907 | 2413 RED 접근 중 router가 NMPC 제안 명령 거부 | 4.718 m/s. 같은 ROS stamp 113.750001695 s로 두 제안이 관측됐다. router의 거부 시각은 113.900001697 s, age는 0.150000002 s였다. 직전 주기 간격은 149 ms. 도로 solve 144/144 성공, p95 10.91 ms. 동시에 저장소 회귀가 실행됐다. |
| 073252 | 신호 설정 확인 후 새 경로 대기 중 bridge 준비 상실 | engage 전, 도로 solve 0회. 신호 검증기의 마지막 두 로그 시각은 1797320078.268과 1797320082.868이었다. 확인 조건은 ready 값과 3초 수신 신선도다. 해당 시각 bridge의 원본 status 패킷은 없다. 같은 3초 호스트 표본에 I/O 대기 44%, swap-out 28,979 KiB/s가 기록됐다. |
| 074150 | HUD OFF, 두 신호 통과 후 도로 주행 중 적용 명령 수신 만료 | 3.617 m/s. 직전 solve 5.87 ms, 도로 전체 510/510, p95 9.56 ms. 다음 주기 간격 340 ms, applied age 88 → 428 ms, 상태 age 25 → 365 ms, 궤적 age 88 → 428 ms. 중단 행의 solve·발행은 각각 0회였다. |
| 075445 | HUD ON, 2413 GREEN 재출발 후 도로 주행 중 같은 조건 | 8.031 m/s. 직전 solve 3.97 ms, 도로 전체 333/333, p95 9.36 ms. 주기 간격 317 ms, applied age 85 → 402 ms, 상태 age 11 → 329 ms, 궤적 age 136 → 454 ms. 중단 행에서 새 명령 발행은 없었다. |

위 네 실행 모두 네이티브 도로 안전정지와 도로 충돌 0을 기록했다. 11개 세션 모두 소유 프로세스 정리가 통과했다. 스택이 뜬 9개 세션에서는 shutdown을 요청한 **뒤에** motion planning 컨테이너가 SIGSEGV로 종료됐다. 주행 중단과 스택 반환은 각자 판정한다. [기존 리허설](final_live_rehearsal.md) · 실패 전후 주기·명령·CARLA 표본[^local-2]

### 428 ms의 의미

074150에서 NMPC가 본 마지막 gate 출력 ROS stamp는 120.800001800 s였다. NMPC는 ROS 시각 120.900001801 s에 그 입력으로 풀었고, 독립 관측기는 monotonic 22614.282557 s에 같은 ROS 시각의 제안을 받았다. 다음 제어 콜백은 monotonic 22614.614088 s에 진입했다. 노드가 마지막 적용 명령을 받은 시각은 두 행 모두 22614.185891 s였다. 0.428197 s는 그 수신 이후의 나이다. 이 다음 콜백은 적용 명령 검사에서 중단됐다. 이 실행에서 성공한 solve 중 최댓값은 13.23 ms였다.

같은 구간에 독립 신호 검증기는 monotonic 22614.532938 s에 이미 ROS 121.150001805 s를 읽었다. NMPC가 22614.614088 s에도 본 ROS 시각은 120.900001801 s였다. 따라서 그 340 ms 전부 동안 시뮬레이션 전체가 멈췄다는 설명은 기록과 맞지 않는다. 인계 관측기의 odometry 수신 간격은 366 ms였지만 인접 원본 stamp 차이는 한 틱(50 ms)이었다. 반면 같은 ±1초 구간 신호 검증기의 최대 odometry 간격은 117 ms였다. HUD ON 사례에서는 각각 377 ms, 279 ms였고 신호 타이머 한 번이 약 291 ms 걸렸다.

072907에서도 독립 인계 관측기의 최대 odometry 간격은 191 ms였고 신호 검증기는 55 ms였다. 073252에서는 각각 589 ms와 1,122 ms였다. CARLA 동기 스텝은 50 ms이고 기존 Main의 frame은 약 5 Hz로 솎아 기록됐다. 074150의 frame 5984→5988, 075445의 7137→7147은 저장된 표본 번호 차이다. 073252는 해당 창에 도로 telemetry 표본이 없다. 기존 자료에서 매 물리 프레임의 벽시계 간격이나 모든 trajectory 콜백의 정확한 도착 간격은 복원할 수 없다.

도로 노드는 steady clock 타이머와 입력 구독을 단일 스레드 executor에서 처리한다. Autoware vehicle_cmd_gate는 AUTO 입력 콜백에서 필터와 정지 조건을 검사한 뒤 control_cmd를 발행한다. NMPC가 기록하는 applied 나이는 그 출력을 자신의 구독 콜백에서 마지막으로 처리한 뒤 지난 시간이다. CARLA 페달이 바뀌는 데 걸린 시간이 아니다. 위 자료로 확인된 현상은 소비자별 시계·입력 처리 지연이다. 기존 로그에는 커널 runnable 지연, DDS enqueue/dequeue, 모든 gate 입출력의 송수신 시각 또는 두 stale 사건과 동기화된 GPU 사용률이 없다. executor의 어느 작업, 메모리 압박, 렌더링 중 무엇이 최초 지연을 일으켰는지는 미확정이다. ROS stamp는 호스트 monotonic 시각과 분리해 읽어야 한다. [도로 콜백](../ros2_ws/src/project_support/project_support/nmpc_active_node.py) · [실행기](../scripts/run_nmpc_active.py) · 호스트 표본[^local-3]

### 발표 실행 변경

정차 preview와 출발 직전 검사에서 vehicle_cmd_gate가 출력한 유한한 종·횡 명령을 두 번 이상 수신하고, 마지막 수신 나이가 도로의 0.300초 기준 이내인지 확인한다. 이때 차량은 disengaged다. 향후 주행 중의 전달 지연은 네이티브 검사가 계속 판정한다. 시연 감독기와 저장소 pytest는 같은 파일 잠금을 사용해 동시 실행을 막는다. 이미 시작한 외부 빌드나 다른 프로그램의 부하는 운영자가 따로 관리해야 한다. 적용 명령 만료 시 감독기는 관측된 수신 나이와 직전 solve 시간을 남긴다. [준비 검사](../scripts/final_demo_readiness.py) · [발표 감독기](../scripts/final_demo.py)

수동 출발 전 두 터미널을 같은 개발 PC에서 연다. 터미널 1에서 `cd ~/Programming_Project && scripts/final_demo.sh prepare`를 실행하고 READY를 기다린다. 터미널 2에서 `cd ~/Programming_Project && scripts/final_demo.sh status`를 확인한 다음, 조교 요청 시 `scripts/final_demo.sh start`를 한 번 실행한다. CHECKING은 정차 재검사 중이다. 정지가 필요하면 터미널 2에서 `scripts/final_demo.sh stop`을 사용한다. 세션의 종료 판정과 `cleanup_ok=true`를 확인하고, 다음 준비는 터미널 1에서 `scripts/final_demo.sh reset`으로 실행한다. [운영 명령 및 정리 실패 시 절차](final_live_demo.md)

## 새 HUD OFF 리허설 결과

모두 Town05, Lincoln MKZ 2020, CARLA 0.9.16 Epic 960×540, CycloneDDS domain 42, 현행 Adaptive Actual로 준비했다. 회귀를 마친 뒤 새 서버를 띄웠다. 준비가 완료된 두 세션에는 같은 읽기 전용 관측기를 연결하고, 터미널을 분리해 각각 READY에서 한 번씩 출발했다.

| 세션 UTC | 수동 시작 | 최초 결과 | 네이티브 검증 및 종료 |
|---|---|---|---|
| 092422_207263Z | 없음 | 서버 기동 중 SIGSEGV | PID 426976. UE4의 Vulkan EvictSurface 예외 주소와 진단 파일 SHA-256이 앞선 두 기동 실패와 일치했다. 스택 기동 전 종료, 정리 통과. 진단[^local-4] |
| 092459_983423Z | READY → start | SUCCESS / PARKED | RED 최소 여유 0.837 m, 정지 2.00 s, GREEN 재출발 1.35 s, 2395 GREEN 통과. 도로 제어권 해제 전 정지 1.05 s, 해제 속도 −0.00014 m/s. F/R/F/R 실측, 명령 중첩·충돌 0. 최종 0.181 m / 0.011°, 최소 여유 0.688 m. solve 1,696/1,696, p95 9.54 ms. 정리 통과. 성공 세션[^local-5] |
| 093102_213594Z | READY → start | 도로에서 STALE_APPLIED_COMMAND | 두 신호를 지난 뒤, 주차 인계 전 3.960 m/s. 도로 solve 499/499, p95 9.83 ms, 최대 17.30 ms. router가 먼저 정지를 요청했고 NMPC도 적용 명령 수신 나이 0.323741 s에서 중단. 도로 충돌 0, 정리 통과. 실패 세션[^local-6] · 최초 실패 행을 표시한 status[^local-7] |

새 세션 3회 중 수동 출발 2회, 완주 1회, 도로 안전 중단 1회다. 앞선 리허설까지 포함하면 전체 세션 14회, 수동 출발 8회 중 완주 3회와 중단 5회다. HUD OFF만 집계하면 수동 시작 7회 중 완주 3회다. 시간대와 시험 조건이 다른 소표본이다. 변경 후 3회 연속 완주는 달성하지 못했다. 두 번째 수동 출발에서 이전 HUD OFF 중단이 재현됐다. 후속 reset은 자동 승인 검토에서 반복 실패 시 진단을 우선한다는 사용자 조건을 근거로 거부됐고, 새 세션은 생성되지 않았다. 전체 신규 원장[^local-8]

두 새 미션 모두 실패·성공 판정 후 모든 소유 프로세스가 반환됐다. 두 스택 모두 launch의 SIGINT **이후** motion planning 컨테이너에서 exit −11을 기록했다. 이는 종료 단계에 남은 결함이다. 마지막 안전 정리 뒤 호스트 TCP 2000에 리스너가 없었다. 포트 확인[^local-9]

### 새 실패의 시간 순서

| 호스트 monotonic (초) | 관측된 사건 |
|---:|---|
| 29165.292506 | NMPC 주기 시작. solve 8.047 ms, 콜백 전체 11.942 ms. |
| 29165.304614 → .305291 → .305627 → .305703 | 독립 관측기가 ROS stamp 119.650001782 s인 NMPC 제안, router 전달, gate 출력, converter 출력을 차례로 수신했다. 제안과 gate 출력의 **관측** 차이 1.013 ms. |
| 29165.305938 | NMPC의 마지막 gate 출력 **구독 콜백** 수신 시각. 다음 행의 진입 시각에서 기록된 age를 뺀 값이다. |
| 약 29165.573 | 다른 관측기는 새 gate 및 converter 출력을 수신했다. 이 출력은 시스템 시각 계열 stamp를 사용한다. 실패 직전의 정상 주행 제안과 연결하지 않았다. |
| 29165.629680 | 다음 NMPC 주기 시작. 간격 337.174 ms, 적용 명령 나이 323.741 ms. 상태 나이 271 ms, 참조 나이 309 ms. 새 solve·제안 발행 전 안전 정지했다. |

독립 관측기에서 CARLA 6429→6430의 수신 간격은 311 ms였고, 다음 프레임은 약 8 ms 뒤에 도착했다. CARLA가 기록한 platform timestamp로는 6430→6431 사이가 272 ms였다. 이 구간의 프레임 번호는 연속이다. 외부 /clock의 관측 공백은 268 ms, odometry는 319 ms 수준이었고 trajectory 수신은 그 사이에도 이어졌다. 같은 1초 호스트 표본에 약 36.6 MiB의 swap-out과 13.2% I/O 대기가 기록됐다. 인접한 2초 GPU 표본은 사용률 34–40%, 메모리 약 3.7 GiB였다. 이 계측의 해상도로 수백 ms의 GPU·스케줄링 원인을 하나로 특정할 수 없다. 명령을 새로 계산하는 시간을 줄여도 이미 발생한 입력 콜백 공백은 해소되지 않는다. 다음 원인 분리에 필요한 자료는 동일 monotonic 기준의 Linux 스케줄 지연·major fault와 DDS 큐 도착 시각이다. 수신 시계열[^local-10] · CARLA 프레임[^local-11] · 호스트[^local-12] · GPU[^local-13]

### 독립 검토 후 확인한 정지 순서

Claude의 검토를 바탕으로 Codex가 같은 호스트의 router 오류 로그와 NMPC 소유권 기록의 `ABORT.wall_time`을 대조했다. router는 마지막 주행 명령이 0.25초 넘게 갱신되지 않으면 정지를 요청한다. NMPC는 마지막 gate 출력 수신 나이가 0.30초를 넘으면 새 solve 전에 중단한다. 아래 시간 차이는 두 소프트웨어 기록 사이의 차이다. 페달 적용 시각은 별도 계측값이다.

| 세션 UTC | 두 로그에서 확인된 순서 |
|---|---|
| 074150 · HUD OFF | router의 `COMMAND_LEASE_EXPIRED` 기록이 NMPC의 `STALE_APPLIED_COMMAND` 중단 기록보다 **45.4 ms 먼저**였다. router 로그[^local-14] · NMPC 소유권 기록[^local-15] |
| 093102 · HUD OFF | 같은 순서였고 차이는 **51.5 ms**였다. 이 실행에서 두 감시 경로가 모두 작동했다. router 로그[^local-16] · NMPC 소유권 기록[^local-17] |
| 075445 · HUD ON | NMPC의 중단 기록이 router의 만료 로그보다 **5.1 ms 먼저**였다. 이 차이만으로 물리 제동의 선후는 정할 수 없다. router 로그[^local-18] · NMPC 소유권 기록[^local-19] |

세 중단 모두 `control.csv`의 실패 행에 `missed_cycles=2`가 있다. `summary.yaml`의 주기 통계는 발행한 행만 집계하므로 거기에는 0으로 남는다. 074150은 별도 신호 노드에서 시뮬레이션 시각이 계속 진행됐고, 093102에서는 CARLA 자체의 프레임 시각 간격도 길어졌다. 두 실행에서 같은 소프트웨어 중단 조건에 도달했지만 지연을 유발한 자원이나 스레드는 아직 특정되지 않았다. [집계 코드](../ros2_ws/src/project_support/project_support/nmpc_active_node.py#L391)

비교용으로 새 완주 세션의 실제 도로 NMPC 제어 구간에서 독립 관측된 프레임 최대 간격은 60 ms(번호 누락 0), odometry 65 ms, NMPC 제안 112 ms, gate 출력 114 ms였다. 이 수치는 각 수신 스트림의 인접 관측 간격이다. 각 구간의 표본 수와 p95는 원장에 있다. 계측 원장[^local-8]

### 발표 당일 판정

HUD OFF, fresh prepare, 정차 READY와 수동 start가 가능한 것은 실제로 확인했다. 정차 검사는 이후 호스트나 메시지 처리 지연을 보장하지 않는다. 발표 당일 안전 중단이 뜨면 화면의 최초 실패 단계와 정리 결과를 보여주고, 이번 완주 세션의 신호·변속·최종 주차 영수증으로 설명을 이어간다. 동일 중단을 성공할 때까지 재시도하지 않는다.

## 코드·시험·출처

| 변경 파일 | 동작 |
|---|---|
| `scripts/final_demo.py`, `tests/conftest.py` | 발표 세션과 저장소 pytest가 같은 checkout에서 겹치지 않게 한다. 실패한 도로 주기와 직전 solve를 찾아 오류 메시지에 넣는다. 상태 조회는 최초 도로 중단 단계와 종료 시 마지막으로 보고된 단계를 각각 표시한다. |
| `scripts/final_demo_readiness.py` | 정차 미리보기에서 실제 gate 출력 구독과 유한값·수신 나이를 확인한다. |
| `tests/test_final_demo.py`, `tests/test_final_demo_readiness.py` | 동시 실행, gate 수신 없음·만료·비유한 명령, stale 오류 표시, 종료 중 phase 오표시의 회귀를 검사한다. |
| `docs/final_live_demo.md`, `docs/final_demo_stability.md`, `docs/exec-plans/active/final_demo_stability.md` | 발표자 명령, 실측 보고서, 미달 인수 조건을 연결한다. |

기준과 최종 Git HEAD는 `main@1b7319a1cc03574fc968d07b99f6043fd17dedfe`이고 이번 변경은 작업 트리에 있다. 발표 감독기 SHA-256은 실주행 당시 `fbbe6bb8…`, 최초 실패 단계 표시 보강 후 `08e9053a…`다. 준비 검사 SHA-256은 두 시점 모두 `d52e06f5…`다. 최종 상태 표시는 실제 실패 세션 파일을 읽어 종료 코드 2, ROAD_DRIVING 및 마지막 PARKING_FAILED 표시를 검증했다. 이 표시 보강 이후 추가 주행은 없었다. 파일별 전체 해시[^local-20]

기존 전체 tests/ 924건 통과 기록에 이어 이번 수정 전 집중 테스트 77건, 시연 전 집중 82건·전체 929건, 마지막 표시 보강 후 집중 83건·전체 930건이 통과했다. Python 구문 검사, shell 구문 검사, git diff 공백 검사도 통과했다. 시연과 같은 시간에 테스트를 돌리지 않았다. ROS 패키지 수정은 없었다. 기존 별도 패키지 검사 결과는 30 통과·1 skip·lint 2 실패였고 이번에 다시 집계하지 않았다. 네이티브 환경 로딩 시 기존 TensorRT/BEVDet 4개 선택 패키지 setup 경로 경고가 남는다. 시연 전 회귀[^local-21] · 최종 회귀[^local-22]

현행 source identity는 parking `3b4cedc6…`, road `01645e04…`, full `3d93ab7f…`로 기존 승인과 일치했다. 네이티브 실행기가 같은 선행 증명을 검사했고, 이전 증거 목록 1,327개 및 추가 영수증 목록 23개의 해시 불일치는 각각 0건이었다. 보존 확인[^local-23]

## 로컬 원본 경로

각주는 Main의 로컬 `results/` 아래에 별도 보관한 실행 원본을 가리킨다. [제출용 Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)에는 선별한 자료만 담았다.

[^local-1]: `results/final_demo/rehearsal_20261215T071231_400944Z/sessions.json`
[^local-2]: `results/final_demo_stability/20261215T092112Z/historical_intervals.json`
[^local-3]: `results/final_demo/rehearsal_20261215T071231_400944Z/fresh-retry-host-vmstat.txt`
[^local-4]: `results/final_demo_stability/20261215T092112Z/startup_diagnostic.txt`
[^local-5]: `results/final_demo/20261215T092459_983423Z/state.json`
[^local-6]: `results/final_demo/20261215T093102_213594Z/state.json`
[^local-7]: `results/final_demo_stability/20261215T092112Z/failed_status.txt`
[^local-8]: `results/final_demo_stability/20261215T092112Z/ledger.json`
[^local-9]: `results/final_demo_stability/20261215T092112Z/post_port.txt`
[^local-10]: `results/final_demo_stability/20261215T092112Z/20261215T093102_213594Z/ros.csv`
[^local-11]: `results/final_demo_stability/20261215T092112Z/20261215T093102_213594Z/frames.csv`
[^local-12]: `results/final_demo_stability/20261215T092112Z/20261215T093102_213594Z/host.csv`
[^local-13]: `results/final_demo_stability/20261215T092112Z/20261215T093102_213594Z/gpu.csv`
[^local-14]: `results/main_full_mission/stack_20261215T074210_273048Z/stack.log#L330`
[^local-15]: `results/nmpc_active/FULL/20261215T074312_680066Z/controller_ownership.yaml`
[^local-16]: `results/main_full_mission/stack_20261215T093123_553818Z/stack.log#L328`
[^local-17]: `results/nmpc_active/FULL/20261215T093225_294026Z/controller_ownership.yaml`
[^local-18]: `results/main_full_mission/stack_20261215T075508_246024Z/stack.log#L321`
[^local-19]: `results/nmpc_active/FULL/20261215T075636_508630Z/controller_ownership.yaml`
[^local-20]: `results/final_demo_stability/20261215T092112Z/final_checkout_files.json`
[^local-21]: `results/final_demo_stability/20261215T092112Z/regression.log`
[^local-22]: `results/final_demo_stability/20261215T092112Z/final_regression.log`
[^local-23]: `results/final_demo_stability/20261215T092112Z/preservation.json`
