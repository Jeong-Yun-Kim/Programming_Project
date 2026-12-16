# 12월 15일 발표 실행환경 최종 점검

> 이 보고서의 실행·작업 트리·회귀 수는 12월 15일 기준이다. [동결 버전](final_freeze_submission.md)과 [두 세션의 시간 지표](studies/final_nmpc/data/timing.csv)는 별도로 확인할 수 있다.

**HUD OFF로 새 서버를 두 번 준비하고 각각 별도 터미널에서 수동 start를 요청했다. 두 세션 모두 SUCCESS/PARKED와 정리를 통과했다.** 이번 최종 점검은 2/2, 이전 8회까지 포함한 수동 출발은 10회 중 완주 5회·중단 5회다. 전체 준비 세션은 16회다. 두 번의 완주는 과거 명령 신선도 만료나 서버 기동 중 Vulkan 크래시가 해결됐음을 입증하지 않는다.

| CARLA 실측 | 101734_128023Z | 102849_873391Z |
|---|---:|---:|
| 2413 RED 최소 여유 / GREEN 재출발 | 0.892 m / 1.50 s | 0.918 m / 1.45 s |
| 도로 해제 전 안정 정지 / 실측 기어 | 1.10 s / F→R→F→R | 1.00 s / F→R→F→R |
| 최종 위치 오차 / 방향 오차 | 0.173 m / 0.081° | 0.182 m / 0.098° |
| 최소 주차 여유 / 충돌 / 명령 중첩 | 0.672 m / 0 / 0 | 0.694 m / 0 / 0 |
| 도로·주차 solve 성공 / p95 | 1,694/1,694 / 9.48 ms | 1,692/1,692 / 9.77 ms |

두 세션 모두 초기 pre-route 관측 한 번은 준비 중 FAIL을 기록했다. 이후 pre-route, 정차 preview READY, 수동 start 직전 검사, 네이티브 Full Mission이 차례로 PASS했다. 2395 GREEN 통과, 최종 안전 정지, 소유권 반환, 잔류 스택 PID 0을 확인했다. 두 세션 모두 스택 종료 시 `motion_planning_container`에서 SIGSEGV가 기록됐다. 각각 stack.log의 launch SIGINT 622/623행 뒤 737/720행에서 발생했다. 마지막 정리 후 2000번 포트 리스너가 없었고 GPU 메모리는 767 MiB였다. 첫 세션[^local-1] · 둘째 세션[^local-2] · 인수 대조[^local-3]

## 실행환경과 측정 기준

Town05, Lincoln MKZ 2020, CARLA 0.9.16 Epic 960×540, HUD OFF, 동기 0.05초와 CycloneDDS domain 42를 사용했다. 매 세션에서 CARLA를 새로 시작하고 네이티브 스택이 초기화된 뒤 정차 경로와 필수 ROS 신호를 검사했다. 조교 요청에 해당하는 별도 터미널의 start 명령은 READY를 확인한 뒤 실행했다.

시연 프로세스 외의 앱과 업데이트 서비스는 그대로 두었다. Codex 단독으로 진행하고 테스트·빌드·추가 개발 도구를 실행하지 않았다. 계측은 호스트 CPU·메모리·swap·디스크 및 PSI 1초, 프로세스군 자원 및 NVIDIA 프로세스 계측 2초, CARLA 프레임과 ROS 수신은 이벤트별로 기록했다. PSI는 자원 부족으로 태스크가 대기한 시간의 비율이다. 프로세스 RSS 합은 공유 페이지를 중복 포함하며 CPU 100%는 프로세스군에서는 논리 코어 1개에 해당한다. 호스트 CPU %는 전체 코어 기준이다. 디스크 카운터는 루트 NVMe 장치 전체 I/O다.

이전 093102 실행에서 정상 NMPC 제안과 gate 출력은 외부 관측기에서 1.013 ms 차이로 도착했다. 그 뒤 CARLA 연속 프레임의 platform 시각 간격은 272 ms, NMPC 콜백 간격은 337 ms였다. 같은 1초 구간의 swap-out 36.6 MiB, I/O 대기 13.2%가 관측됐고 router의 명령 lease 만료 로그가 NMPC의 324 ms 적용 명령 수신 만료 중단 기록보다 51.5 ms 앞섰다. 직전 solve는 8.05 ms였다. 과거 074150에서는 별도 신호 노드의 시계가 계속 진행해 수신 프로세스별로 지연 양상이 달랐다. [기존 성공·실패와 원본](final_demo_stability.md)

## 호스트에서 실제로 겹친 작업

GPU는 RTX 4070 Laptop 8,188 MiB, RAM은 14.84 GiB다. 첫 기동 전 33초 동안 가용 메모리 최솟값은 10.01 GiB, 호스트 CPU 중앙값은 4.3%, 1분 load 중앙값은 0.96이었다. swap 사용 약 2.94 GiB인 상태에서 이 구간의 swap-out은 0, swap-in은 0.93 MiB였다. 초기 GPU 표본은 846 MiB / 25%였다. 이미 점유된 swap과 지금 발생 중인 swap I/O는 구분했다.

첫 세션 도로 구간에서 CARLA는 CPU 중앙값 177%(약 1.77코어), RSS 약 2.70 GiB, 그래픽 메모리 중앙값 2,792 MiB였다. NVIDIA가 CARLA별 수치를 반환한 12개 SM 표본의 중앙값은 13%였다. 나머지 빈 표본은 계산에서 제외했다. ROS·Autoware로 식별된 프로세스군은 약 6.04코어, RSS 약 3.97 GiB였다. 브라우저는 평상시 합산 RSS 약 2.36 GiB, 도로 구간 CPU 중앙값 0.5%였지만 해당 구간 major fault가 2,549회였다. Cerium은 도로 구간 약 0.50코어와 약 1.0 GiB RSS를 사용했다. MCP·개발 도구군의 기동 전 합산 RSS는 약 1.19 GiB였다. 브라우저 탭과 개발 도구는 발표자가 줄일 수 있는 메모리 점유원이다. 특정 앱이 과거 안전 중단을 유발했다는 증거는 없다.

첫 세션에서는 별도 VS Code·cpptools·빌드·테스트 작업을 관측하지 않았다. 데스크톱 인덱서 tracker-miner가 있었고 도로 구간 CPU 중앙값은 0%였다. PackageKit와 unattended-upgrades 서비스는 떠 있었지만 기동 전 apt-daily 및 apt-daily-upgrade 작업은 inactive였다. 프로세스 이름·인수로 식별한 그룹이며 짧은 작업은 2초 표본 사이에 빠질 수 있다. 자원 기준값[^local-4] · 서비스 상태[^local-5]

첫 성공 실행의 도로 구간에서는 가용 RAM이 3.60 GiB까지 내려갔고 이전 093102 실패 실행의 같은 정의 구간에서는 최솟값이 3.70 GiB였다. 전체 가용량만으로 중단을 예측하는 임계값을 정할 수 없다. 성공 세션의 준비 단계에서 NVMe 읽기 약 8.81 GiB, swap-out 289 MiB, 순간 I/O 대기 최고 20.4%가 있었고, 정작 도로 제어 구간에서는 swap-out 2.88 MiB, I/O 대기 최고 1.6%였다. 준비·도로·사후 안전정지를 서로 다른 창으로 비교해야 한다. 093102의 13.2%는 중단 직후까지 포함한 1초 표본이다.

두 번째 시연과 겹칠 예정이던 apt-daily.timer가 실제 19:26:19 KST에 발동했다. 서비스가 activating으로 관측된 첫 표본부터 inactive를 확인할 때까지 약 130초였고 그 사이 호스트 장치 읽기 447 MiB·쓰기 623 MiB가 기록됐다. 다른 작업의 I/O도 포함된다. 타이머와 서비스를 수정하지 않고 종료 뒤 가용 RAM 약 10.1 GiB와 최근 swap-out 0을 확인한 뒤 두 번째 fresh 세션을 준비했다. 타이머 및 작업 관찰[^local-6]

## 도로 구간의 자원과 명령 경로

| 실제 도로 NMPC 발행 구간 | 첫 세션 | 둘째 세션 |
|---|---:|---:|
| CPU 중앙값 / I/O 대기 최대 | 54.4% / 1.6% | 54.3% / 1.7% |
| 가용 RAM 최저 / swap 사용 중앙값 | 3.60 / 3.24 GiB | 4.36 / 4.06 GiB |
| swap-in / swap-out 누적 | 14.38 / 2.88 MiB | 121.50 / 0.66 MiB |
| 디스크 읽기 / 쓰기 누적 | 265.2 / 34.8 MiB | 180.2 / 20.8 MiB |
| GPU 전체 사용률 / GPU 메모리 중앙값 | 35.5% / 3,714 MiB | 35.0% / 3,653 MiB |
| CARLA SM 사용률 / 그래픽 메모리 중앙값 | 13% / 2,792 MiB | 18.5% / 2,772 MiB |
| CARLA 플랫폼 프레임 / NMPC 콜백 최대 간격 | 57.1 / 105.0 ms | 60.8 / 105.4 ms |
| 외부 odom / trajectory 최대 수신 간격 | 57.7 / 329.0 ms | 58.4 / 322.3 ms |
| 외부 router 출력 / gate 출력 최대 수신 간격 | 111.8 / 129.3 ms | 119.3 / 119.4 ms |
| NMPC 제안→gate 수신 시차 중앙값 / 최대 | 0.843 / 5.50 ms | 0.758 / 5.54 ms |

명령 시차는 동일 ROS stamp가 네 단계에서 한 번씩 기록된 표본의 독립 관측기 monotonic 수신 시각 차이다. 첫 세션 550개 제안 중 540개, 둘째 550개 중 541개가 대응됐다. 다른 stamp나 중복을 보간하지 않았다. 관측기 내부에서 처리 순서가 바뀐 구간도 있어 각 단계의 DDS 전송시간이나 실제 페달 지연을 직접 뜻하지 않는다. CARLA별 SM은 수치가 있는 12/27개, 14/26개 표본에서 계산했다. 전체 미션의 1분 load 중앙값은 각각 8.14, 9.60이었다. 두 세션의 상세 계측[^local-7]

둘째 세션의 준비 중 swap-out은 1,109 MiB였지만 도로 구간에는 0.66 MiB였다. 같은 도로 구간에 브라우저에서 major fault 9,651회, Cerium에서 3,105회가 관측됐다. 두 앱을 닫았을 때의 대조 실험은 없으므로 해당 앱의 종료로 완주율이 오른다는 결론은 내릴 수 없다. 발표에서는 CPU·디스크를 쓰는 백그라운드 작업을 시작 전에 끝내고 시험·빌드를 주행과 분리하는 현재 운영 방식을 사용한다. 시스템 서비스, 스왑, 렌더링, ROS 실행기 및 제어 설정은 변경하지 않았다.

## 발표자가 사용할 절차

1. 사전에 두 터미널을 열고 `free -h`, `vmstat -w 1 6`, `nvidia-smi`로 가용 메모리와 GPU 사용 프로세스를 확인한다. vmstat는 첫 데이터 행을 건너뛰고 최근 `si/so`, `wa`, `b`를 본다. `systemctl list-timers --all apt-daily.timer apt-daily-upgrade.timer`와 실행 중인 빌드·인덱싱도 확인한다. 활발한 디스크 작업이 있으면 발표자가 해당 작업을 마치거나 조용한 구간을 기다린다.
2. 터미널 1에서 `cd ~/Programming_Project && scripts/final_demo.sh prepare`를 실행한다. CARLA → Autoware → 정차 preview 순으로 준비된다. READY는 정차 중 궤적·odom·gate 출력을 확인한 시점이며, 주행 중 신선도는 네이티브 감시기가 계속 확인한다.
3. 터미널 2에서 `cd ~/Programming_Project && scripts/final_demo.sh status`로 READY를 확인한다. 조교 요청 시 `scripts/final_demo.sh start`를 한 번 실행한다. CHECKING 중이면 정차 검사가 끝날 때까지 기다린다.
4. 필요하면 터미널 2에서 `scripts/final_demo.sh stop`을 사용한다. SUCCESS/PARKED 또는 안전 중단과 `cleanup_ok=true`를 확인한다. 새 세션은 터미널 1에서 `scripts/final_demo.sh reset`으로 준비한다. 같은 안전 중단이 반복되면 완료된 실측 기록으로 발표를 이어간다. [발표자 명령 한 장](final_live_demo.md)

## 제출 상태와 변경 범위

로컬 `main@1b7319a1cc03574fc968d07b99f6043fd17dedfe` 기준이다. 캐시된 origin/main보다 14커밋 앞서 있다. 이번 변경은 README, 발표자 가이드, 제출 안내, 이 보고서와 실행 계획, 별도 결과 디렉터리의 읽기 전용 진단·집계 스크립트다. 이전 작업 트리의 CLI·준비 검사·회귀 테스트 변경을 포함해 실행했다. 이 파일들의 해시가 직전 최종 점검값과 일치했고, 두 세션 모두 parking `3b4cedc6…`, road `01645e04…`, full `3d93ab7f…` 선행 승인으로 통과했다. 보존 목록 1,327개·추가 영수증 23개의 불일치는 0이다. 이번에는 제어 코드나 ROS 패키지 변경이 없어 회귀·빌드를 새로 실행하지 않았다. 직전 동일 코드의 저장소 회귀 결과는 930건 통과다. 해시[^local-8] · 이전 회귀[^local-9]

GitHub 전달에는 추적된 알고리즘·설정·CLI·설명과 함께 미커밋 변경, 신규 테스트, 결과 표가 있는 보고서가 필요하다. `results/`는 독립 저장소이며 소스 Git에서 제외된다. 공유 버전에는 이 문서의 집계표와 성공·실패 실행 ID를 포함하고, 필요한 선별 영수증은 별도 전달 대상으로 둔다. 개인 설정·절대 경로, IDE DB, 원시 호스트·ROS 로그, 외부 PCD, 빌드 산출물은 별도로 검토한다. 추적 파일의 PEM 개인 키 헤더와 일반적인 GitHub 토큰 패턴 검사에서 일치는 0건이었다. 이 검사는 현재 파일의 제한된 패턴만 다뤘다. 로컬 커밋·원격 push 없이 제출 범위를 점검했다. [제출 범위와 외부 의존성](final_submission.md) · 인벤토리[^local-10]

## 로컬 원본 경로

각주는 Main의 로컬 `results/` 아래에 별도 보관한 실행 원본을 가리킨다. [제출용 Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)에는 선별한 자료만 담았다.

[^local-1]: `results/final_demo/20261215T101734_128023Z/state.json`
[^local-2]: `results/final_demo/20261215T102849_873391Z/state.json`
[^local-3]: `results/final_host_check/20261215T101549Z/acceptance.json`
[^local-4]: `results/final_host_check/20261215T101549Z/first_session_report.json`
[^local-5]: `results/final_host_check/20261215T101549Z/services_before_start.txt`
[^local-6]: `results/final_host_check/20261215T101549Z/update_window.jsonl`
[^local-7]: `results/final_host_check/20261215T101549Z/report.json`
[^local-8]: `results/final_host_check/20261215T101549Z/integrity.json`
[^local-9]: `results/final_demo_stability/20261215T092112Z/final_regression.log`
[^local-10]: `results/final_host_check/20261215T101549Z/submission.json`
