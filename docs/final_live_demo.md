# 조교 요청으로 시작하는 CARLA 실시간 시연

> 발표 기본값은 HUD OFF다. 아래 HUD 검증 범위와 완주 집계는 [12월 15일 리허설](final_host_rehearsal.md) 및 [제출 자료](final_freeze_submission.md) 기준이다.

## 발표자 명령 한 장

Ubuntu 개발 PC의 그래픽 세션에서 터미널 두 개를 연다. 첫 리허설에서 HUD OFF 완주 2회와 안전 중단을 기록했다. 이후 동일 조건 반복 검증과 실패 분석은 별도 보고서에서 확인할 수 있다. [첫 리허설](final_live_rehearsal.md) · [반복 검증과 실패 원인](final_demo_stability.md)

기동 전 `free -h`, `vmstat -w 1 6`, `nvidia-smi`로 가용 메모리, 최근 swap 입출력·I/O 대기, GPU 프로세스를 확인한다. vmstat의 첫 줄은 부팅 이후 평균이다. 기동할 때 ROS 스택과 지도를 읽으며 I/O가 집중되므로 발표 전에 준비하고 READY에서 기다린다. 업데이트·인덱싱·빌드가 진행 중이면 완료 후 시작한다. [호스트 실측과 판단 근거](final_host_rehearsal.md)

**터미널 1 · 발표 전 준비**

```bash
cd ~/Programming_Project
scripts/final_demo.sh prepare
```

발표 기본값은 HUD OFF다. CARLA 창에서 실제 차량을 보고 터미널에서 신호·변속·주차 상태를 확인한다. 이 터미널은 발표가 끝날 때까지 열어 둔다. READY에서 조교 요청을 기다린다. 빌드와 회귀 테스트는 시연 전후에 따로 실행한다.

**터미널 2 · 조교가 요청했을 때**

```bash
cd ~/Programming_Project
scripts/final_demo.sh status
scripts/final_demo.sh start
```

status가 CHECKING이면 대기 중 정차 검사가 끝나 READY로 돌아온 뒤 start를 입력한다. start는 준비 상태를 다시 검사하고 네이티브 미션 프로세스가 시작된 것을 확인한 뒤 반환한다. 신호 대기와 주차 구간은 터미널 1에서 확인한다. 최종 판정은 SUCCESS, 결과의 mission=SUCCESS, parking=PARKED, cleanup_ok=true다. 최종 오차·충돌·solver·변속·명령 중첩과 증거 경로는 다음 명령에 표시된다.

```bash
scripts/final_demo.sh status
```

**중간에 멈춰야 할 때 / 다시 시연할 때**

```bash
scripts/final_demo.sh stop
scripts/final_demo.sh reset
```

stop은 현재 세션에 정리를 요청하고 완료를 확인한다. reset은 새 서버·스택과 새 증거 디렉터리로 준비하고 다시 수동 시작을 기다린다. 준비 터미널에서 Ctrl+C로도 중단할 수 있다. 정차 중 HUD 화면만 닫으려면 터미널 2에서 `scripts/final_demo.sh hud-off`를 사용한다.

## 동작과 증거

준비는 기존 중간발표 환경 설정, Epic 960×540 CARLA 서버, 깨끗한 ROS 그래프 검사, 기존 Main NMPC 스택과 현행 소스 승인을 사용한다. 정차 중 동일 시나리오 목표와 경유점으로 ADAPI 경로를 요청해 planning 출력을 검사한다. 수동 시작 시 자신의 preview UUID를 확인해 해제하고, 기존 Full Mission 실행기가 초기화·새 경로 설정·engage 및 제어권 전환을 맡는다.

개발 PC의 운영체제가 인식하는 전체 RAM은 약 15 GiB다. 960×540 HUD OFF 완주 때와 같이 시연의 CARLA·ROS 자식 프로세스에 `MALLOC_ARENA_MAX=2`를 적용한다. 최초 지도 로드 중에는 경로 서비스와 신호 bridge가 늦게 준비될 수 있어 PREPARING으로 대기하며, 초기 검사에 실패한 관측도 세션에 남는다.

`results/final_demo/<UTC 세션>/state.json`에서 상태와 실제 context/full/main 경로를 찾는다. 준비 검사 JSON, 서버·스택·HUD·미션 로그를 해당 세션에 보존한다. HUD의 HUD_FRAME은 실제 화면 갱신을 마친 카메라 프레임 번호·수신 나이·표시 FPS다.

CHECKING은 대기 중 재검사 단계다. FAILED면 error, cleanup_errors, 마지막 probe 및 해당 단계 로그를 확인한다. 승인 불일치는 기존 재승인 절차에 따른다. 다른 소유자의 서버/ROS 그래프가 이미 있거나 정리가 끝나지 않은 경우 그 소유 세션부터 확인한다. 중단된 미션은 새 세션에서 준비한다.

### 현장 복구

- 대기 중 재검사에 실패하면 실행기가 세션을 정리한다. FAILED 원인과 `cleanup_ok`를 확인하고 새 세션 준비 시간을 확보한다.
- HUD 옵션은 `prepare --hud`다. `hud-off`는 정차 상태에서 센서 해제와 READY 복귀를 확인했다. 주행 중 HUD 종료 및 HUD 포함 완주는 미검증이므로 발표는 기본 설정으로 시작한다.
- 미션 종료 대기가 120초를 넘으면 실행기는 도로 게이트와 인터페이스를 살려 둔다. 감독 프로세스가 사라지거나 `cleanup_ok=false`이면 새 스택을 띄우기 전에 해당 세션의 `state.json`에서 소유 PID를 찾는다. 미션 정지와 차량 정차, 소유권 복원 영수증을 확인한 뒤 HUD → 스택 → 복원 converter → CARLA 순으로 정리한다. 수동 종료 신호는 PID·시작 시각·명령이 해당 세션의 프로세스와 일치할 때만 보낸다. [소유 프로세스별 정리 절차](midterm_demo_recording.md)
- 발표용 실행기에 장애가 생긴 경우, 정리 완료를 확인한 새 환경에서 기존의 터미널별 Epic 서버 → NMPC 스택 → 조교 요청 후 Adaptive mission 절차를 사용할 수 있다. [터미널별 실행 및 종료](midterm_demo_recording.md) · [기존 검증](adaptive_safety_recovery.md)
