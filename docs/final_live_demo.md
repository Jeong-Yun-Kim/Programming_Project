# 조교 요청으로 시작하는 CARLA 실시간 시연

## 발표자 명령 한 장

Ubuntu 개발 PC의 그래픽 세션에서 터미널 두 개를 연다. HUD OFF로 실제 완주 2회와 안전 중단 이력을 확인했다. [리허설 결과와 한계](final_live_rehearsal.md)

**터미널 1 · 발표 전 준비**

```bash
cd ~/Programming_Project
scripts/final_demo.sh prepare
```

발표 기본값은 HUD OFF다. CARLA 창에서 실제 차량을 보고 터미널에서 신호·변속·주차 상태를 확인한다. 이 터미널은 발표가 끝날 때까지 열어 둔다. READY에서 조교 요청을 기다린다.

**터미널 2 · 조교가 요청했을 때**

```bash
cd ~/Programming_Project
scripts/final_demo.sh status
scripts/final_demo.sh start
```

start는 준비 상태를 다시 검사하고 네이티브 미션 프로세스가 시작된 것을 확인한 뒤 반환한다. 신호 대기와 주차 구간은 터미널 1에서 확인한다. 최종 판정은 SUCCESS, 결과의 mission=SUCCESS, parking=PARKED, cleanup_ok=true다. 최종 오차·충돌·solver·변속·명령 중첩과 증거 경로는 다음 명령에 표시된다.

```bash
scripts/final_demo.sh status
```

**중간에 멈춰야 할 때 / 다시 시연할 때**

```bash
scripts/final_demo.sh stop
scripts/final_demo.sh reset
```

stop은 현재 세션에 정리를 요청하고 완료를 확인한다. reset은 새 서버·스택과 새 증거 디렉터리로 준비하고 다시 수동 시작을 기다린다. 준비 터미널에서 Ctrl+C로도 중단할 수 있다. 화면만 닫으려면 터미널 2에서 `scripts/final_demo.sh hud-off`를 사용한다.

## 동작과 증거

준비는 기존 중간발표 환경 설정, Epic 960×540 CARLA 서버, 깨끗한 ROS 그래프 검사, 기존 Main NMPC 스택과 현행 소스 승인을 사용한다. 정차 중 동일 시나리오 목표와 경유점으로 ADAPI 경로를 요청해 planning 출력을 검사한다. 수동 시작 시 자신의 preview UUID를 확인해 해제하고, 기존 Full Mission 실행기가 초기화·새 경로 설정·engage 및 제어권 전환을 맡는다.

개발 PC의 운영체제가 인식하는 전체 RAM은 약 15 GiB다. 960×540 HUD OFF 완주 때와 같이 시연의 CARLA·ROS 자식 프로세스에 `MALLOC_ARENA_MAX=2`를 적용한다. 발표 중에는 빌드와 회귀 테스트를 따로 실행할 필요가 없다. 최초 지도 로드 중에는 경로 서비스와 신호 bridge가 늦게 준비될 수 있어 PREPARING으로 대기하며, 초기 검사에 실패한 관측도 세션에 남는다.

`results/final_demo/<UTC 세션>/state.json`에서 상태와 실제 context/full/main 경로를 찾는다. 준비 검사 JSON, 서버·스택·HUD·미션 로그를 해당 세션에 보존한다. HUD의 HUD_FRAME은 실제 화면 갱신을 마친 카메라 프레임 번호·수신 나이·표시 FPS다.

CHECKING은 대기 중 재검사 단계다. FAILED면 error, cleanup_errors, 마지막 probe 및 해당 단계 로그를 확인한다. 승인 불일치는 기존 재승인 절차에 따른다. 다른 소유자의 서버/ROS 그래프가 이미 있거나 정리가 끝나지 않은 경우 그 소유 세션부터 확인한다. 중단된 미션은 새 세션에서 준비한다.

### 현장 복구

HUD 옵션은 `prepare --hud`다. HUD 포함 완주는 추가 검증이 필요하다. HUD만 문제가 생기면 현재 미션에서 `hud-off`를 사용한다. 다음 세션은 `reset`으로 HUD 없이 준비할 수 있다. 시작 전 제어권·신선도·승인 검사에서 실패하면 해당 오류를 먼저 해결한다. 발표용 실행기 자체에 장애가 생긴 경우, 정리 완료를 확인한 새 환경에서 기존의 터미널별 Epic 서버 → NMPC 스택 → 조교 요청 후 Adaptive mission 절차를 사용할 수 있다. 이 경로의 마지막 완주와 적용 범위는 12월 15일 안전 복구 기록에 있다. [터미널별 실행 및 종료](midterm_demo_recording.md) · [기존 검증](adaptive_safety_recovery.md)
