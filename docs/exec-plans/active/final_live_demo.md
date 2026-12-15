# 최종발표 실시간 시연

기준은 main e825a66이다. 미추적 .vscode/settings.json 및 docs/exec-plans/completed/2026-12-15-cerium-cpptools.md는 기존 사용자 파일이다. Claude는 준비 검사를, Codex는 시연 프로세스, 결과 수집, HUD 표시 확인과 발표 가이드를 담당한다.

## 인수 조건

- 새 CARLA Epic / CycloneDDS 42 / NMPC 스택을 기동하고 정지, 소유권, planning, 소스 승인을 검사한다. 미션 시작 요청 전까지 정차한다. 경로 요청 전에는 동적 주행 궤적이 없으므로 당시 검사 가능한 항목과 engage 전 검사를 구분한다.
- 시작 요청은 준비한 세션에 1회만 전달하며 직전에 다시 검사한다. 종료는 해당 세션이 시작한 프로세스와 실제 증거에 연결한다.
- 네이티브 Adaptive 미션에서 2413·2395, 정지 인계, F/R/F/R, PARKED, 충돌·중첩·solve 실패를 판정한다. fresh 세션 2회 후 HUD 1회, 모든 실패 포함. HUD가 표시한 실제 카메라 frame을 기록하고 종료 후 정상 제어를 확인한다.
- 승인 입력 불변, 회귀/빌드, 자료 배포 및 1페이지 명령 요약을 검증하고 현황을 기록한다. 원격 전송은 별도 작업이다.

## 실측 및 남은 인수 항목

- 정차 preview에 실제 새 route UUID와 동적 참조가 있으며 0 m/s, disengaged에서 READY가 유지됐다. 수동 시작·중복 거부와 종료 후 새 서버 재준비를 실측했다.
- HUD OFF 2회 완주, HUD ON 1회 도로 안전 중단. 정차 HUD 종료 후 같은 경로 READY 재검사와 stop은 통과했다. HUD를 주행 중 닫은 뒤의 정상 제어 및 HUD ON 완주는 열려 있다.
- 우선 해결할 문제는 적용 명령과 독립 odometry의 0.3초 이상 간격, UE4 Vulkan 텍스처 회수 중 시작 SIGSEGV다. 신선도 기준을 그대로 적용한 실패도 전체 실행 인덱스에 포함했다.
- 보호 해시 3개 일치. 저장소 회귀 924건 통과, colcon build 성공, 별도 ROS 패키지 기존 lint 2건 실패. [결과 및 미완료 항목](../../final_live_rehearsal.md)
