# Adaptive 도로 정지와 신호 검증기 복구

시작은 main c3dce7d이며 미추적 .vscode/가 있다. 과거 12월 12일의 live 승인 및 12월 15일의 실패 두 건은 보존한다. 이번 원본과 재생 결과는 새 타임스탬프 경로에 기록한다.

- Claude는 도로 NMPC 명령 결정과 전용 테스트를 소유한다. 0 속도·전진 정지 horizon의 음수 순간 속도 표본, 이동 중 감속, GREEN 재출발과 실제 인계를 확인한다.
- Codex는 신호 검증기 odometry 수신과 타이머 처리, CARLA 페달 계측, 승인 실행과 회귀 검증을 소유한다. 과거 검증기 자체의 DDS 수신시각은 미기록이었다. 지연 재현과 실제 누락 대조로 구분한다.
- 인수 조건은 기존 1초 odometry 검사, 정지선 검사와 제어 소유권 기준을 적용한 단위·ROS 시험, colcon build, 세 범위별 identity 대조, 필요한 A–E와 fixed+shadow FULL 승인, Adaptive Actual의 SUCCESS 및 PARKED다. 2413 RED 완전 정지·GREEN 재출발, 2395 녹색 통과, 정지 인계, 세 번 확인 변속, 충돌·명령 중첩·solver 실패 0을 확인한다.
- 현행 평가기로 새 완주를 확인한 뒤 별도 비교 캠페인을 만든다. 실제 중단은 분모에 보존한다. Gemini는 작업 마지막에 한 번만 요약을 검토한다.

2026-12-15 인수 조건을 충족했다. 제어 소스 ed28d50에서 A–E, Fixed Actual + Adaptive Shadow와 Adaptive Actual이 PASS였고 별도 등록 블록 세 모드 모두 PARKED였다. 전체 회귀 847건, ROS 빌드 결과, 별도 패키지 lint 실패 및 모든 중단은 [복구 보고서](../../adaptive_safety_recovery.md)에 기록했다.
