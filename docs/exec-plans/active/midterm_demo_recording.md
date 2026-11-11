# 중간발표 촬영 준비

## HUD display adjustment (2026-11-11)

Scope: filming configs only, window 1152x648 and signal display range 8m.
Preserve logical layout, camera config, live values, keys, control and accepted evidence.
- [x] Both configs load, 1152x648 render/readability, unchanged 1920x1080 canvas
- [x] Actual signal callback: >8m hidden, <=8m RED/GREEN shown, stale remains hidden
- [x] Adaptive live values / Stock no fake values / F3 complete view cycle regression
- [x] Recording guide updated, source/evidence preservation checked

This does not close the prior historical-contact investigation below.

Evidence: results/midterm_demo/hud_display_20261111T135136_889635Z.
HUD 53 passed; actual GUI 1152x648 with recorded values, no CARLA run.
Production changes are exactly three config scalars per mode. No font/camera/runtime changes.

## Reproducibility follow-up (2026-11-11)

Requested scope: environment/startup/observer diagnosis only. Preserve all control,
reference, scheduler, solver, safety thresholds and parking geometry. No ignored collisions.

Acceptance sequence:
- [x] Fail-closed clean-session preflight: expected server/port, no old actors/processes/DDS writers
- [x] Passive state/trajectory/clock/CARLA/CPU diagnostics; HUD OFF Adaptive run first
- [x] Classify stale source from independent observer and existing NMPC control.csv
- [x] Extend Main contact evidence capture (impulse/actors/frame/pose), rejection unchanged
- [ ] Compare accepted Stock inventory and scene lifecycle, identify contact source
- [x] Minimal observer/startup fixes only, focused tests and regression
- [x] Epic 1280x720 HUD ON Adaptive SUCCESS/PARKED and Stock SUCCESS/PARKED
- [x] Same conditions, clean shutdown, recording guide/checklist and existing Notion updated

Prior evidence and dirty worktree are snapshotted in results/midterm_demo/repro_<UTC>.
Previous task's failures below remain historical evidence, not new acceptance.

Scope: 기존 Adaptive/Stock 실행 재현, 표시 전용 HUD, 카메라 재사용, 문서와 편집 안내.
제어·solver·scheduler·reference·route·신호·parking geometry 변경 금지.
기존 dirty worktree와 accepted evidence는 before_sha256.json으로 별도 보존 확인한다.

Acceptance:
- [x] 두 controller의 실제 entry point, stack 차이, cleanup 절차 확인
- [x] 동일 scenario/graphics/camera 설정; Adaptive 실제 ROAD 화면 확인
- [x] 기존 spectator/HUD camera 재사용, observer-only 유지
- [x] 기존 그래프 확인, immutable copy와 timestamp 안내
- [x] focused 67 / functional regression 630 / build PASS, 보호 파일 hash 확인
- [ ] Adaptive live SUCCESS/PARKED, Stock live 정상 실행
- [x] 촬영 문서/checklist, 기존 Notion 페이지에 촬영 준비 기록 추가

Initial inspection: Main Stock entry point 확인. Adaptive mission은 current-source
parking active_full 및 adaptive shadow PASS를 요구한다. 기존 HUD title이 Adaptive로
고정되어 Stock용 설정을 분리해야 한다. 기존 renderer의 controller 행 폭도 검토한다.
GPU는 sandbox에서 보이지 않지만 host nvidia-smi 정상; live 실행은 host에서 검증한다.
완료되지 않은 live acceptance가 있으면 이 plan을 active에 유지한다.

Live: Adaptive 시도 중 STALE_STATE 및 CARLA timeout 재발. 이전 converter 고아
프로세스와 CARLA shutdown port 점유를 정리했지만 fresh run도 실패했다.
제어 수정 없이 실패 evidence 보존. Stock 별도 새 세션은 신호 PASS 및
ParkingFollower 진입을 확인했으나 첫 forward에서 Main static.static collision 3으로
FAILED. Parking 자체 collision 0과 분리 기록. 두 모드 모두 새 PARKED 미확보.
Stock HUD 실제 이름 전환, NMPC active command topic 없음/context publisher 0,
α/β 표시 없음 확인. Notion 기존 개발 기록의 촬영 준비 항목에 최종 실패 상태 반영.
Main clean은 stack 살아 있는 동안 완료를 기다려야 한다. 첫 clean/stack 종료가
겹친 실패와 후속 clean SUCCESS를 구분해 README에 기록했다.
새 controller 기능 개발은 중단 상태이며 live 미충족으로 plan을 completed로 옮기지 않는다.

## Rehearsal follow-up result

Adaptive HUD OFF PASS 20261111T124945_308350Z; HUD ON PASS 20261111T130132_313398Z.
Stock HUD ON Main mission_20261111T130923_460684Z SUCCESS/PARKED. Both collision0, signals PASS.
DDS isolation/participant capacity and display-only 720p10Hz camera/timeout retention fixes.
No control/safety/source changes. Details: results/midterm_demo/repro_20261111T124517Z/README.md.

Fresh-session filming execution READY. Whole forensic acceptance remains open: historical
ID0 static contact has no unique mesh/impulse/transform; SIGINT sender is not recorded.
Recorded SIGINT precedes 27-29-frame-later contacts, and restored barrier bbox overlaps ego.
This strongly supports cleanup contact, but is not a direct event-to-mesh proof. No filtering.
Do not mark that investigation checkbox complete or move this plan to completed without evidence.
No further control development is authorized; STOPPED FOR MIDTERM.
