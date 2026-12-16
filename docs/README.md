# 문서 안내

[Main](../README.md) · [Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results) · [12월 16일 제출 패키지](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/1730c3bb89bb98cda32623cea8ef31ce1d41d154/final_nmpc_submission_20261216)

## 최종발표와 채점

| 확인 순서 | 기준 문서와 근거 |
|---|---|
| 1. 무엇을 구현했나 | [최종 기술 명세](final_nmpc_technical_reference.md)에서 차량 좌표, 비용·제약, α·β 계산과 코드 위치를 확인한다. [발표 Q&A](final_nmpc_qa.md)는 설계 선택과 한계를 설명한다. |
| 2. 어떤 조건에서 완료했나 | [제어기 비교 방법](controller_comparison.md)과 [복구 이후 공식 블록](adaptive_safety_recovery.md)을 읽고 [공통 비교 CSV](studies/final_nmpc/data/comparison.csv)의 블록 1 승인 행을 확인한다. |
| 3. α와 β는 어떻게 검증했나 | [시행별 원장](studies/nmpc_ablation/tables/runs.csv)과 [분리 실험 분석](studies/nmpc_ablation/README.md)은 실제 제어와 관찰을 구분한다. [발표 그림](studies/final_nmpc/README.md)은 표와 오프라인 재생 절차를 포함한다. |
| 4. 어떻게 시연하나 | [실행과 중단](final_live_demo.md), [호스트 최종 점검](final_host_rehearsal.md), [명령 지연 조사](final_demo_stability.md) 순으로 본다. |
| 5. 어디까지 재현할 수 있나 | [환경과 외부 자산](final_submission.md), [Docker 검증 범위](../docker/README.md), [제출 버전과 동결 검사](final_freeze_submission.md)를 확인한다. |

공통 관측기와 제어기 내부의 횡오차는 기준 참조와 측정 주기가 다르다. 실제 최종 정차 오차와 목표 노드의 예측 오차도 구분한다. 폴더 날짜는 자료를 정리한 날일 수 있으므로 시행을 대조할 때는 UTC 실행 ID를 사용한다.

## 개발 단계별 기록

아래 문서의 완료·미구현 상태, 커밋과 테스트 수는 작성 시점 기준이다. 실행 계획의 `active`·`completed` 구분도 개별 과제의 진행 기록이다. 현재 발표 범위는 위 표를 따른다.

| 단계 | 자료 |
|---|---|
| Stock과 통합 주행 | [Stock 설치·개별 실험](experiment_workflow.md) · [Main 시나리오](main_full_mission.md) · [신호](full_mission_traffic_signals.md) · [별도 NPC 실험](full_mission_npc.md) |
| 후진 주차와 참조 | [전환점과 기어](reverse_parking.md) · [속도 계획](parking_speed_profile.md) · [참조 좌표](reference_trajectory.md) |
| NMPC 도입 | [관찰 전용 코어](kinematic_nmpc_core.md) → [도로 제어](nmpc_actual_road_control.md) → [주차 통합](nmpc_parking_control.md) → [11월 적응 제어 검증](context_adaptive_nmpc.md) |
| 12월 비교와 시연 | [복구 전 비교와 실패](final_comparison_20261215.md) · [첫 리허설](final_live_rehearsal.md) · [초기 발표 해설](presentation_nmpc.md) |
| 계획과 변경 근거 | [진행 중 계획](exec-plans/active/) · [종료된 계획](exec-plans/completed/) |

## 기록을 찾는 방법

- Main의 `docs/studies/`에 표와 그림이 있다. [Results 분석표](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/1730c3bb89bb98cda32623cea8ef31ce1d41d154/analysis)와 [배포 파일 체크섬](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/1730c3bb89bb98cda32623cea8ef31ce1d41d154/SHA256SUMS)은 12월 16일 제출본 기준이다. 두 저장소의 열람 권한은 각각 확인한다.
- 개별 보고서의 로컬 원본 각주는 **Main 루트 기준 경로**다. 과거 계획과 검증 파일의 Results 식별자 `02780b0`은 별도 보관한 동결 이력에 속한다. 별도로 보관 중인 실행 원본이 있어야 조회할 수 있다. 호스트 프로세스 기록과 전체 승인 영수증은 제출 패키지에 포함하지 않는다.
- `configs/generated/validation/` 아래에는 소스와 함께 보관한 당시 문서 사본이 있다. 사본 안의 상대 링크는 원래 소스 트리 기준이다. [Main 미션 문서](main_full_mission.md)와 [기동 진단](main_full_mission_startup_race.md)은 이 문서 트리에서 확인할 수 있다.
- 10월 24일 검증 사본의 상대 링크 세 곳은 현재 위치에서 열리지 않는다. [당시 실행 계획](exec-plans/completed/main_full_mission.md) · [검증 폴더](../configs/generated/validation/main_full_mission_live_20261024T161213Z/) · [증거 색인](../configs/generated/validation/main_full_mission_live_20261024T161213Z/evidence_index.yaml)에서 같은 자료를 확인할 수 있다.
