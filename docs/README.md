# 문서 안내

[Main](../README.md) · [Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results) · [12월 16일 제출 패키지](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/02780b0be41c76a66ccce79612996b9118a84b9a/final_nmpc_submission_20261216)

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

- Main에서 직접 열 수 있는 표와 그림은 `docs/studies/`에 있다. Results의 Git에 포함된 근거는 해당 저장소의 고정 버전으로 연결했다. 저장소별 접근 권한이 다르면 일부 링크를 열 수 없다.
- 개별 보고서의 로컬 원본 각주는 **Main 루트 기준 경로**다. 별도로 보관 중인 실행 원본이 있어야 조회할 수 있다. 호스트 프로세스 기록과 전체 승인 영수증은 제출 패키지에 포함하지 않는다.
- `configs/generated/validation/`과 Results의 `source/` 아래에는 소스와 함께 보관한 당시 문서 사본이 있다. 사본 안의 상대 링크는 원래 소스 트리 기준이다. [Main 미션 문서](main_full_mission.md)와 [기동 진단](main_full_mission_startup_race.md)은 이 문서 트리에서 확인할 수 있다.
