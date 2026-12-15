# 최종 제출 구성

12월 16일 동결 버전, 두 저장소의 제출 커밋과 검증 결과는 [최종 제출 인계](final_freeze_submission.md)에 있다. 아래 날짜별 항목은 해당 시점의 기록이다.

## 소프트웨어와 외부 자산

개발 PC 기준은 Ubuntu 22.04, ROS 2 Humble, Autoware 1.9.0, CARLA 0.9.16, Python 3.10, CasADi 3.7.2/IPOPT, NVIDIA GPU와 그래픽 세션이다. 다시 설치할 때는 CARLA 서버와 Python API 버전을 일치시키고 ROS 및 Autoware의 install 환경을 먼저 준비한다. [CARLA 0.9.16 배포](https://github.com/carla-simulator/carla/releases/tag/0.9.16) · [Autoware 1.9.0](https://github.com/autowarefoundation/autoware/releases/tag/1.9.0)

- 프로젝트 소스는 `ros2_ws/src/project_support/`, `scripts/`, `configs/`이며 보정·의존성·회귀는 `calibration/`, `requirements*.txt`, `tests/`에 있다. 알고리즘 수식과 α/β, solver 설정, 역주행과 한계는 [발표자료](presentation_nmpc.md)와 [설계 설명](context_adaptive_nmpc.md)에 있다.
- 네이티브 개발 PC에는 Autoware 외부 인터페이스 변경 6개가 적용돼 있다. 고정 upstream 커밋, 전체 패치, 변경 전후 SHA-256은 [버전·패치 디렉터리](../docker/autoware)에 있다. 기존 patches/의 두 개만으로는 완전히 재현되지 않는다.
- Town05 PCD는 저장소의 심볼릭 링크가 가리키는 외부 자산이다. Autoware CARLA 인터페이스 문서가 지정한 maps 배포의 y축 반전판에서 `point_cloud/Town05.pcd`를 받아 `~/autoware_data/maps/Town05/pointcloud_map.pcd`로 둔다. 다른 위치에서는 TOWN05_POINTCLOUD_MAP을 사용한다. 검증본은 344193028 bytes, SHA-256 `ac91aca5a37ad0e01ace3c9aef269b94afb280bf461884feba7c02bb76269a4a`다. 신호 정보가 포함된 lanelet 지도와 projector YAML은 프로젝트 버전을 사용한다. [CARLA Autoware maps](https://bitbucket.org/carla-simulator/autoware-contents/src/master/maps/)
- Python venv 생성, 고정 의존성, ROS 패키지 빌드는 [NMPC 환경](kinematic_nmpc_core.md)에 있다. 네이티브 Main의 planner overlay는 [Main 시나리오 문서](main_full_mission.md)와 [빌드 스크립트](../scripts/build_main_planner_overlay.py)를 따른다. 다른 PC에서 planner 바이너리 또는 설치 의존성 해시가 달라지면 그 PC에서 다시 승인해야 한다.
- 발표용 명령은 [실행 가이드](final_live_demo.md), 이전 동일 조건 비교와 안전 중단·복구 근거는 [비교 결과](adaptive_safety_recovery.md)에 있다.

## 제출 범위

시작 HEAD는 e825a66으로 당시 추적 중인 origin/main보다 12커밋 앞섰다. 공통 평가기·Docker 기록·도로 정지 유지·신호 검증기·비교 결과가 이 로컬 범위에 있다. 실제 제출 전 `git log --oneline origin/main..HEAD`와 `git diff --stat origin/main...HEAD`로 제출 대상을 확인한다.

results/는 독립 Git 저장소이고 본 저장소의 ignore 대상이다. 채점자에게는 UTC 실행 ID와 체크섬, 승인·인계 요약, 최소 시계열 및 비교표를 별도 읽기 전용 증거 묶음으로 전달할 수 있다. 배포 사본에서 개인 절대 경로를 상대 경로로 설명하고 원본 해시는 유지한다. 실제 승인 검사는 데이터가 담긴 원본 영수증과 의존성 해시를 요구한다. venv, ROS build/install/log, CARLA 바이너리, PCD 본체, IDE DB, SSH 키·토큰·X11 쿠키, 개인 설정, 대용량 이미지·미가공 로그는 소스 제출 범위 밖이다.

시작 체크아웃의 main 인덱스 710항목을 조사했다. 기존 추적 파일 중 102개에는 개발자 홈 절대 경로가 있고, PCD와 ROS install 일부는 로컬 절대 심볼릭 링크다. 후보 탐색 YAML 하나는 16,731,453 bytes다. 새 PC에서는 배포한 설정 원본과 colcon 빌드를 사용하고, 경로가 담긴 기존 이력·승인자료를 공개할 범위는 제출 전에 검토한다. 이 조사는 파일명·링크·크기와 경로 문자열을 확인한 것이며 자격증명 전수 검사 결과를 뜻하지 않는다. [고정 버전 인터페이스의 지도 설치 설명](https://github.com/autowarefoundation/autoware_universe/blob/6e477c645efec33f7909095eea684474e97f5e3d/simulator/autoware_carla_interface/README.md)

발표 제출에는 README, final_demo 실행기·준비 검사·정차 route 도구, HUD 갱신 계측, 테스트, 운영 가이드와 실측 보고서를 함께 포함한다. 증거 인덱스에는 준비 실패와 주행 중단도 들어 있다. 별도 결과 묶음을 전달할 때는 문서의 상대 경로에 맞춰 results/ 디렉터리를 함께 둔다. [실시간 리허설 보고서](final_live_rehearsal.md)

## 12월 15일 최종 호스트 점검 시점

로컬 main의 HEAD는 `1b7319a1cc03574fc968d07b99f6043fd17dedfe`다. 마지막으로 저장된 origin/main 기준 14개 커밋 앞이며, 최종 리허설은 기존 미커밋 CLI 변경을 포함한 작업 트리로 실행했다. 제출하려면 CLI·준비 검사·회귀 테스트(신규 `tests/conftest.py` 포함), 발표자 가이드, 안정성·호스트 점검 보고서, 관련 계획서와 README를 함께 검토해 커밋해야 한다. 현재 HEAD만 공유하면 시연에서 사용한 코드와 문서 일부가 빠진다. 공유용 요약 수치는 [호스트 점검 보고서](final_host_rehearsal.md)에 있다.

점검 시점에 추적 파일은 720개다. 로컬 홈 경로가 본문에 있는 파일 102개, 절대 심볼릭 링크 5개가 있다. 기존 추적 ROS install 링크 4개는 ignore 규칙으로 자동 제거되지 않는다. 다른 PC에서는 설치본을 다시 빌드하고 외부 PCD를 준비해야 한다. 비공개 경로·PID·원시 호스트 프로세스 시계열은 개발 PC에 보관한다. 작업 중 발견된 개인 `.vscode/settings.json`과 무관한 기존 작업을 일괄 stage하지 않는다. 공유할 원본 근거는 별도 results 저장소의 선정된 성공·실패 영수증, 실행 ID, 해시로 한정하고 외부 전달 사본의 절대 경로를 확인한다. 원본 영수증은 수정하지 않는다. 독립 환경에서의 Docker 주행이나 타 PC 재현성은 아직 검증되지 않았다.
