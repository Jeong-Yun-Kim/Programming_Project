# 최종 제출 구성

발표용 실행 방법은 [시연 가이드](final_live_demo.md), 12월 16일 기준 두 저장소의 제출 커밋과 검증 결과는 [최종 제출 인계](final_freeze_submission.md)에 있다. 아래 날짜별 항목은 해당 시점의 기록이다.

## 소프트웨어와 외부 자산

개발 PC 기준은 Ubuntu 22.04, ROS 2 Humble, Autoware 1.9.0, CARLA 0.9.16, Python 3.10, CasADi 3.7.2/IPOPT, NVIDIA GPU와 그래픽 세션이다. 다시 설치할 때는 CARLA 서버와 Python API 버전을 일치시키고 ROS 및 Autoware의 install 환경을 먼저 준비한다. [CARLA 0.9.16 배포](https://github.com/carla-simulator/carla/releases/tag/0.9.16) · [Autoware 1.9.0](https://github.com/autowarefoundation/autoware/releases/tag/1.9.0)

- 프로젝트 소스는 `ros2_ws/src/project_support/`, `scripts/`, `configs/`이며 보정·의존성·회귀는 `calibration/`, `requirements*.txt`, `tests/`에 있다. 수식, α·β, 솔버 설정과 후진 좌표의 기준은 [최종 기술 명세](final_nmpc_technical_reference.md)다.
- 네이티브 개발 PC에는 Autoware 외부 인터페이스 변경 6개가 적용돼 있다. 고정 upstream 커밋, 전체 패치, 변경 전후 SHA-256은 [버전·패치 디렉터리](../docker/autoware)에 있다. 기존 patches/의 두 개만으로는 완전히 재현되지 않는다.
- Town05 PCD는 저장소의 심볼릭 링크가 가리키는 외부 자산이다. [CARLA Autoware 지도 배포본](https://bitbucket.org/carla-simulator/autoware-contents/src/062f94b5322e679ee0430e2daa6995dca9f7f0ea/maps/)에서 ROS 좌표계에 맞게 y축을 반전한 `maps/point_cloud_maps/Town05.pcd`를 받아 `~/autoware_data/maps/Town05/pointcloud_map.pcd`로 둔다. 다른 위치에서는 TOWN05_POINTCLOUD_MAP을 사용한다. 검증본은 344193028 bytes, SHA-256 `ac91aca5a37ad0e01ace3c9aef269b94afb280bf461884feba7c02bb76269a4a`다. 신호 정보가 포함된 lanelet 지도와 projector YAML은 프로젝트 버전을 사용한다. [고정 버전 인터페이스의 지도 설치 안내](https://github.com/autowarefoundation/autoware_universe/blob/6e477c645efec33f7909095eea684474e97f5e3d/simulator/autoware_carla_interface/README.md)
- Python venv 생성, 고정 의존성, ROS 패키지 빌드는 [NMPC 환경](kinematic_nmpc_core.md)에 있다. 네이티브 Main의 planner overlay는 [planner 빌드 순서](main_full_mission_trajectory_stale.md#performance-fix-and-measured-comparison)와 [빌드 스크립트](../scripts/build_main_planner_overlay.py)를 따른다. 다른 PC에서 planner 바이너리 또는 설치 의존성 해시가 달라지면 그 PC에서 다시 승인해야 한다.
- 발표용 명령은 [실행 가이드](final_live_demo.md), 이전 동일 조건 비교와 안전 중단·복구 근거는 [비교 결과](adaptive_safety_recovery.md)에 있다.

## 배포 범위와 출처

Main의 [ROS 패키지](../ros2_ws/src/project_support/package.xml)는 Apache-2.0으로 표기돼 있다. 12월 16일 기준 Main 전체 코드와 Results 데이터에는 각각의 루트 라이선스가 정해지지 않았다. 외부 자료의 이용 조건은 별도로 확인한다.

| 자료 | 출처와 공유 범위 |
|---|---|
| 시뮬레이터와 실행 화면 | [CARLA 0.9.16의 라이선스 안내](https://github.com/carla-simulator/carla/tree/0.9.16#carla-licenses)는 CARLA 코드에 MIT, 전용 자산에 CC BY를 명시하며 Unreal Engine에는 별도 조건이 있다. 화면의 Town05와 차량은 CARLA 자산이다. 원본 자산과 엔진 바이너리는 배포처에서 받는다. |
| 지도 | [신호 지도 생성 기록](full_mission_traffic_signals.md)에 배포본의 `maps/vector_maps/lanelet2/Town05.osm`을 복사해 정지선·신호 정보를 추가한 과정을 기록했다. 저장소에 포함된 OSM 사본과 별도 취득하는 PCD 각각의 재배포 조건을 확인해야 한다. |
| Autoware와 패치 | [기준 인터페이스](https://github.com/autowarefoundation/autoware_universe/tree/6e477c645efec33f7909095eea684474e97f5e3d/simulator/autoware_carla_interface)와 [프로젝트 변경분](../docker/autoware/autoware_carla_interface_local.patch)을 함께 대조한다. [보정 원본](../calibration/original/accel_map.csv)도 이 버전의 accel_map.csv와 바이트가 같다. 수정본을 재배포할 때 [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0)의 라이선스 사본, 저작권·변경 표시 및 해당하는 NOTICE 요건을 확인한다. |
| 수치 계산과 그림 | [CasADi](https://web.casadi.org/docs/)와 [IPOPT](https://github.com/coin-or/Ipopt/blob/releases/3.14.11/LICENSE)는 외부 의존성이다. [발표 그림 6종](studies/final_nmpc/README.md)은 저장한 표와 [작도 스크립트](../scripts/plot_final_nmpc.py)로 재생성할 수 있다. |

수업 제출용으로는 [두 기준 버전](final_freeze_submission.md)과 선별 패키지를 사용한다. 외부에 제공할 때는 원본 실행 ID와 성공·실패 구분을 유지하고, 배포 사본의 경로·호스트 정보와 제3자 자산을 확인한다. 빌드 환경, 프로세스 인수, 개인 설정, 설치 바이너리는 선별 패키지에 추가하지 않는다.

### Town05 신호 지도를 별도 경로에 재생성하기

[지도 배포본](https://bitbucket.org/carla-simulator/autoware-contents/src/062f94b5322e679ee0430e2daa6995dca9f7f0ea/maps/)에서 취득한 `maps/vector_maps/lanelet2/Town05.osm`을 아래 입력 경로에 `lanelet2_map.osm`으로 둔다. 원본 SHA-256은 `45cdcfd7eca052969e84c645becdfcbda5b0d9f63002da49d6f22b553fab6ad0`이다. 같은 폴더에 `map_projector_info.yaml`과 앞서 설명한 `pointcloud_map.pcd`가 필요하다. [생성기](../scripts/prepare_full_mission_signals.py)는 저장된 신호 조사 결과와 검증 경로를 사용한다. Main 루트에서 **빈 임시 경로**를 출력으로 지정한다.

```bash
out=$(mktemp -d)
python3 scripts/prepare_full_mission_signals.py \
  --source "$HOME/autoware_data/maps/Town05/lanelet2_map.osm" \
  --output "$out/Town05/lanelet2_map.osm"
sha256sum "$out/Town05/lanelet2_map.osm"
```

기존 검증 지도와 동일한 OSM의 SHA-256은 `dbaf2da52ed136173ec3fe8662ebcaa08b43c1dbebab68aee935592223f1cd34`이다. 임시 출력에는 PCD 링크와 별도 매핑 파일도 생긴다. 이 절차는 지도의 생성 근거를 대조하는 용도다. 실행 설정이나 승인 기록을 교체하지 않는다. 가공본이 기존 Git 이력에도 남아 있으므로 전체 이력을 공유하기 전 재배포 조건을 확인해야 한다.

## 12월 15일 제출 준비 당시의 기록

시작 HEAD는 e825a66으로 당시 추적 중인 origin/main보다 12커밋 앞섰다. 공통 평가기·Docker 기록·도로 정지 유지·신호 검증기·비교 결과가 이 로컬 범위에 있다. 실제 제출 전 `git log --oneline origin/main..HEAD`와 `git diff --stat origin/main...HEAD`로 제출 대상을 확인한다.

results/는 독립 Git 저장소이고 본 저장소의 ignore 대상이다. 채점자에게는 UTC 실행 ID와 체크섬, 승인·인계 요약, 최소 시계열 및 비교표를 별도 읽기 전용 증거 묶음으로 전달할 수 있다. 배포 사본에서 개인 절대 경로를 상대 경로로 설명하고 원본 해시는 유지한다. 실제 승인 검사는 데이터가 담긴 원본 영수증과 의존성 해시를 요구한다. venv, ROS build/install/log, CARLA 바이너리, PCD 본체, IDE DB, SSH 키·토큰·X11 쿠키, 개인 설정, 대용량 이미지·미가공 로그는 소스 제출 범위 밖이다.

시작 체크아웃의 main 인덱스 710항목을 조사했다. 기존 추적 파일 중 102개에는 개발자 홈 절대 경로가 있고, PCD와 ROS install 일부는 로컬 절대 심볼릭 링크다. 후보 탐색 YAML 하나는 16,731,453 bytes다. 새 PC에서는 배포한 설정 원본과 colcon 빌드를 사용하고, 경로가 담긴 기존 이력·승인자료를 공개할 범위는 제출 전에 검토한다. 이 조사는 파일명·링크·크기와 경로 문자열을 확인한 것이며 자격증명 전수 검사 결과를 뜻하지 않는다. [고정 버전 인터페이스의 지도 설치 설명](https://github.com/autowarefoundation/autoware_universe/blob/6e477c645efec33f7909095eea684474e97f5e3d/simulator/autoware_carla_interface/README.md)

발표 제출에는 README, final_demo 실행기·준비 검사·정차 route 도구, HUD 갱신 계측, 테스트, 운영 가이드와 실측 보고서를 함께 포함한다. 증거 인덱스에는 준비 실패와 주행 중단도 들어 있다. 별도 결과 묶음을 전달할 때는 문서의 상대 경로에 맞춰 results/ 디렉터리를 함께 둔다. [실시간 리허설 보고서](final_live_rehearsal.md)

## 12월 15일 최종 호스트 점검 당시의 기록

로컬 main의 HEAD는 `1b7319a1cc03574fc968d07b99f6043fd17dedfe`다. 마지막으로 저장된 origin/main 기준 14개 커밋 앞이며, 최종 리허설은 기존 미커밋 CLI 변경을 포함한 작업 트리로 실행했다. 제출하려면 CLI·준비 검사·회귀 테스트(신규 `tests/conftest.py` 포함), 발표자 가이드, 안정성·호스트 점검 보고서, 관련 계획서와 README를 함께 검토해 커밋해야 한다. 현재 HEAD만 공유하면 시연에서 사용한 코드와 문서 일부가 빠진다. 공유용 요약 수치는 [호스트 점검 보고서](final_host_rehearsal.md)에 있다.

점검 시점에 추적 파일은 720개다. 로컬 홈 경로가 본문에 있는 파일 102개, 절대 심볼릭 링크 5개가 있다. 기존 추적 ROS install 링크 4개는 ignore 규칙으로 자동 제거되지 않는다. 다른 PC에서는 설치본을 다시 빌드하고 외부 PCD를 준비해야 한다. 비공개 경로·PID·원시 호스트 프로세스 시계열은 개발 PC에 보관한다. 작업 중 발견된 개인 `.vscode/settings.json`과 무관한 기존 작업을 일괄 stage하지 않는다. 공유할 원본 근거는 별도 results 저장소의 선정된 성공·실패 영수증, 실행 ID, 해시로 한정하고 외부 전달 사본의 절대 경로를 확인한다. 원본 영수증은 수정하지 않는다. 독립 환경에서의 Docker 주행이나 타 PC 재현성은 아직 검증되지 않았다.
