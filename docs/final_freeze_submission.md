# 12월 16일 GitHub 제출 인계

채점자는 메인 저장소의 [수식·근거](final_nmpc_technical_reference.md), [발표 Q&A](final_nmpc_qa.md), [그림과 입력 표](studies/final_nmpc/README.md), [실행별 실패를 포함한 ablation](studies/nmpc_ablation/README.md) 순서로 보면 된다. 데이터 표로 그림을 만드는 데 CARLA, GPU 또는 별도 결과 저장소가 필요하지 않다. 실제 시연은 [발표자 명령](final_live_demo.md)과 [마지막 두 리허설](final_host_rehearsal.md)을 따른다.

## 채점용 기준 버전

[Main 구현·발표 자료 `079911a`](https://github.com/Jeong-Yun-Kim/Programming_Project/tree/079911ae8a7bb55f0f04d397cfeb0c47d6142b9b)와 [Results 제출 파일 36개 `1730c3b`](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/1730c3bb89bb98cda32623cea8ef31ce1d41d154/final_nmpc_submission_20261216)를 함께 참조한다. [체크섬](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/1730c3bb89bb98cda32623cea8ef31ce1d41d154/SHA256SUMS)은 제출 폴더와 분석표를 검증한다. 동결 시점 이후의 안내 문서 편집과 추가 로컬 주행은 집계에 포함하지 않는다.

[동결 검사 기록](studies/final_nmpc/verification.json)의 `results_submission_commit`과 아래 표의 결과 커밋은 기존 비공개 보관 이력의 식별자다. 제출용 Results는 별도 이력으로 시작했고, 36개 파일의 내용과 상대경로는 동결본과 같다.

## 동결 작업을 시작할 당시의 원격과 로컬 차이

동결 작업 초기에 두 origin에 `git ls-remote --heads origin main`을 실행한 기록이다. 아래 표의 원격 값은 제출 커밋을 반영하기 전의 값이다. 인증된 GitHub 조회에서 두 저장소 모두 private이었고 익명 조회는 각각 HTTP 404였다. 메인 origin의 과거 철자 Programmig_Project는 정식 저장소 Programming_Project로 연결됐다. 이전 철자는 로컬 설정에 남아 있으며 안내 링크에는 정식 이름을 사용한다.

|저장소 / 브랜치|조회한 원격 main|로컬 제출 범위|
|---|---|---|
|[메인 소스](https://github.com/Jeong-Yun-Kim/Programming_Project) / main|f89b2596b092365a2c34d7dc648de6d8e67d860e|f89b259..main. 시작 시 7533f00까지 18커밋, 19fac21에 실제 시연 파일·회귀·가이드, 이어서 기술 명세·표·그림·오프라인 도구·검증 기록|
|당시 결과 원본 / main|b8d974a058f601f791fb5894cfcaf6db98719a67|b8d974a..02780b0be41c76a66ccce79612996b9118a84b9a 한 커밋. final_nmpc_submission_20261216/에 선택한 36개 파일|

시작 작업 트리의 발표 코드와 문서를 확인했다. 두 리허설 state.json이 기록한 발표 파일 6개의 해시가 모두 실제 작업 트리와 일치했다. 그 바이트를 19fac21에 그대로 담았다. 소스와 문서의 이전 수정자는 그대로 존중하고 이번 작업은 패키징으로 기록했다. 별도 .vscode/settings.json 및 12월 15일 IDE 인덱스 운영 메모는 로컬에 남겼다. 결과 저장소의 기존 승인·실패 원본 및 로그 약 1.1만 개의 미추적 파일도 원본 위치에 보존했다. 이들을 일괄 stage할 필요가 없다. [기존 자산·의존성 명세](final_submission.md)

## 재현 자산 및 공유 범위

- 메인에는 ROS 패키지 소스·런처, 차량 설정, 보정·스케줄러, 신호 지도, 실험 모드, 분석기·테스트·제출용 소규모 CSV와 그림이 있다. 외부 설치 바이너리는 제출 소스에서 재빌드한다. 기존 이력에 포함된 절대 심볼릭 링크 가운데 PCD 1개, ROS install 링크 4개는 개발 PC 경로를 가리킨다. 다른 PC에서는 로컬 설치와 colcon symlink-install을 재구성해야 한다.
- 개발 PC의 Autoware Universe는 6e477c645efec33f7909095eea684474e97f5e3d에서 인터페이스 파일 6개가 바뀌어 있다. accel 보정, converter 파라미터, launch remap, package.xml, Python bridge 및 C++ state publisher다. 패치 후 해시 목록 8개(기존 brake/steer 포함)를 설치 소스와 대조했다. upstream 소스는 고정 버전에서 공급받고 이 저장소의 차이와 해시를 적용한다. [패치와 검사 파일](../docker/autoware) · [환경과 빌드 순서](../docker/README.md)
- CARLA 0.9.16과 Autoware 1.9.0은 각 배포처에서 확보한다. Town05는 [지도 설치 안내](final_submission.md#소프트웨어와-외부-자산)에 따라 배포본의 `maps/point_cloud_maps/Town05.pcd`를 받아 `~/autoware_data/maps/Town05/pointcloud_map.pcd`로 둔다. 다른 위치면 `TOWN05_POINTCLOUD_MAP`으로 지정한다. 검증본은 **344,193,028 bytes**, SHA-256 **ac91aca5a37ad0e01ace3c9aef269b94afb280bf461884feba7c02bb76269a4a**. 이 제출물은 외부 바이너리·PCD의 재배포 권한을 별도로 확보하지 않았다. 원본 자산은 공식 배포 조건에 따라 취득하고, 보정 패치·생성 설정·확인한 버전과 해시를 공유한다. [CARLA 설치본](https://github.com/carla-simulator/carla/releases/tag/0.9.16) · [Autoware](https://github.com/autowarefoundation/autoware/releases/tag/1.9.0) · [고정 인터페이스의 지도 설치 안내](https://github.com/autowarefoundation/autoware_universe/blob/6e477c645efec33f7909095eea684474e97f5e3d/simulator/autoware_carla_interface/README.md)
- 결과 패킷에는 7개 완료 도로 CSV, 주차 목표 게이트가 양수인 모든 입력·참조, 공식 비교 집계와 리허설 타이밍이 있다. 원본의 개인 환경·호스트 프로세스 인수·원시 로그 전체는 제출할 필요가 없다. 이 패킷으로 오프라인 표를 재현할 수 있다. 네이티브 live 승인 복원은 전체 영수증과 같은 실행 의존성을 필요로 한다. [제출 버전과 재생성 명령](studies/final_nmpc/README.md)

## 동결 검증

발표 파일 10개와 native parking/road/full 해시를 기존 승인과 다시 대조했다. 네이티브 승인 함수가 active_full 주차, 도로 E, full Adaptive shadow 영수증을 모두 찾았다. 공식 등록 한 블록의 원표를 paired.json의 도로/주차 CTE 및 최종 위치/yaw 평균과 대조했다. 새 데이터로 다시 계산한 모든 완료 도로 지표와 16개 원본×모드 주차 평균을 점검했다. 리허설 두 개의 solver·콜백 작업·callback period를 원시 control.csv에서 계산했다. [동결 검사 기록](studies/final_nmpc/verification.json) · [테스트 로그](studies/final_nmpc/regression.txt)

주행과 별개로 수행한 이번 검증은 오프라인이다. 허용한 외부 패키지 경로를 source할 때 TensorRT 관련 3개 및 bevdet_vendor의 local_setup.bash 누락 경고가 남았다. 분석·테스트에서 사용하는 경로는 동작했다. 기존 독립 재생기의 경로 부트스트랩에서 E402 7건이 시작 커밋에도 있었다. 새 스크립트와 테스트는 Ruff 검사 및 py_compile을 통과했다. 배포 전송 후보의 크기와 민감정보 패턴 검사 범위는 동결 검사 기록에 남겼다. 비공개 저장소를 포함한 외부 사용자 권한은 실제 채점자 계정에서 별도로 확인할 항목이다.

두 저장소의 인덱스와 미전송 이력 blob에서 개인키 헤더, GitHub/주요 서비스 토큰, AWS access-key ID, 자격증명 포함 URL과 Basic Authorization 패턴을 검색했다. ZIP 내부 텍스트도 검사했다. 탐지 0건, 50 MiB 초과 blob 0개였다. 미전송 범위 최대 blob은 소스 438,915 bytes(이전 ablation PPT)와 결과 520,546 bytes(R2 control.csv)였다. 기존 저장소에는 개발자 홈 절대경로가 남아 있고 정규식이 임의 형식 키까지 검출하지는 않는다. 테스트 942개가 통과했고, 독립 결과 패킷에서 표와 그림을 재생성해 배포본과 바이트 단위로 대조했다.
