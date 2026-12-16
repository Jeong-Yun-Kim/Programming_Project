# Context-Adaptive NMPC 기반 통합 자율주행 및 정밀주차

**Context-Adaptive NMPC for Integrated Autonomous Driving and Precision Parking**

충북대학교 지능로봇공학과 · 프로그래밍 프로젝트 · 김정윤

CARLA Town05에서 Lincoln MKZ 2020이 교차로 신호에 맞춰 주행하고, 주차 진입점에 정지한 뒤 도로 제어기에서 주차 제어기로 전환해 **전진 → 후진 → 전진 → 후진**으로 주차한다. 도로에서는 Autoware가 만든 궤적을, 주차에서는 Hybrid A*가 찾은 경로를 같은 비선형 모델 예측 제어기(NMPC)가 추종한다.

회전 구간에서는 경로를 더 정확히 따라갈수록 가속도 명령이 급하게 변할 수 있다. **α는 추종 오차와 입력 변화에 부여하는 가중치**를 주행 상황에 맞춰 조절한다. 마지막 후진 구간에서 주차 목표가 예측 범위에 들어오면 **β가 목표 위치·방향·속도 오차에 대한 비용**을 조절한다.

[발표 시연](#발표-시연) · [NMPC 설계](#nmpc-설계) · [실험 결과](#실험-결과) · [설치와 재현](#설치와-재현) · [Results 데이터](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)

![Town05에서 두 차량 사이로 후진 주차를 마친 Lincoln MKZ](configs/generated/validation/main_full_mission_live_20261024T161213Z/normal_cleanup/parking/20261024T160523_094502Z/parking_scene_oblique.png)

*2026년 10월 24일 Main 통합 미션의 CARLA 주차 장면. [해당 주차 기록](configs/generated/validation/main_full_mission_live_20261024T161213Z/normal_cleanup/parking/20261024T160523_094502Z/result.yaml)과 12월 제어기 비교는 서로 다른 실행이다.*

## 발표 시연

**검증된 개발 PC에서 HUD OFF로 실행한다.** 외부 CARLA·Autoware, 지도, 프로젝트 빌드와 현행 소스의 선행 승인이 필요하다. 새 환경에서는 [설치와 재현](#설치와-재현)을 먼저 확인한다. 다른 CARLA 서버와 ROS 스택이 종료된 상태에서 시작한다.

**터미널 1**에서 서버와 스택을 준비한다. 정차 상태로 경로와 입력을 확인하고 `READY`가 되면 이 터미널을 열어 둔다.

```bash
cd ~/Programming_Project
scripts/final_demo.sh prepare
```

**터미널 2**에서 상태를 확인한다. `CHECKING`이면 검사가 끝날 때까지 기다린다. `READY`에서 출발 요청을 받으면 마지막 명령을 한 번 실행한다.

```bash
cd ~/Programming_Project
scripts/final_demo.sh status
scripts/final_demo.sh start
```

출발 후 터미널 1에서 신호·변속을 지켜보고, 종료 후 다시 `status`로 `SUCCESS`, `mission=SUCCESS`, `parking=PARKED`, `cleanup_ok=true`를 확인한다. 중단은 `scripts/final_demo.sh stop`으로 요청한다. [실행·복구 가이드](docs/final_live_demo.md)

카메라와 상태를 함께 표시하려면 준비 명령을 `scripts/final_demo.sh prepare --hud`로 바꾼다. [HUD](docs/demo_hud.md)는 차량 제어와 시뮬레이션 시간 진행에 관여하지 않는다. **12월 15일 리허설 기준으로 HUD ON 전체 완주는 미검증**이다.

## 주요 기능과 구현 위치

| 기능 | 동작 | 코드 |
|---|---|---|
| 도로와 신호 | Town05에서 2413 RED 정지·GREEN 재출발, 2395 GREEN 통과 후 주차 진입점에 정지한다. 발표 미션은 NPC를 끈다. | [시나리오](configs/full_mission_main.yaml) · [도로 제어](ros2_ws/src/project_support/project_support/nmpc_active_node.py) |
| 공통 참조 | 두 경로를 위치, 차체 방향, 부호 속도, 진행 구간을 가진 참조로 변환한다. | [변환](ros2_ws/src/project_support/project_support/reference_adapters.py) · [예측 구간 추출](ros2_ws/src/project_support/project_support/reference_trajectory.py) |
| 상황 적응 제어 | Python·CasADi로 문제를 구성하고 IPOPT로 가속도와 조향각을 동시에 최적화한다. | [α·β 계산](ros2_ws/src/project_support/project_support/nmpc/context.py) · [최적화](ros2_ws/src/project_support/project_support/nmpc/solver.py) |
| 정밀주차 | 차량 외곽과 장애물의 충돌을 검사하며 전·후진 경로를 찾는다. 방향 전환점마다 정지와 실측 기어를 확인한다. | [Hybrid A*](ros2_ws/src/project_support/project_support/hybrid_astar_parking.py) · [변속 감독](ros2_ws/src/project_support/project_support/parking_control.py) |
| 안전 감독 | 제어권과 상태·명령의 유효 시간을 검사한다. 지연이나 해의 검증 실패 시 잘못된 명령을 차단하고 안전 정지를 수행한다. | [도로 명령 게이트](ros2_ws/src/project_support/project_support/nmpc_road_gate.py) · [주차 명령 게이트](ros2_ws/src/project_support/project_support/nmpc/parking_gate.py) · [주차 판정](scripts/nmpc_parking_validation.py) |
| 비교와 재현 | Stock·Fixed·Adaptive의 공통 지표를 계산하고 α 주행 실험과 β 재최적화를 구분해 분석한다. | [평가기](scripts/evaluate_controller_comparison.py) · [오프라인 재분석](scripts/prepare_final_nmpc_data.py) |

## 시스템 구성

```mermaid
flowchart TD
    sim["CARLA Town05"] --> state["ROS 2 상태 · 신호 · 기어"]
    state --> road["도로 · Autoware 계획 궤적"]
    state --> park["주차 · Hybrid A* 경로와 속도"]
    road --> ref["공통 참조 · 현재 진행 구간"]
    park --> ref
    ref --> opt["NMPC · 가중치 계산과 입력 최적화"]
    state --> opt
    opt --> safe["안전 감독 · 제어권과 명령 검사"]
    safe --> cmd["조향 · 구동 · 제동 · 기어 변환"]
    cmd --> sim
```

CARLA는 차량 물리와 센서, Autoware는 도로 경로 계획과 기본 제어기를 제공한다. 프로젝트에서 Hybrid A* 주차 계획기, 공통 참조, NMPC, 인계·변속 감독과 비교 도구를 구현했다. 두 참조는 미션 단계에 따라 하나씩 선택한다. 도로 제어를 해제하고 안정 정지를 확인한 뒤 주차 제어를 시작한다. [상태·좌표·명령의 상세 흐름](docs/studies/final_nmpc/figures/01-architecture.png)

## NMPC 설계

### 매 주기 2초 앞까지 예측

상태 $z=[X,Y,\psi,v]^\top$는 지도 좌표, 물리 차체 방향, 부호 종속도이고 입력 $u=[a,\delta]^\top$는 가속도와 전륜 조향각이다. 축거 $L=2.8605$ m인 [기구학 자전거 모델](ros2_ws/src/project_support/project_support/nmpc/model.py)을 전진 Euler 방식으로 이산화한다.

$$
z_{k+1}=z_k+h\left(v_k\cos\psi_k,\ v_k\sin\psi_k,\ \frac{v_k}{L}\tan\delta_k,\ a_k\right)^\top
$$

측정값에서 출발해 **20단계 × 0.1초 = 2.0초** 동안의 상태 21개와 입력 20개를 구한다. 첫 입력을 적용한 뒤 새 측정값으로 다시 푸는 방식이 Receding Horizon이다. 도로는 CARLA actor 원점, 주차는 후륜축으로 변환한 좌표에서 푼다. 후진은 $v<0$으로 표현하며 차체 방향은 그대로 유지한다.

### α가 바꾸는 일곱 가중치와 β가 작용하는 한 지점

$$
J=\sum_{k=0}^{19}\ell(z_k,u_k,u_{k-1};w(\alpha))+V_{\mathrm{ref}}(z_{20})+\beta V_{\mathrm{goal}}(z_m)
$$

- **단계 비용**은 횡오차·방향 오차·속도 오차, 가속도·조향각, 명령 jerk·조향각속도의 제곱에 각각 가중치를 곱해 더한다. **일반 종단 비용**은 마지막 참조점의 횡·방향·속도 오차 제곱에 각각 8, 6, 4를 곱한다.
- **α**는 참조 곡률, 참조 속도 변화, 후진 여부, 방향 전환점까지 거리가 요구하는 값 중 최댓값을 필터링한 결과다. $w_i=(1-\alpha)w_i^{(0)}+\alpha w_i^{(1)}$로 일곱 계수를 보간해 한 번의 최적화에 공통 적용한다. α가 커지면 추종 오차의 비용은 커지고 입력 크기와 변화의 비용은 작아진다. Fixed는 중간값을 쓴다.
- **β**는 최종 주차 구간에서 실제 정지 목표가 예측창에 들어올 때 남은 경로 거리와 시간 여유로 정한다. 목표 참조에 처음 도달하는 유효 노드 $m$ 하나에서 평면 위치·방향·속도 오차 제곱에 각각 16, 12, 8을 곱한다. 도로 신호 대기와 중간 변속에는 β가 0이다.

![R2 첫 α Only 실행에서 참조 곡률과 속도 변화 요구에 따라 달라진 α와 횡오차 가중치](docs/studies/final_nmpc/figures/02-context.png)

*R2의 첫 α Only 주행. 첫 회전 전에 직선에서 출발할 때도 참조 가속 요구로 α가 올라간다. [적용 가중치 시계열](docs/studies/final_nmpc/data/alpha.csv)*

### 제약과 안전 감독

최적화 안에서는 속도와 진행 방향, 가속도, 조향각과 조향각속도를 제한한다. jerk와 목표 오차는 비용으로 다룬다. 밖에서는 신호, 충돌, 명령 신선도, 인계와 변속을 검사한다. 방향 전환점(cusp)을 넘어 미리 추종하지 않고 속력 0.08 m/s 미만을 0.3초 유지한 뒤 제동 중 기어를 요청한다. 실측 기어가 0.2초간 요청과 일치해야 다음 구간을 추종한다.

NMPC 주차의 최종 판정에는 위치 오차 0.25 m 이하, 방향 오차 1° 이하, 속력 0.05 m/s 이하, 최소 여유 0.50 m 초과와 충돌 0건 등이 필요하다. **연구 목표인 위치 오차 10 cm는 이보다 엄격하다.** [전체 수식·제약과 코드 근거](docs/final_nmpc_technical_reference.md) · [기본 설정](configs/nmpc_shadow.yaml) · [적응 계수](configs/context_adaptive_nmpc.yaml)

## 실험 결과

### 통합 미션 · 동일 조건 한 블록

2026년 12월 15일 안전 복구 후 Town05에서 동일한 차량·시나리오·속도 조건으로 **모드별 1회** 완주했다. 세 실행 모두 `PARKED`, 충돌 0건이었다. 아래 횡오차(CTE)는 공통 관측기가 활성 참조 경로에 대해 계산한 시간 가중 RMSE다.

| 제어 모드 | 도로 CTE (m) | 주차 CTE (m) | 최종 위치 오차 (m) | 최종 방향 오차 (°) |
|---|---:|---:|---:|---:|
| Autoware Stock | 0.2050 | 0.0385 | 0.1982 | 0.266 |
| Fixed NMPC | 0.0907 | 0.0728 | 0.1778 | 0.174 |
| Adaptive NMPC | 0.0887 | 0.0735 | 0.1902 | 0.126 |

이 블록에서 도로 CTE는 Adaptive, 주차 CTE는 Stock, 최종 위치 오차는 Fixed가 가장 작았다. Stock은 도로에서 횡방향 MPC와 종방향 PID, 주차에서 기존 ParkingFollower를 쓴다. NMPC와 조향 변환 방식도 달라서 이 비교만으로 가중치의 효과나 반복 성능의 우열을 판단할 수 없다. [원표](docs/studies/final_nmpc/data/comparison.csv) · [평가 기준](docs/controller_comparison.md) · [복구 전 실패와 재승인](docs/adaptive_safety_recovery.md)

### α Only · 회전 구간의 정확도와 명령 변화

첫 회전을 포함한 85 m 구간 R2에서 Fixed와 α Only를 **각 2회** 주행했다. 제어기 내부 참조 기준 CTE RMSE 평균은 0.12556 → 0.11949 m로 **약 6.1 mm 감소**했다. 명령 jerk RMS는 0.883 → 1.130 m/s³로 **약 28% 증가**했다. 실측 가속도를 차분한 jerk RMS는 6.56 → 5.95 m/s³였다. 이 실험과 위 공통 관측기는 참조와 표본 주기가 다르다.

![R2에서 두 블록별로 연결한 Fixed와 α Only의 추종 오차와 명령·실측 변화율](docs/studies/final_nmpc/figures/03-road.png)

### β OFF/ON · 같은 상태에서 다시 푼 결과

주차 기록 4건에서 게이트가 열린 42개 상태를 뽑아 네 가지 비용으로 다시 풀었다. 168개 해에서 원본별 평균 **예측 목표 위치 오차**가 β ON일 때 약 **3.0~4.4 cm 감소**했다. 실제 주차 제어 실험은 계획 16건 중 3건을 시도했고 P1/α Only 1건이 완주했다. **실제 β OFF/ON 완주 쌍은 없으며 10 cm 주차 목표도 달성하지 못했다.** [예측 경로와 차이](docs/studies/final_nmpc/figures/04-goal.png) · [시행별 성공·중단](docs/studies/nmpc_ablation/README.md)

### 발표 리허설과 회귀

12월 15일 [마지막 HUD OFF 리허설](docs/final_host_rehearsal.md)은 **2/2 완주**했다. 최종 오차는 각각 0.173 m·0.081°, 0.182 m·0.098°였다. 두 회를 포함한 당일 수동 출발은 **5/10 완주**, 나머지 5회는 중단됐다. 준비만 한 6회는 출발 분모에서 제외했다. [동결 시점 회귀 테스트 942건 통과](docs/studies/final_nmpc/regression.txt)는 소프트웨어 검사 결과다.

## 설치와 재현

| 구분 | 검증 환경 |
|---|---|
| 호스트 | Ubuntu 22.04.5 LTS, NVIDIA GPU, 그래픽 세션, Python 3.10.12 |
| 시뮬레이션 | CARLA 서버와 Python API 0.9.16, Town05, `vehicle.lincoln.mkz_2020`, 동기 물리 간격 0.05초 |
| 주행 스택 | ROS 2 Humble, Cyclone DDS, Autoware 1.9.0, 프로젝트 전용 인터페이스 패치와 planner overlay |
| 최적화·분석 | CasADi 3.7.2, 해당 개발 환경의 IPOPT 3.14.11, NumPy, PyYAML, Matplotlib |

**표와 그래프만 볼 때**는 [발표 그림 6종과 CSV](docs/studies/final_nmpc/README.md)를 연다. 아래 명령은 Main의 저장된 표로 그림을 다시 그린다. Matplotlib와 한글 글꼴(Noto Sans CJK)이 있는 프로젝트 Python 환경에서 실행한다. CARLA와 Results는 필요 없다.

```bash
cd ~/Programming_Project
.venv/nmpc/bin/python scripts/plot_final_nmpc.py "/tmp/final-nmpc-figures-$(date -u +%Y%m%dT%H%M%SZ)"
```

**실측 입력에서 표까지 다시 만들 때**는 [Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)를 Main과 나란히 둔다. [체크섬](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/1730c3bb89bb98cda32623cea8ef31ce1d41d154/SHA256SUMS)을 확인한 뒤 [오프라인 재분석 절차](docs/studies/final_nmpc/README.md#재생성)를 따른다.

**새 PC에서 시연 환경을 구성할 때**는 다음 순서로 준비한다. 발표 PC에서 이미 준비된 환경을 다시 빌드할 필요는 없다.

1. [외부 의존성과 지도](docs/final_submission.md)에 따라 ROS, Autoware와 CARLA를 준비한다. Autoware Universe `6e477c6` 기준 [인터페이스 변경 6개와 해시](docker/autoware)를 확인한다. Town05의 y축 반전판 PCD는 별도 취득해 `~/autoware_data/maps/Town05/pointcloud_map.pcd`에 둔다. 신호를 포함한 [Lanelet2 지도](configs/generated/traffic_signals/Town05)는 프로젝트 버전을 사용한다.
2. CARLA 서버의 기본 설치 위치는 `~/carla`이며 다른 위치는 `CARLA_ROOT`로 지정한다. 외부 설치와 패치 빌드 후 [기본 Python 의존성](requirements.txt), [개발 PC 패키지 버전](docker/requirements-system.txt)을 확인한다. ROS와 호환되는 시스템 Python에 CARLA API, psutil, pygame, transforms3d 등도 필요하다. 아래는 프로젝트 패키지와 [planner overlay](docs/main_full_mission_trajectory_stale.md#performance-fix-and-measured-comparison)를 준비하는 단계다.

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
python3 -m venv --system-site-packages .venv/nmpc
.venv/nmpc/bin/python -m pip install -r requirements.txt -r requirements-nmpc.txt
(cd ros2_ws && colcon build --packages-select project_support --symlink-install)
source ros2_ws/install/setup.bash
python3 scripts/build_main_planner_overlay.py
```

**빌드 후** [도로·주차 및 통합 선행 승인](docs/controller_comparison.md)을 확인한다. 설치 의존성이나 소스 해시가 달라지면 해당 환경에서 재승인이 필요하다. 선별된 Results 데이터만으로는 승인 검사를 통과할 수 없다. [Docker 검증](docker/README.md)은 호스트에 의존한 정지 상태 점검까지이며 다른 PC에서 전체 미션을 재현하지 않았다.

## 저장소 구조

| 위치 | 역할 |
|---|---|
| [ros2_ws/src/project_support](ros2_ws/src/project_support) | ROS 2 노드와 launch, 참조·계획·제어·안전 감독 |
| [scripts](scripts) · [configs](configs) | 미션 실행, 평가·분석 도구와 차량·시나리오·제어기 설정 |
| [calibration](calibration) · [docker](docker) | 차량 보정 자료와 외부 환경·패치 재현 절차 |
| [experiments](experiments) · [tests](tests) | α/β 실험 설계, 정책과 회귀 테스트 |
| [docs](docs) | 기술 명세, 실험별 기록, 분석 표와 발표 그림 |
| [Results](https://github.com/Jeong-Yun-Kim/Programming_Project_Results) | 제출용 입력과 분석표를 담은 별도 저장소. Main의 로컬 `results/`는 실행 기록용이다. |

## 한계와 다음 검증

- 기구학 모델에는 타이어 미끄러짐과 조향·페달 지연이 없다. 저속 후진에서 명령과 실측 감속의 차이, 정지 유지 진입 시점을 함께 분석해 10 cm 목표를 다시 평가할 필요가 있다.
- R2의 α가 대부분 높은 값에 머물렀다. 높은 고정 가중치를 추가해 시간에 따라 α가 변하는 효과를 분리하고, β는 실제 주차 완주 쌍을 확보해 평가해야 한다.
- 일부 실행에서 명령 수신이 늦어 안전 정지가 발생했다. 콜백·명령 전달·시뮬레이터 프레임 시각을 함께 기록하며 반복 안정성을 점검해야 한다. 실차 주행은 검증 범위 밖이다.

## 문서와 검증 자료

| 확인할 내용 | 읽을 자료 |
|---|---|
| 제어기 구현 | [기술 명세서](docs/final_nmpc_technical_reference.md)에서 수식별 코드와 파라미터, 좌표 변환을 확인한다. |
| 실행과 복구 | [발표자 가이드](docs/final_live_demo.md)는 준비·출발·중단을, [안정성 조사](docs/final_demo_stability.md)는 실패 시점과 신선도 검사를 설명한다. |
| 실험 비교 | [α/β Ablation](docs/studies/nmpc_ablation/README.md)에서 시도별 판정을, [발표 그래프](docs/studies/final_nmpc/README.md)에서 원표와 재생성 명령을 찾을 수 있다. |
| 제출과 재현 | [설치 자산과 배포 조건](docs/final_submission.md)과 [제출 인계](docs/final_freeze_submission.md)에서 외부 의존성, 버전과 검증 범위를 확인한다. |
| 질문과 개발 이력 | [발표 예상 질문](docs/final_nmpc_qa.md)과 [문서 안내](docs/README.md)에서 설계 근거, 기존 Stock 실험과 개발 단계별 자료를 찾을 수 있다. |
| 데이터 재분석 | [Results 안내](https://github.com/Jeong-Yun-Kim/Programming_Project_Results)와 [제출 패키지 36개 파일](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/1730c3bb89bb98cda32623cea8ef31ce1d41d154/final_nmpc_submission_20261216)에서 실행 ID와 선택 기준을 확인한다. |
