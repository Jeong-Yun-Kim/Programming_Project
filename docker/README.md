# Docker 통합 실행환경 (CARLA 0.9.16 + Autoware 1.9.0 + NMPC)

작성 2026-12-15. 담당 Claude. 네이티브 실행환경(`~/autoware`, `~/carla`, 체크아웃의
`.venv`·`build`·`ros2_ws/{build,install,log}`)은 변경하지 않는다. 컨테이너는
체크아웃을 **호스트와 같은 절대경로**로 bind mount하고, 체크아웃 안에서 쓰는 경로는
모두 컨테이너 전용 mount로 덮는다. 결과(`results/`)만 호스트에 남는다.

## 1. 검증 상태 (2026-12-15 기준, 실제 수행한 단계만 PASS)

| 단계 | 상태 | 근거 / 사유 |
|---|---|---|
| Docker GPU (compose, CDI `nvidia.com/gpu=all`, `network_mode: none`) | **PASS** | `docker/scripts/selftest.sh` → `results/docker_validation/20261215T015043Z-selftest/`. RTX 4070 Laptop / 580.196.07, Vulkan ICD 주입, 인터페이스 `lo`만 존재 |
| 공유 loopback 네임스페이스 (`carla` → `project`) | **PASS** | 같은 selftest에서 두 번째 컨테이너가 `127.0.0.1:2000` TCP 응답 수신. DDS 자체는 미검증(ROS 없는 로컬 이미지 사용) |
| `compose.yaml` 구성 검증 | **PASS** | `docker compose config` (기본, `--profile carla`, host-carla override, selftest 파일) |
| Dockerfile lint | **PASS** | `build_image.sh --check` (`project`, `project-carla` 두 target) "no warnings". 고정 digest 기반 이미지 metadata 조회 성공 |
| 스택 컴포넌트 dlopen 검사 (`stack_component_libraries`) | **검사 로직만 PASS (호스트 네이티브 설치 대상)** | 2026-12-15 호스트 네이티브 `~/autoware/install` 대상으로 함수 단위 실행했다. `~/.bashrc`와 같은 `/opt/acados/lib` 경로가 있으면 4개 라이브러리 모두 dlopen OK, `ldd` not found 0개였다. 경로를 빼면 `libautoware_path_optimizer.so`가 `libqpOASES_e.so: cannot open shared object file`로 FAIL이었다(`libblasfeo.so.0`, `libhpipm.so`, `libqpOASES_e.so` 미해결). 즉 실패를 검출하는 것은 확인했다. GDAL/OpenNI/BLAS 누락 사례는 재현하지 않았고 (호스트 변경 필요), 휴대용 이미지에서는 아직 실행하지 않았다(이미지 없음) |
| Autoware 로컬 수정 6개 재현 | **PASS (오프라인)** | `fetch_and_patch.sh`를 호스트 universe 저장소의 `0.52.0` 태그 로컬 clone(`file://`)으로 실행: 원본 8개 해시 → 패치 → 8개 해시 모두 네이티브 바이트와 일치. Main planner 플러그인 원본 45/45 파일이 네이티브 overlay manifest와 일치 |
| entrypoint 안전장치 | **PASS** | 체크아웃을 읽기 전용으로 mount한 임시 컨테이너 3건: 전용 mount 누락 → 64, 잘못된 루트 → 64, overlay 없음 → 65 |
| 호스트 사전검사 | **PASS (경고 2)** | `results/docker_validation/20261215T020052_765493Z/host_check.json` (02:00:52Z): `failed: []`. `single_owner` PASS(네이티브 실행 없음, 포트 2000/2001 미사용), `native_identity` PASS(road `ae84f6cc…`, parking `3b4cedc6…`, full `1a1c8602…`, 12/12 승인값과 같음), docker·CDI·GPU·Town05 지도·체크아웃·디스플레이·호스트 CARLA 0.9.16 PASS. 경고: `disk` 여유 10 GiB(빌드 권장 60 GiB), `images` 프로젝트·Autoware 이미지 없음. 이전 실행(네이티브 비교 실험 중)에서는 `single_owner` FAIL이 정상적으로 검출되어 `up.sh`가 시작을 거부했다 |
| Image Build (휴대용 `project` target) | **미완료 (이 PC에서 불가)** | 기록: `results/docker_validation/20261215T020225_241771Z-project-build/` (`build.log`, `build_status.json`, `capacity_decision.json`). 시작 시 여유 공간은 10,351,972,352 B였다. 공식 `universe-devel-humble-1.9.0` amd64 base (`sha256:3ead2d77…`)만 해도 압축 2,556,055,085 B + 압축 해제 하한 7,926,195,200 B = 10,482,250,285 B로 시작 여유 공간보다 크다. 프로젝트 layer, venv, overlay는 여기에 더해진다. base layer 전송 중 Lead가 SIGINT로 직접 중단했다(`exit_code 130`, `CANCELED`, 최소 여유 9,171,296,256 B, ENOSPC 없음, 이미지 정리 없음). 이 작성자는 빌드를 실행하지 않았다. 휴대용 빌드는 여유 공간이 충분한 다른 PC나 저장장치가 필요하다 |
| CARLA (컨테이너) | **미실행** | 이미지 미빌드·미pull |
| ROS/Autoware Stack | **미실행** | 〃 |
| NMPC Mission | **미실행** | 〃 |
| 다른 PC 재현성 | **미실행** | 〃 |
| 호스트 의존 경량 smoke (별도 경로, Lead 실행) | **정지 상태 smoke PASS (호스트 의존, 휴대용 PASS 아님)** | 최종 근거: `results/docker_validation/20261215T0220Z-host-backed-r11/` (이전 시도 디렉터리 `20261215T0206Z-host-backed`, r2–r10은 보존되어 있으며 이 문서에서 내용을 검토하지 않았다). 컨테이너 구성: 작은 Jammy 이미지(`image.txt`: `sha256:d71de85a…`, 78,743,771 B), `--network none`, `--read-only`, `--cap-drop ALL`, `no-new-privileges`, CDI GPU. 호스트 `~/autoware`·`~/carla`·지도·체크아웃은 같은 절대경로에 읽기 전용, `/opt/acados/lib`·`libgdal.so.30`은 읽기 전용 mount, 결과 디렉터리만 쓰기 가능. `smoke.json` 기록: CARLA RPC 0.9.16/0.9.16, active map Town05; 로드 확인 8/8 true(`/trajectory_follower`, `planning_validator`, `behavior_path_planner`, `path_optimizer`, `costmap_generator`, IMU 센서, `/map/pointcloud_map_loader`(PCD), `behavior_velocity_planner`); `stack: PASS`; ego `vehicle.lincoln.mkz_2020` 속도 0.0 m/s; source identity 3개가 12/12 승인값과 같음(road `ae84f6cc…`, parking `3b4cedc6…`, full `1a1c8602…`); offline NMPC solve 24/24 SUCCESS, 실패 0(`offline/20261215T022131_798838Z/summary.yaml`); `ament_component_check.txt`(이 저장소의 `stack_component_libraries` 검사) 4/4 dlopen OK, `ldd` not found 0. **종료 시 이상**: 정지 후 shutdown 중 `motion_planning_container`(component_container_mt)가 exit −11(SIGSEGV)로 죽었다. 원인은 분석하지 않았다. CARLA 서버 종료 코드는 130(관례상 SIGINT). **범위 제한**: 정지 상태 전용이다(차량 주행, NMPC 실제 제어, 미션 없음). 호스트 바이트를 그대로 쓰므로 다른 PC 재현성이나 휴대용 `project` 이미지의 PASS로 세지 않는다 |

마지막으로 통과한 단계는 "Autoware 로컬 수정 재현 + Dockerfile lint + compose GPU/네트워크
selftest + 호스트 사전검사(02:00:52Z)"다. 별도로, 호스트 의존 경로에서는 Lead의 정지 상태 smoke(r11)가 통과했다(위 표 참고, 휴대용 PASS 아님). 휴대용 이미지 빌드는 Lead가 이 PC에서 시도했지만 디스크 용량 때문에 중단했고
완료되지 않았다. 그 이후 단계는 실행되지 않았다.

**네이티브 실험 상태 (2026-12-15).** 이 문서 작성 중 Lead의 네이티브 성능 비교 실험이 중지되었다. 원인은 진단·복구
실행 `00-adaptive-20261215T015416_568345Z`(Road FULL `results/nmpc_active/FULL/20261215T015455_136646Z`, Main
`results/main_full_mission/mission_20261215T015504_317530Z`)의 CARLA 실행에서 RED 정지선을 넘은 것이다
(`2413: NON_GREEN_STOP_LINE_CROSSING: Red`). 확인된 주요 기여 요인은 Fixed·Adaptive 공통의 도로 정지 유지 상태 부재와 방향 제약에 의한 양의 가속이다. 유일한 원인으로 단정하지는 않는다(`docs/presentation_nmpc.md` 2부 2.9절 9항). 보호 대상 코드라 승인 전에는 수정하지 않는다. 따라서 컨테이너에서
NMPC 미션을 돌려도 같은 실패가 재현될 수 있다. 미션 PASS는 이 문제가 승인된 방식으로 해결된 뒤에만 판정한다.

## 2. 구성

| 파일 | 역할 |
|---|---|
| `../Dockerfile` | `autoware-base` → `universe-source` → `interface-overlay` / `planner-overlay` → `project` (+ 선택 `project-carla`) |
| `../compose.yaml` | `project`(항상), `carla`(profile `carla`) |
| `compose.host-carla.yaml` | 호스트 CARLA 패키지를 `/opt/carla`에 읽기 전용 mount (runner가 서버를 직접 띄우는 경우) |
| `compose.selftest.yaml` | 로컬 이미지로 GPU·공유 loopback만 검사 |
| `.dockerignore` | 빌드 context(`docker/`)에서 `.runtime/`(X11 쿠키·네이티브 identity), `__pycache__`, `*.pyc` 제외 |
| `autoware/autoware_carla_interface_local.patch` | 네이티브 universe `6e477c6`(0.52.0)의 6개 로컬 수정 전체 |
| `autoware/{upstream,patched}.sha256` | 패치 전후 기대 바이트 |
| `autoware/expected_versions.txt` | base 이미지 패키지 버전 fail-closed 검사 |
| `entrypoint.sh` | UID/GID 매핑, 전용 mount 확인(아니면 시작 거부), venv·planner overlay 링크 |
| `setup/autoware_setup.bash` | 컨테이너의 `~/autoware/install/setup.bash`: `/opt/autoware` 다음 패치 overlay, `/opt/acados/lib`가 있으면 `LD_LIBRARY_PATH`에 추가 |
| `scripts/check_host.py` | 호스트 읽기 전용 사전검사, `--native-identity`로 네이티브 identity manifest 저장 |
| `scripts/check_container.py` | 컨테이너/이미지 자체검사 (빌드 중 `--image-only`로도 실행). 스택 컴포넌트 4개 `.so`의 dlopen 검사를 포함한다 |
| `scripts/{build_image,up,exec,down,selftest}.sh` | 운영 스크립트 |
| `scripts/container_processes.py` | 컨테이너 내부 프로세스 목록/SIGINT (컨테이너 밖에서는 거부) |

### 2.1 12/12 이식성 항목별 처리

| 항목 | 처리 |
|---|---|
| Autoware 로컬 수정 6개 (`accel_map.csv`, `raw_vehicle_cmd_converter.param.yaml`(max_throttle 0.6), interface launch remap 2개, `package.xml`(std_srvs), `carla_ros.py`(steering reset·parking ownership·REVERSE 기어 보고), `carla_state_publisher.cpp`(max_time_diff 0.01·중복 stamp 제거)) | 저장소의 `patches/` 두 개는 `carla_ros.py`·`package.xml`만 재현하고 나머지 4개 파일은 다르다(확인함). 그래서 6개 전체 diff를 한 패치로 만들고, 고정 태그 `0.52.0`의 커밋을 확인한 뒤 원본·결과 해시를 모두 검사한다. 수정된 interface는 copy install overlay(`/opt/project_underlay`)에 설치되며 ament index에서 우선한다(이미지 빌드 시 검사) |
| Town05 외부 PCD | `${AUTOWARE_MAP_DIR}/Town05`를 `~/autoware_data/maps/Town05`에 읽기 전용 mount. 344,193,028 B와 SHA-256 `ac91aca5…`를 호스트·컨테이너 양쪽에서 검사 |
| Lincoln 보정 | interface의 accel/brake/steer map은 패치·해시로 고정. 저장소 `configs/nmpc_steering_map.csv` 등은 bind mount라 그대로 쓰인다 |
| Main planner 라이브러리 | 이미지 빌드 중 저장소의 `scripts/build_main_planner_overlay.py`가 같은 원본(45/45 일치)을 -O2로 빌드하고 C++ 테스트를 수행한다. 컨테이너에서는 `build/main_planner_overlay/current`가 이 결과를 가리킨다(tmpfs 위 링크). 재빌드한 `.so`의 바이트는 네이티브와 다를 가능성이 높다(아래 identity 참고) |
| ROS 2·Autoware 의존성 | 공식 `ghcr.io/autowarefoundation/autoware:universe-devel-humble-1.9.0`을 index digest `sha256:a852d894…`로 고정. 14개 패키지 버전(universe 0.52.0, core 1.9.0, msgs 1.13.0)을 빌드 시 대조. Python 고정: carla 0.9.16, numpy 1.26.4, pygame 2.6.1, transforms3d 0.4.2, pytest 8.4.1, venv의 casadi 3.7.2 (호스트 값과 일치 확인) |
| 스택 컴포넌트 공유 라이브러리 (2026-12-15 Lead 발견) | Lead의 호스트 의존 격리 스택에서 `path_optimizer`, `pointcloud_map_loader`, `costmap_generator`, `behavior_velocity_planner` 4개 컴포넌트가 `libacados.so`, `libgdal.so.30`, `libOpenNI.so.0`, BLAS 경로 때문에 로드되지 않았다. 대응은 두 가지다. (1) `check_container.py`의 `stack_component_libraries` 검사(이미지 빌드 `--image-only`와 실행 시 모두 수행). `rclcpp_components` ament index에서 각 클래스의 실제 `.so`를 찾아, 별도 프로세스에서 `dlopen`(RTLD_NOW)하고 `ldd`의 `not found` 목록이 비어 있는지 본다. 하나라도 실패하면 FAIL이므로 이미지 빌드가 멈춘다. (2) `setup/autoware_setup.bash`는 `/opt/acados/lib`가 있으면 `LD_LIBRARY_PATH` 앞에 추가한다. 네이티브 `~/.bashrc`와 같은 처리이며, `libacados.so`에 RUNPATH가 없어 `qpOASES_e`/`hpipm`/`blasfeo`를 찾는 데 필요하다. BLAS/LAPACK(atlas multiarch 대안), GDAL, OpenNI는 base 이미지의 apt 구성에 맡기고, 결과는 dlopen 검사로만 확인한다 |
| 사용자 홈 절대경로·심볼릭 링크 | 체크아웃은 같은 절대경로로 mount. 스크립트가 쓰는 `$HOME/autoware/install/setup.bash`, `~/autoware_data/maps/Town05`, `~/carla`(=`$CARLA_ROOT`)를 컨테이너 홈에 같은 상대 위치로 제공. 체크아웃의 `.venv/nmpc`는 tmpfs 위 `/opt/nmpc-venv` 링크 |
| CARLA/ROS 네트워크·DDS | `project`는 loopback만 있는 전용 네임스페이스, `carla`는 그 네임스페이스에 합류. 네이티브와 같은 `ROS_DOMAIN_ID=42`, CycloneDDS loopback 전용 `configs/midterm_demo_dds.xml`. 호스트의 네이티브 스택과 DDS·포트가 섞이지 않는다 |
| NVIDIA GPU·그래픽 | CDI `nvidia.com/gpu=all` (호스트 CDI spec이 Vulkan ICD·GLX 라이브러리 포함). X11은 소켓 + hostname 무관 cookie(`docker/.runtime/xauth`) |
| 차량 제어 단일 소유권 | 호스트 사전검사가 네이티브 CARLA/converter/component container/runner(다른 PID 네임스페이스는 컨테이너로 구분)와 호스트 2000/2001 포트를 검사해 하나라도 있으면 시작 거부. 모든 프로젝트 프로세스는 한 컨테이너(한 PID 네임스페이스)에서 실행되어 runner의 `/proc` PID 대조가 유지된다. `down.sh`는 실행 중인 작업이 있으면 거부하고, `--force`일 때만 터미널 Ctrl-C처럼 job 단위 SIGINT 후 대기한다 |

### 2.2 Source identity 예상 (빌드 후 검증 필요)

현재 네이티브 identity는 12/12 승인값과 같다(`docker/.runtime/native_identity.json`, 2026-12-15 측정):
road `ae84f6cc…`, parking `3b4cedc6…`, full `1a1c8602…`.

- parking: 입력이 저장소 파일(같은 bind mount), interface 보정·`package.xml`·Python 파일(패치 결과 바이트 일치)뿐이라 **같을 것으로 예상**한다. 아직 측정하지 않았다.
- road/full: planner overlay `.so` 두 개를 포함하므로 재빌드 바이트가 달라지면 **다를 것으로 예상**한다. 그렇다면 컨테이너 환경의 Road A–E, Fixed Actual + Adaptive Shadow, Adaptive Actual은 컨테이너에서 다시 승인해야 하며 네이티브 PASS를 재사용하면 안 된다.
- `exec.sh check`가 `--native-identity` manifest와 label 단위로 비교해 달라진 파일을 기록한다.
- C++ `carla_state_publisher` 바이너리와 gate 파라미터는 v2 identity 밖이다(12/12 보고와 같음). 컨테이너에서는 패치된 원본 해시만 검사된다.

## 3. 사용법

전제: Docker Engine + Compose v2, NVIDIA 드라이버와 CDI spec(`nvidia-ctk cdi generate`), X11(창 모드),
`~/autoware_data/maps/Town05/{pointcloud_map.pcd,lanelet2_map.osm,map_projector_info.yaml}`.

```bash
# 0) (선택) 네이티브 identity 기록: 네이티브 ROS/Autoware를 source한 셸에서
python3 docker/scripts/check_host.py --native-identity

# 1) 가벼운 자체검사 (로컬 이미지 사용, SELFTEST_IMAGE로 변경 가능)
docker/scripts/selftest.sh

# 2) 이미지 빌드 (Autoware devel 이미지와 universe 소스를 받는다, 디스크 60 GiB 이상 확인)
docker/scripts/build_image.sh            # programming-project/nmpc:local
docker/scripts/build_image.sh --carla    # + /opt/carla (programming-project/nmpc-carla:local)

# 3a) 수동 미션 흐름: CARLA 서버 서비스 + project
docker/scripts/up.sh --carla             # 창 모드: CARLA_RENDER_ARGS="-windowed -ResX=1280 -ResY=720"
docker/scripts/exec.sh run bash scripts/run_full_mission_main.sh stack --controller-mode stock --rviz false

# 3b) 서버를 직접 띄우는 비교 runner: 서버 서비스 없이
CARLA_HOST_ROOT=~/carla docker/scripts/up.sh       # 또는 PROJECT_IMAGE=programming-project/nmpc-carla:local
docker/scripts/exec.sh run python3 scripts/run_controller_comparison.py <campaign> stock --block 1

# 4) 종료 (실행 중 작업이 있으면 거부, 볼륨 유지)
docker/scripts/down.sh                   # --force: job 단위 SIGINT 후 정지, --volumes: ros2_ws 볼륨 삭제
```

`up.sh`는 사전검사(`results/docker_validation/<UTC>/host_check.json`) → 이미지 존재 확인(빌드·pull 하지 않음)
→ 컨테이너 시작 → `colcon build --packages-select project_support --symlink-install`(컨테이너 볼륨) →
컨테이너 자체검사(`results/docker_validation/<UTC>/container_check.json`) 순서로 진행한다.

## 4. 알려진 제한

- 이미지 빌드부터의 모든 실행 단계는 아직 검증되지 않았다. 다른 PC에서 위 2)–3)을 수행하고 표를 갱신해야 한다.
- `scripts/run_controller_comparison.py`는 CARLA를 `-windowed`로 띄우므로 컨테이너에서도 X 디스플레이가 필요하다. 헤드리스 PC에서는 이 runner를 그대로 쓸 수 없다(runner는 Codex 소유).
- 비교 runner는 `127.0.0.1:2000`이 비어 있어야 하므로 `carla` 서비스와 함께 쓰지 않는다. `up.sh`는 `--carla`와 `CARLA_HOST_ROOT` 동시 지정을 거부한다.
- 컨테이너 DDS는 호스트에서 보이지 않는다(의도된 격리). RViz·HUD도 컨테이너 안에서 X11로 실행한다.
- 호스트 CARLA를 읽기 전용으로 mount하면 UE4가 패키지 안에 쓰려 할 때의 동작은 확인하지 않았다(네이티브 패키지에는 `CarlaUE4/Saved`가 없다).
- `scripts/prepare_full_mission_signals.py`, `scripts/generate_scenarios.py`는 `~/carla/.../Town05.xodr`가 필요하므로 host-carla 또는 `project-carla`에서만 동작한다. 일반 실행에는 필요 없다.
- base 이미지 1.9.0 태그의 실제 내용(패키지 버전, gtest_vendor 헤더, CUDA 없는 universe의 경량 센서 구성 실행 가능 여부)은 빌드 단계에서 확인된다. 아직 확인하지 않았다.
- 디스크 요구량: CARLA 이미지 압축 크기는 manifest로 확인했다(8.05 GiB). Autoware base는 Lead 확인값 기준으로 압축 2,556,055,085 B + 압축 해제 하한 7,926,195,200 B로, 최소 10,482,250,285 B(약 9.8 GiB)가 필요하다. 프로젝트 layer와 CARLA는 따로 더해진다. 전체 요구량은 측정하지 않았다(추정: CARLA 포함 30 GiB 이상). 휴대용 빌드는 여유 공간이 충분한 다른 PC나 저장장치에서 해야 한다.
- NMPC 미션은 컨테이너와 무관하게 RED 정지 유지 문제(1절 참고)가 해결되기 전까지 PASS로 판정하지 않는다.
- `stack_component_libraries`는 공유 라이브러리가 해석되고 로드되는지만 본다. 다음은 검증하지 않는다:
  - 해당 패키지 버전, 그리고 `libacados`·GDAL·OpenNI·BLAS의 패키지와 버전(기대 버전 목록 없음). `expected_versions.txt`의 14개 패키지에는 `autoware_path_optimizer`, `autoware_costmap_generator`, `autoware_behavior_velocity_planner`가 들어 있지 않다. `autoware_map_loader`만 포함된다.
  - pluginlib로 나중에 로드되는 behavior velocity 모듈 플러그인 라이브러리
  - 노드의 실제 시작과 파라미터 로드
  - 공식 이미지에 `/opt/acados`가 있는지(없고 path_optimizer가 acados를 요구하면 이미지 빌드에서 이 검사가 FAIL로 멈춘다)
