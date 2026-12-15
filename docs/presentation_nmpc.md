# 최종발표용 NMPC 기술 자료

작성 2026-12-15, Claude (System Architect & Reviewer). 근거는 `ros2_ws/src/project_support/project_support/nmpc/`의
현재 코드(HEAD `f89b259` 기준, 보호 대상 파일은 수정하지 않음), `configs/nmpc_shadow.yaml`,
`configs/context_adaptive_nmpc.yaml`, 기존 승인 문서다. 수치 옆에는 출처를 적었다.
12월 16일 동결 자료는 [코드 기반 최종 명세](final_nmpc_technical_reference.md)와 [실행별 비교표](studies/final_nmpc/data/comparison.csv)에 있다. 아래는 개발 시점의 설명과 이후 실측을 담는다.

- 1부: 발표용 간단 버전 (슬라이드 1장 = 1절)
- 2부: 질문 대응용 상세 버전 (수식, 코드 위치, 가정, 한계, 예상 질문)
- 3부: 관련 문헌과 차별점, 발표에서 하면 안 되는 주장

---

## 1부. 발표용 간단 버전

### 1. 차량 모델: Kinematic Bicycle Model

```
x⁺ = x + Δt·v·cos ψ
y⁺ = y + Δt·v·sin ψ
ψ⁺ = ψ + Δt·(v/L)·tan δ
v⁺ = v + Δt·a              (L = 2.8605 m, Δt = 0.1 s, 전진 Euler)
```

- 상태 4개 `(x, y, ψ, v)`: map 좌표, **차체 실제 heading**, **부호 있는 속도**(후진 시 v<0)
- 입력 2개 `(a, δ)`: 종방향 가속도, 앞바퀴(bicycle) 조향각
- 후진도 같은 식이다. 후진한다고 yaw를 180° 뒤집지 않는다

### 2. NMPC 문제 크기

- 예측 구간 N = 20 단계 × 0.1 s = **2.0 s**, 제어 주기 0.1 s
- 최적화 변수 124개(상태 21×4 + 입력 20×2), 등식 84개(초기값 + 모델), 부등식 20개(조향 속도)
- 다중 슈팅(multiple shooting): 모든 예측 상태를 변수로 두고 모델식을 등식 제약으로 묶는다

### 3. 비용함수와 제약

비용 = Σ(횡오차² + 방향오차² + 속도오차² + 가속도² + 조향각² + 가속도 변화² + 조향 변화²)
+ 종단 오차 + (β > 0일 때만) 실제 최종 목표 오차

| 제약 | 값 |
|---|---|
| 속도 | −1.0 ≤ v ≤ 11.11 m/s, 구간 방향에 따라 v ≥ 0 또는 v ≤ 0 |
| 가속도 | −1.0 ≤ a ≤ 1.0 m/s² |
| 조향각 / 조향 속도 | \|δ\| ≤ 0.70 rad, \|Δδ/Δt\| ≤ 40 °/s |
| 초기 상태 | 측정값과 같아야 함 |

### 4. CasADi / IPOPT

- CasADi로 식을 기호(symbolic)로 한 번 만들고 IPOPT(내부점법)로 매 주기 푼다
- 최대 100회 반복, **최대 0.08 s**(0.1 s 주기 안), 허용 오차 1e-6
- 직전 해를 한 칸 밀어 초기값으로 쓴다(warm start). 경로·구간 변경, 위치 점프 5 m 초과,
  시간 불연속 0.5 s 초과, 직전 실패 시 초기화
- 실패하거나 제약 위반이 1e-5를 넘으면 그 해로는 명령을 만들지 않는다(fail-closed)

### 5. α: 상황 적응 가중치

- 기준 경로의 예측 구간만 보고 4가지 "요구도"(0~1)를 계산한다:
  곡률, 속도 변화, 후진(0.35 고정), cusp 접근
- α_raw = max(4개) → 빠르게 오르고(τ 0.2 s) 천천히 내림(τ 0.8 s), 변화율 제한
- 가중치 7개 = (1−α)·low + α·high, 항상 정해진 범위 안
- **Fixed NMPC의 가중치 = α = 0.5일 때의 Adaptive 가중치**(범위의 중간값)

### 6. β: 최종 주차 목표 정밀도

- 마지막 주차 구간이고 실제 최종 목표가 예측 구간 안에 들어왔을 때만 β > 0
- 남은 경로 1.5 m → 0.5 m에서 증가하는 거리 계수에 horizon 끝의 시간 여유 계수(0 → 0.5 s)를 곱한다
- β는 **실제 최종 목표**(위치·yaw·정지)에 대한 비용을 **예측 노드 하나**에만 추가한다(가중치 16/12/8)
- 도로·신호·중간 cusp에서는 β = 0 (12/12, 11/10 승인 실행에서 오작동 0)

### 7. 도로와 후진 주차에서 같은 NMPC Core

- 같은 `KinematicNMPC` 클래스, 같은 모델·제약·IPOPT 설정을 도로와 주차가 함께 쓴다
- 달라지는 것은 입력뿐이다: 기준 경로(도로 궤적 / Hybrid A* 구간), 구간 방향(전진/후진), α·β 가중치
- 기어 변경·변속 전 정지·소유권은 NMPC가 하지 않는다. 기존 감독기가 "정지 → 기어 변경 → 실측 기어 확인"
  후에만 다음 방향 구간을 NMPC에 넘긴다
- 전진 정지 참조 21개가 모두 속도 0이고 실측 속도 절댓값이 0.05 m/s 미만이면 도로 명령기가 제동을 유지한다. 첫 이동 참조가 들어온 주기에 solver 종방향 명령을 다시 사용한다.

### 8. 검증된 결과와 차별점

- 모든 결과는 CARLA 0.9.16 시뮬레이션(Town05) 실측이다. 실제 차량 실험은 하지 않았다
- Adaptive Actual 전체 미션 1회(11/10)와 재승인 1회(12/12) PASS: 도로 → 신호 2개 → 정지 인계 →
  F/R/F/R 주차, 충돌 0, RED 위반 0, solver 실패 0
- 12/15에는 Adaptive가 한 차례 신호 검증기에서 중단됐고 별도 복구 주행에서는 RED 정지선을 침범했다. 수정 후 Adaptive Actual이 두 신호, 정지 인계, 세 번의 변속을 거쳐 PARKED에 도달했다. RED 최소 여유는 0.868 m, 최종 주차 오차는 0.172 m·0.032°였다. [복구 시험과 전체 시도 기록](adaptive_safety_recovery.md)
- 11/10 실행: solve 1,734/1,734 성공, 평균 7.2 ms, p95 10.7 ms, 최대 17.2 ms (주기 100 ms)
- 차별점: 하나의 NMPC로 도로 주행과 다중 cusp 후진 주차를 처리하고, 가중치는 학습 없이
  기준 경로에서 계산한 α로, 최종 정밀도는 별도 β 항으로 분리했다
- 같은 날 한 블록에서 Stock·Fixed·Adaptive 모두 PARKED였다. 도로 CTE RMSE는 순서대로 0.205·0.091·0.089 m, 주차에서는 0.0385·0.0728·0.0735 m였다. 한 블록에서 관측한 값이며 반복 간 분산은 미측정이다. [동일 조건 비교표](adaptive_safety_recovery.md)

---

## 2부. 질문 대응용 상세 버전

### 2.1 모델 (`nmpc/model.py:10-30`)

연속시간 kinematic bicycle (기준점: 뒷바퀴 축 중심)

ẋ = v cos ψ, ẏ = v sin ψ, ψ̇ = (v/L) tan δ, v̇ = a

를 전진 Euler로 이산화한다. `L = 2.8605 m`는 `configs/carla.yaml`에서 읽는다(`config.py:load_config`).

- **기준점.** 도로는 Autoware `/localization/kinematic_state`(base_link)를 쓴다. 주차는 CARLA actor 원점
  상태를 `HybridAStar.axle` 변환으로 뒷바퀴 축 모델 좌표로 옮겨 푼다(`parking_coordinates.py:12`,
  추적 ID에 `/model_point=rear_axle` 표기). 전역 기준 경로·투영·감독은 actor 원점에 그대로 둔다.
  이 CARLA 브리지의 도로 base_link는 actor 원점이다. 도로에서는 추가 후륜축 변환 없이 기구학식을 근사 적용한다. [좌표계 검증](reference_trajectory.md)
- **부호 규약.** v는 차체 heading 방향 기준 부호 속도, a는 그 미분, δ는 왼쪽 +. 후진(v<0)에서 같은 δ면
  ψ̇ 부호가 바뀐다. 이것이 실제 후진 기하이며 yaw를 뒤집는 처리는 없다.
- **이산화 오차(추정, 측정 아님).** 일정 곡률 κ에서 Euler 한 단계의 횡방향 국소 오차는 약 v²Δt²κ/2다.
  v = 11.11 m/s, κ = 0.065 /m(α 곡률 상한)이면 한 단계 약 0.04 m다. 한 horizon 안에서는 이산화 오차가 누적될 수 있고, 다음 제어 주기의 초기 상태는 새 측정값으로 갱신한다. RK4 같은 고차 적분은 쓰지 않았다.
- **모델에 없는 것.** 타이어 슬립, 조향 지연(Stock MPC는 τ = 0.27 s 1차 지연을 모델링함),
  구동·제동 지연, 경사. 이 차이는 변환기(`configs/nmpc_steering_map.csv`, accel/brake map)와
  피드백으로 흡수하는 구조이며 모델로 보상하지 않는다.

### 2.2 최적화 문제 (`nmpc/solver.py:39-108`)

결정변수 X = [x₀…x₂₀] (4×21), U = [u₀…u₁₉] (2×20). 파라미터는 측정 상태, 기준 21노드, 직전 입력,
가중치 11개, 실제 목표 7개, 목표 노드 마스크 21개다.

min Σₖ₌₀¹⁹ [ q_y e_y,k² + q_ψ e_ψ,k² + q_v e_v,k² + q_a a_k² + r_δ δ_k² + q_j (Δa_k/Δt)² + q_δ̇ (Δδ_k/Δt)² + q_lat (v_k² tan δ_k / L)² ]
  + Q_y e_y,20² + Q_ψ e_ψ,20² + Q_v e_v,20²
  + Σₖ₌₀²⁰ m_k [ w_p ((x_k−x_g)² + (y_k−y_g)²) + w_ψ wrap(ψ_k−ψ_g)² + w_v (v_k−v_g)² ]

- 오차 정의(`solver.py:47-51`): e_y = −sin ψ_ref·Δx + cos ψ_ref·Δy (기준 법선 방향 횡오차),
  e_ψ = atan2(sin Δψ, cos Δψ), e_v = v − v_ref. **종방향(경로 진행 방향) 위치 오차는 비용에 없다.**
  진행 방향 정렬은 시간 기준 경로의 속도 추종으로만 들어가고, 최종 위치 정밀도는 β 항이 맡는다.
- Δa_k, Δδ_k의 k = 0은 실제로 직전에 적용한 입력과의 차이다(`solver.py:56`). 첫 명령이 갑자기 튀는 것을 막는다.
- q_lat = 0.0이므로 횡가속도 항은 현재 **비활성**이다. 횡가속도를 직접 제한하는 제약도 없다.
  참고로 v = 11.11 m/s에서 |δ| = 0.70 rad의 모델 횡가속도는 약 36 m/s²(계산값)이므로 조향각 상한은
  주행 속도에서 횡가속도를 실질적으로 제한하지 않는다. 횡가속도는 기준 속도 프로파일과
  조향 속도 제약(40 °/s)에 의해 간접적으로만 제한된다.
- 제약(`solver.py:101-108, 173-180`):
  - 등식: x₀ = 측정 상태, x_{k+1} = f(x_k, u_k)
  - 변수 한계: v ∈ [−1.0, 11.11] m/s(**x₀ 포함**), a ∈ [−1, 1] m/s², |δ| ≤ 0.70 rad
  - 방향: x₁…x₂₀에만 전진 구간 v ≥ 0, 후진 구간 v ≤ 0. x₀는 측정값이므로 정지 시 미세한 뒤밀림을 허용한다
  - 부등식: |δ_k − δ_{k−1}|/Δt ≤ 40 °/s (k = 0은 직전 적용 조향 기준)
- 기준 21노드는 현재 투영점부터 Δt 간격으로 같은 구간 안에서만 샘플한다(`reference.py`). 구간 끝(정지·cusp)을
  넘어가지 않고 끝점에서 정지 상태로 유지된다. 한 horizon 안의 모든 노드는 같은 segment·방향이어야 하며
  다르면 `INVALID_REFERENCE`로 거부한다(`solver.py:130-150`).

### 2.3 CasADi / IPOPT 설정과 실패 처리

| 항목 | 값 (`solver.py:84-99`, `configs/nmpc_shadow.yaml`) |
|---|---|
| 기호 표현 | `casadi.SX`, 생성자에서 한 번 `nlpsol` 생성 (매 주기 재생성 없음) |
| solver | IPOPT (내부점법 + filter line search), CasADi 3.7.2 |
| 반복 / 시간 | `max_iter` 100, `max_wall_time` 0.08 s |
| 허용 오차 | `tol` = `constr_viol_tol` = `acceptable_tol` = 1e-6, `bound_relax_factor` 0 |
| 사후 검사 | 최대 제약 위반 > 1e-5 → `CONSTRAINT_VIOLATION`, 비유한 값 → `NUMERICAL_FAILURE` |
| 상태 분류 | Solve_Succeeded·Solved_To_Acceptable_Level → SUCCESS, 그 외 INFEASIBLE / MAX_ITERATIONS / SOLVER_TIMEOUT / NUMERICAL_FAILURE (`solver.py:14-23`) |

- warm start(`solver.py:151-172`): 직전 해 (x, u)를 한 칸 앞으로 밀고 마지막 값을 반복한다. 초기화 조건은
  (trajectory, segment) 변경, 위치 점프 > 5 m, 시간 간격 ≤ 0 또는 > 0.5 s, 직전 실패다.
  cold start는 측정 상태를 21번 복제하고 입력 0으로 시작한다.
- 도로 실패 처리(`nmpc_active_node.py:336-345`): solver 실패, |e_y| > 0.6 m 또는 |e_ψ| > 0.25 rad
  (`TRACKING_CORRIDOR`), 7 m/s 초과 직선에서 |e_ψ| > 0.05 rad(`FAST_STRAIGHT_YAW_DIVERGENCE`)이면 중단하고
  독립 gate가 제동한다. 명령은 해의 시간·궤적 ID·제약을 다시 검사한 뒤에만 만든다(`road_control.py:85-122`).
- 주차 실패 처리(`parking.py`): 상태·기준 나이 0.5 s 초과, 기어 불일치, 구간·방향 불일치, solver 실패,
  solve 100 ms 초과는 모두 실패다. 제안(proposal)의 유효시간은 0.15 s다.
- **IPOPT가 주는 것은 국소 최적해다.** 문제는 비볼록(cos, sin, tan, atan2)이며 전역 최적성을 보장하지 않는다.

### 2.4 α 계산 (`nmpc/context.py:94-201`, `configs/context_adaptive_nmpc.yaml`)

입력은 solver가 실제로 쓰는 같은 21노드 horizon이다. 센서·장애물·신호 라벨은 쓰지 않는다.

| 요구도 | 정의 | 0 → 1 구간 |
|---|---|---|
| 곡률 d_κ | horizon 곡률 \|κ\|의 85 백분위수 | 0.005 → 0.065 /m (반경 200 m → 약 15 m) |
| 속도 변화 d_a | \|Δv_ref\|/Δt의 85 백분위수 | 0.15 → 1.05 m/s² |
| 후진 d_r | 후진 구간이면 상수 | 0.35 |
| cusp d_c | 남은 구간 거리(구간 끝이 cusp일 때) | 1.875 m → 0.30 m |

각 정규화 값에는 smoothstep s(z) = z²(3 − 2z)를 적용한다(z는 [0, 1]로 자름). 따라서 끝점 기울기가 0이다.

α_raw = max(d_κ, d_a, d_r, d_c)

α ← clip₀¹( α + clip_{±slew·Δt}( (α_raw − α)(1 − e^{−Δt/τ}) ) )

- 상승: τ = 0.20 s, slew 3.0 /s → Δt = 0.1 s에서 한 단계 계수 0.393, 최대 +0.30
- 하강: τ = 0.80 s, slew 1.5 /s → 계수 0.118, 최대 −0.15
- 시간 역행이나 0.5 s 초과 간격이 생기면 α = 0으로 다시 시작한다(`context_runtime.py`)

가중치(`context.py:221-225`): 7개 가중치 w_i(α) = (1 − α)·low_i + α·high_i

| 가중치 | low (α=0) | Fixed (= α=0.5) | high (α=1) |
|---|---:|---:|---:|
| q_y 횡오차 | 3.2 | 4.0 | 4.8 |
| q_ψ 방향오차 | 2.4 | 3.0 | 3.6 |
| q_v 속도오차 | 1.8 | 2.0 | 2.2 |
| q_a 가속도 | 0.12 | 0.10 | 0.08 |
| r_δ 조향각 | 0.24 | 0.20 | 0.16 |
| q_j 가속도 변화 | 0.07 | 0.05 | 0.03 |
| q_δ̇ 조향 변화 | 0.28 | 0.20 | 0.12 |

- α가 클수록 추종(오차) 가중치는 올라가고 입력·변화 억제 가중치는 내려간다. 즉 어려운 구간에서 더 적극적으로
  추종하고, 쉬운 구간에서는 입력을 더 부드럽게 한다는 설계 의도다. **이 의도가 실제 성능 개선으로 이어지는지는
  반복 비교로만 판단한다.**
- 종단 가중치(8/6/4)와 q_lat(0)은 α와 무관하게 고정이다.
- 모든 low·high 범위는 공학적 초기값이며 최적화·튜닝하지 않았다(설정 파일 주석).
- 11/10 Adaptive 실행 관측(사후 분류, 스케줄러 입력 아님): 평탄 직선 α 평균 0.137, 곡선 0.674, 곡선 진입 0.989,
  주차 후진 0.840, cusp 최댓값 1.0 (`docs/context_adaptive_nmpc.md`)

### 2.5 β와 최종 목표 비용 (`context.py:182-200`, `goal.py:20-58`)

활성 조건(모두 만족): 궤적 ID·구간·horizon 일치, 최종 목표 유효, 현재 구간이 최종 구간, 목표가 horizon 안,
목표 노드 존재, 남은 거리 계산 가능.

β = s((1.50 − d_goal)/(1.50 − 0.50)) · s(margin_t / 0.50 s)

- d_goal: 계획 경로상 최종 목표까지 남은 거리. margin_t: 목표 도달 시각이 horizon 끝보다 얼마나 앞에 있는지.
  두 번째 항은 느린 속도 프로파일에서 목표가 horizon 안으로 들어오는 순간 β가 계단처럼 뛰지 않게 한다.
- 비용은 실제 최종 목표 (x_g, y_g, ψ_g, v_g = 정지)에 대해 **목표가 처음 나타나는 예측 노드 하나**(최소 1)에만
  β·(16·위치² + 12·yaw² + 8·속도²)로 더한다. x₀는 측정 등식이라 의미가 없으므로 노드 0은 쓰지 않는다.
- 기준 경로의 종단 비용(8/6/4)과는 별개다. 기준 종단은 "2 s 뒤 기준점"이고 β 항은 "실제 주차 목표"다.
- 결합 검사(`goal.py:20-58`): 목표·궤적·구간·노드가 어긋나거나 목표 노드 이후가 정지된 목표점이 아니면
  `INVALID_REFERENCE`로 거부한다. β = 0이면 파라미터가 전부 0이 되어 항이 정확히 사라진다.
- **Fixed 모드는 β를 쓰지 않는다**(`context_runtime.py:81-94`: fixed는 solver 기본 가중치, goal 항 없음).
  따라서 Fixed와 Adaptive의 차이는 α 가중치와 β 항 **두 가지가 함께** 다르다. α만 / β만의 효과를 분리하려면
  - α만: Adaptive 가중치 + goal 항 없음
  - β만: Fixed 가중치 + 같은 β·goal 가중치
  두 모드가 추가로 필요하다. 현재 runtime의 `weight_mode`는 `fixed`/`adaptive` 두 가지뿐이며, 추가하면
  source identity가 바뀌어 선행 승인 재수행이 필요하다(보호 대상 변경, Lead 승인 필요).
- 11/10 실행: 도로·신호·Approach·중간 cusp에서 β 최댓값 정확히 0, 첫 활성은 최종 구간 남은 거리 0.600 m,
  최대 β = 1 (`docs/context_adaptive_nmpc.md`)

### 2.6 도로와 후진 주차의 공통 Core

| 항목 | 도로 | 주차 |
|---|---|---|
| solver 객체 | `KinematicNMPC(config, weights)` | 같음 (`scripts/nmpc_parking_runtime.py:27`) |
| 모델·제약·IPOPT | 같음 | 같음 |
| 기준 | Autoware `/planning/trajectory` → ReferenceTrajectory | Hybrid A* 구간별 ReferenceTrajectory |
| 방향 | 전진 | 구간마다 +1/−1, horizon은 한 구간 안에서만 |
| 모델 기준점 | base_link | actor 원점 → 뒷바퀴 축 변환 |
| α/β | 같은 `ContextRuntime` | 같음 (β는 최종 주차 구간에서만 0이 아님) |
| 명령 경로 | Autoware Control → raw converter (NMPC 조향표) | `[throttle, brake, steer, gear]` → interface parking 소유권 |
| 기어·정지 권한 | 없음 | 없음: 감독기가 정지(< 0.08 m/s) → 기어 요청 → 실측 기어 확인 후 다음 구간 해제 |

- 주차 액추에이터(`parking.py:226`): effort = gear × a. 전진·후진 모두 양의 effort가 가속이다.
  CARLA accel/brake 표를 역보간하고, bicycle δ를 안쪽 바퀴 Ackermann 각으로 바꿔 정규화한다. |steer| > 0.85면 거부한다.
- 12/12 Adaptive Actual 재승인: 변속 세 번의 CARLA 실측 속도 0.00033–0.00048 m/s, 주차 인계 뒤 도로 명령 0건
  (`docs/exec-plans/completed/p0_live_reapproval_20261212.md`)

### 2.7 Stock(Autoware)과의 구조 차이

| 항목 | Stock | 이 프로젝트의 NMPC |
|---|---|---|
| 횡방향 | `autoware_mpc_lateral_controller`: 선형화 MPC, QP(OSQP) | 비선형 MPC, IPOPT |
| 종방향 | 별도 PID | 같은 최적화에서 a를 함께 결정 |
| 모델 | kinematics + 조향 1차 지연 τ = 0.27 s | kinematic bicycle, 지연 없음 |
| horizon | 50 × 0.1 s = 5 s | 20 × 0.1 s = 2 s |
| 주차 | 프로젝트 ParkingFollower | 같은 NMPC core |

Stock 값은 설치된 `autoware_launch` 0.52.0의 `config/control/trajectory_follower/lateral/mpc.param.yaml` 기본값이다.
프로젝트 launch·설정에서 이 값을 재정의한 흔적은 grep으로 찾지 못했다.
Stock의 CTE는 기존 최근접점 방식으로 기록됐으므로 NMPC의 선분 투영 CTE와 섞어 비교하지 않는다(공통 평가기가 재계산한다).

### 2.8 계산 시간 (기존 승인 실행, 1회씩)

| 실행 | solve 수 | 평균 / 중앙 / p95 / 최대 (ms) | 출처 |
|---|---|---|---|
| Adaptive Actual 11/10 (도로 588 + 주차 1,146) | 1,734/1,734 | 7.222 / 7.076 / 10.726 / 17.202 | `docs/context_adaptive_nmpc.md` |
| 같은 실행 도로 / 주차 p95 | | 9.536 / 11.010 | 〃 |
| Fixed Actual + Adaptive Shadow 11/10 (shadow) | 1,686/1,686 | 6.662 / 6.743 / 9.251 / 16.864 | 〃 |

- 측정값은 `time.perf_counter()`로 잰 `nlpsol` 호출 시간이다(`solver.py:188-193`). 기준 샘플링, ROS 수신·발행,
  변환기 지연은 포함하지 않는다. 전체 제어 지연과 solver 시간은 다른 값이다.
- 100 ms 주기 대비 최대 17.2 ms였지만, IPOPT의 반복 횟수·시간에 대한 이론적 상한은 없다.
  안전장치는 `max_wall_time` 0.08 s와 실패 시 중단이다.
- 도로 warm start는 기준 trajectory ID가 바뀔 때마다 초기화된다. Autoware planner가 계속 새 궤적을 발행하므로
  12/12 Road FULL(`results/nmpc_active/FULL/20261212T075001_332053Z/control.csv`)에서는 도로 solve 548회 중 277회가
  cold start였다(276회 `TRAJECTORY_OR_SEGMENT_CHANGED`, 1회 `INITIAL`). cold/warm 평균 6.82/6.49 ms, p95 9.72/9.73 ms,
  평균 반복 8.9/7.2회. 주차는 같은 실행에서 1,141회 중 12회만 cold였다. 즉 도로의 "warm start" 효과는 절반 정도의
  solve에만 적용된다(1회 실행 측정값).
- Fixed와 Adaptive의 계산 부하 비교와 반복 횟수 분포는 공통 비교 실험 결과로 따로 보고한다.

### 2.9 확인된 한계와 경계조건

1. **안정성·재귀적 실현가능성 증명 없음.** 종단 집합 제약이나 Lyapunov 기반 종단 비용이 없다. 종단 비용은 일반적인
   가중 오차다. 안정성은 시뮬레이션 실험으로만 확인했다.
2. **속도 한계가 x₀에도 걸린다.** x₀는 측정값 등식인데 v 한계(−1.0…11.11 m/s)도 x₀에 적용된다. 측정 속도가 이
   범위를 벗어나면 문제는 즉시 infeasible이다. 2026-12-15 오프라인 단일 solve로 확인했다:
   측정 +11.05 → SUCCESS, **+11.20 → Infeasible_Problem_Detected**, −0.95 → SUCCESS, **−1.05 → Infeasible_Problem_Detected**.
   승인 실행의 CARLA 실측 범위는 −0.891…9.075 m/s였다(11/10, 12/12 `context.csv`). 후진 여유는 0.11 m/s다.
   속도별 비교에서 11 m/s에 가까운 목표 속도를 쓰면 추종 성능과 무관한 infeasible 중단이 생길 수 있다.
   보호 대상 제약이므로 수정하지 않았다(개선안: x₀ 속도 한계를 빼고 미래 노드는 slack으로 완화. 승인과 재검증 필요).
3. **횡가속도 제한 없음**(q_lat = 0, 제약 없음). 2.2절 참고.
4. **종방향 위치 오차 비용 없음.** 시간 기준 경로에서 뒤처져도 비용은 속도·횡·yaw 오차로만 나타난다.
5. **조향·구동 지연 미모델링.** Stock MPC는 조향 지연을 모델에 넣는다.
6. **가중치·임계값 미튜닝.** α/β 범위와 임계값은 공학적 초기값이다.
7. **clearance 미사용.** 스케줄러는 장애물 여유를 입력으로 쓰지 않는다(`clearance_demand = unavailable`).
   충돌 여유는 Hybrid A*의 swept footprint 검사와 실행 중 감시가 따로 맡는다.
8. **주차 편안함.** 기존 주차 원시 동작 감사의 가속도 RMS 4.06 m/s², jerk RMS 59.9 m/s³는 액추에이터·속도
   프로파일 진동이 남아 있음을 뜻한다. NMPC 명령 자체의 jerk RMS(1.37 m/s³)와 다른 값이다.
9. **수정 전 도로 정지 유지 중 재출발 펄스(2026-12-15 분석).** 이 현상은 Fixed와 Adaptive 모두에서 생긴다.
   아래 수치는 모두 CARLA 시뮬레이션 실측이다(실제 차량 데이터가 아니다). 출처는 Road FULL `control.csv`와 공통
   평가기 observer의 `capture/frames.csv`다. `control.csv`의 throttle/brake는 `/control/command/actuation_cmd`,
   즉 raw converter의 출력 기록이다. CARLA가 실제로 적용한 페달 값은 기록되지 않았다.
   - **수정 전에는 정지 유지 상태가 없었다.** Stock PID는 정지 상태에서 `stopped_acc: -3.4`로 제동을 유지한다
     (autoware_launch `pid.param.yaml`). NMPC 도로 경로에는 이런 정지 상태가 없다. CARLA 실측에서 정지 직후
     NMPC 가속 명령은 0 근처였고, converter 출력 brake는 0이었다.
   - **방향 제약이 양의 가속을 강제한다.** 전진 구간에서는 x₁…x₂₀에 v ≥ 0 제약이 있다. 측정 속도 v₀가 조금이라도
     음수이면 x₁ = v₀ + Δt·a₀ ≥ 0 때문에 **a₀ ≥ −v₀/Δt가 강제된다**. 오프라인 단일 solve에서
     v₀ = −0.02/−0.05/−0.09 m/s일 때 a₀ = 0.2/0.5/0.9 m/s²였다. v₀ = −0.12 m/s에서는 infeasible이었다(a_max = 1).
     Lead의 오프라인 재생(`results/final_comparison/final_review_20261215T0203Z/stop_replay/result.json`)은 실패
     실행의 CARLA 실측 정지 표본 20개를 썼다. 선택 조건은 t ≥ 60 s, 게시된 명령, horizon 기준 속도 모두 0, 측정
     v < −0.001 m/s다. 결과는 다음과 같다.
     - 20/20 표본에서 Fixed와 Adaptive 모두 양의 가속을 냈다.
     - 20/20 모두 하한값 −v₀/Δt 이상이었다.
     - 각 모드 출력이 하한값 ±0.002 m/s² 안에 든 표본은 15/20이었다. 두 모드에서 같은 15건이다.
     - 나머지 5건은 하한보다 최대 0.100 m/s²(Fixed), 0.107 m/s²(Adaptive) 컸다.
     - 두 모드의 최대 출력 차이는 0.007132 m/s²였다.

     이 표본에서는 α의 영향이 작았다. 그렇다고 다른 조건에서도 α의 영향이 없다는 뜻은 아니다.
   - **음의 순간 속도와 구간 누적 변위는 구분해야 한다.** CARLA 실측 20 Hz 전체 프레임(`capture/frames.csv`)을
     보면 정지 중 순간 속도의 부호가 프레임마다 바뀐다(+0.07/−0.02 m/s 등).
     - 순간 변위: 실제로 뒤로 움직인 프레임이 있었다. 크기는 실패 실행에서 프레임당 최대 약 0.7 mm, 오늘 실행
       전체에서 최대 약 1.1 mm였다.
     - 구간 누적 변위: 정지 구간 전체로는 앞으로 이동했다. 실패 실행의 정지 구간에서 진행 방향으로 +0.93 m였다.

     따라서 음의 순간 속도 측정값은 mm 단위의 실제 뒤움직임과 양립하지만, 누적 후퇴를 뜻하지는 않는다. 떨림의
     물리적 원인(PhysX 저속 접지나 서스펜션 반동 등)은 추정이며 확인하지 않았다.
   - **샘플링 위상 때문에 음의 속도가 더 자주 읽힌다.** NMPC는 10 Hz로 샘플하고, 속도는 자세보다 한
     프레임(0.05 s) 늦다. NMPC 속도가 0.05 s 전 프레임 값과 일치한 비율은 964/975와 2272/2370이었다. 이 위상에서
     음의 프레임이 더 자주 선택된 것으로 보인다(해석). 실패 실행의 정지 구간에서 v < −1 mm/s 비율은 프레임 기준 16%,
     NMPC 표본 기준 30%였다.
   - **저속 변환이 펄스를 키운다(인과는 추정).** 기록된 converter 출력(보호 대상 calibration)은 다음과 같다.
     - 정지 상태에서 a = 0.02–0.03 → throttle 0.13
     - a = 0.2–0.33 → throttle 0.46–0.51
     - 그 뒤 NMPC가 −0.1…−0.35를 요구해도 v ≈ 0.35에서 throttle 0.1–0.17

     같은 시간의 CARLA 실측 속도는 0.3–0.44 m/s까지 오른 뒤, converter가 brake를 내면 한 프레임 만에 0이 된다.
     이 주기는 약 1.4 s마다 반복되고, 한 번에 0.15–0.2 m씩 앞으로 간다. "converter 출력이 이 가속·감속의
     원인"이라는 해석은 시간상 일치에 근거한 **추정**이다. 적용된 페달 값은 기록되지 않았고, 페달 단계 응답 시험도
     하지 않았다.

   관측한 4회에서는 RED 정지 시간이 길수록 누적 전진량이 컸다. 표본이 적어 비례 관계로 확정하지는 않는다.
   CARLA 실측 `control.csv` 기준(첫 정지부터 GREEN 또는 종료까지) 결과는 다음과 같다.

   | 실행 | RED 정지 시간 | 펄스 | 정지선까지 거리 (첫 정지 → 최소) |
   |---|---|---|---|
   | 12/12 Fixed Actual PASS (`20261212T074455_304325Z`) | 9.9 s | 6 | 0.931 → **0.023 m** (아슬아슬하게 통과) |
   | 12/12 Adaptive Actual PASS (`20261212T075001_332053Z`) | 2.0 s | 2 | 1.035 → 0.983 m |
   | 12/15 Fixed (`20261215T014633_818134Z`) | 5.7 s | 4 | 0.939 → 0.506 m |
   | 12/15 Adaptive (`20261215T015455_136646Z`) | 7.9 s 이상 | 6 | 0.921 → −0.004 m, **RED 정지선 통과로 실패** |

   CARLA 실측에서 NMPC의 첫 정지 위치는 정지선 앞 0.80–1.04 m다. Stock은 같은 신호에서 1.91 m 앞에 선다.

   현재 근거로 할 수 있는 주장은 다음과 같다.
   - 재출발 펄스는 Fixed와 Adaptive 모두에서 관측됐다.
   - 정지 유지 상태 부재와 방향 제약에 의한 양의 가속은 기록과 코드로 확인한 주요 기여 요인이다.

   반대로 다음은 단정하지 않는다.
   - 이것이 정지선 위반의 유일한 원인이라는 주장. 첫 정지 위치, 정지 시간, converter 응답, CARLA 저속 물리가
     함께 작용할 수 있다.
   - α가 전혀 영향을 주지 않는다는 주장. 위 재생 표본에서 차이가 작았다는 것만 확인했다.

   실패는 Adaptive 실행 1회에서 났다. Fixed 실행은 위반 없이 통과했지만, 정지 시간이 더 짧거나(5.7 s) 정지선
   0.023 m 앞까지 밀렸다(9.9 s).

   12월 15일 수정에서는 도로 명령기에서 전진 정지 참조와 실측 저속을 확인해 제동을 유지했다. Fixed Actual과 Adaptive Actual 모두 2초 RED 정지, GREEN 재출발 및 정밀주차까지 검증했다. 실제 제어 소스는 `ed28d50`이다. [ROS 재현 및 CARLA 증거](adaptive_safety_recovery.md)

### 2.10 예상 질문과 답

**Q1. 왜 dynamic bicycle model이 아닌가?**
A. 주행 속도가 최대 약 9 m/s(승인 실행 CARLA 실측)이고 주차는 1 m/s 이하인 저중속 영역이다. 주차·후진에서는
슬립각 모델이 0 속도 근처에서 수치적으로 불안정하기 쉽다. kinematic 모델은 도로와 후진 주차를 하나의 식으로
다룰 수 있다. 대신 고속 고횡가속 영역에서는 맞지 않으며, 그 영역은 실험 범위가 아니다.

**Q2. 왜 IPOPT인가? 실시간 보장은?**
A. CasADi와 바로 연결되는 범용 NLP solver로, 제약을 정확히(bound relax 0) 다룬다. 실시간 이론 보장은 없고,
0.08 s 시간 제한과 실패 시 정지로 보호한다. 승인 실행 최대 17.2 ms였다. RTI 기반 SQP(acados 등)는 대안이지만
이 프로젝트의 폐루프에는 넣지 않았다. 오프라인 solver 비교는 별도 실험이다.

**Q3. α가 진동하거나 갑자기 바뀌지 않나?**
A. smoothstep으로 연속이고, 상승·하강 시간상수와 변화율 제한이 있다. 한 주기 변화는 최대 +0.30/−0.15다.
11/10 실행에서 가중치 범위 위반·α slew 위반 0건이었다.

**Q4. β와 종단 비용은 무엇이 다른가?**
A. 종단 비용은 2 s 뒤 기준점을 향한다. β 항은 실제 주차 목표 하나만 본다. β는 마지막 구간에서 목표가 horizon에
들어온 뒤에만 켜지고, 도로나 중간 cusp에서는 정확히 0이다.

**Q5. Fixed가 공정한 비교 대상인가?**
A. Fixed 가중치는 Adaptive 범위의 정확한 중간값(α = 0.5)이라 "평균적으로 같은 가중치"에서 출발한다.
단 Fixed에는 β 항이 없으므로 최종 정렬 차이에는 β 효과가 섞인다. 분리 실험은 2.5절의 추가 모드가 필요하다.

**Q6. 후진할 때 yaw를 뒤집나?**
A. 뒤집지 않는다. ψ는 항상 차체 heading이고 v의 부호가 방향을 나타낸다. 미래 상태에 v ≤ 0 제약을 건다.

**Q7. NMPC가 기어를 바꾸나?**
A. 바꾸지 않는다. NMPC는 한 구간 안에서 가속도·조향만 제안한다. 정지, 기어 요청, 실측 기어 확인, 다음 구간 해제는
감독기와 interface 소유권 로직이 한다.

**Q8. 수렴하지 않으면?**
A. 명령을 만들지 않고 중단한다. 도로는 독립 gate가 제동하고(명령 나이 0.15 s, gate timeout 0.3 s),
주차는 proposal 유효시간 0.15 s와 interface 0.75 s 명령 없음 제동이 있다. 다른 controller로 자동 전환하지 않는다.

**Q8-1. RED 신호에서 NMPC 차량이 조금씩 앞으로 움직인 이유는?**
A. 확인된 주요 기여 요인은 2.9절 9항에 정리했다. 유일한 원인이라고 단정하지는 않는다.
- **확인한 것:**
  - 당시 도로 명령기에는 정지 유지 상태가 없었다. 정지 직후 converter 출력 brake가 0으로 떨어졌다.
  - CARLA 실측 순간 속도는 프레임마다 부호가 바뀌며 떨리고, 10 Hz 샘플링에서 음의 값이 자주 읽힌다.
  - 음의 속도는 전진 방향 제약 v₁ ≥ 0 때문에 양의 가속 하한을 만든다. 오프라인 재생에서 20/20 표본이 두 모드
    모두 양의 가속이었고, 두 모드의 최대 차이는 0.007 m/s²였다.
- **추정인 것:** 저속 converter 출력(throttle 0.46–0.51)이 재출발 펄스를 키웠다는 인과.
- **위치:** 순간적으로 mm 단위 뒤움직임은 있었지만 정지 구간 전체로는 앞으로 이동했다.
- **관측 범위:** 펄스는 Fixed와 Adaptive 모두의 CARLA 실행에서 관측됐다. 12/12 Fixed 승인 실행은 정지선 0.023 m
  앞까지 밀렸고, 12/15 Adaptive 실행 1회는 정지선을 넘어 실패했다. α의 영향을 완전히 배제하지는 않는다.
- **수정 후 결과.** 새 Adaptive 복구 실행의 RED 정지 표본 20개에서 발행 가속도는 −1 m/s²였고, 인접 CARLA 프레임에서 스로틀은 모두 0이었다. 정지선 최소 여유는 0.868 m였다. [명령·페달 대조](adaptive_safety_recovery.md)

**Q9. 왜 horizon이 2 s인가?**
A. 0.1 s × 20 단계로 계산 시간을 주기 안에 유지하는 공학적 선택이다. horizon은 구간 끝을 넘지 않으므로 주차에서는
cusp 앞에서 자동으로 정지 목표가 된다. 다른 길이와의 비교는 하지 않았다.

---

## 3부. 관련 문헌과 차별점

### 3.1 근거 문헌

아래 표의 기본 문헌은 서지 정보를 원문과 대조하지 않았다. 표 아래의 가중치 적응 MPC 문헌(Tang et al.)만 Lead와
이 문서 작성자가 원문 페이지에서 확인했다(2026-12-15).

| 주제 | 문헌 | 이 프로젝트에서의 역할 |
|---|---|---|
| Kinematic bicycle | R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012 | 모델 식 |
| kinematic vs dynamic MPC | J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, "Kinematic and dynamic vehicle models for autonomous driving control design," IEEE IV, 2015 | 저속 영역에서 kinematic 모델 선택 근거 |
| MPC 이론 | J. B. Rawlings, D. Q. Mayne, M. M. Diehl, *Model Predictive Control: Theory, Computation, and Design*, 2nd ed., Nob Hill, 2017 / D. Q. Mayne et al., "Constrained model predictive control: Stability and optimality," Automatica 36(6), 2000 | 종단 조건 없는 이 설계에 안정성 보장이 없다는 판단 근거 |
| 다중 슈팅 | H. G. Bock, K. J. Plitt, "A multiple shooting algorithm for direct solution of optimal control problems," IFAC World Congress, 1984 | 이산화 방식 |
| CasADi | J. A. E. Andersson, J. Gillis, G. Horn, J. B. Rawlings, M. Diehl, "CasADi: a software framework for nonlinear optimization and optimal control," Math. Prog. Comp. 11, 2019 | 기호 모델링 |
| IPOPT | A. Wächter, L. T. Biegler, "On the implementation of an interior-point filter line-search algorithm for large-scale nonlinear programming," Math. Programming 106(1), 2006 | NLP solver |
| 실시간 NMPC | M. Diehl et al., "Real-time optimization and nonlinear model predictive control of processes governed by differential-algebraic equations," J. Process Control 12(4), 2002 / R. Verschueren et al., "acados," Math. Prog. Comp. 14, 2022 | 대안(RTI/SQP) 비교 시 참고 |
| MPC 조향 | P. Falcone, F. Borrelli, J. Asgari, H. E. Tseng, D. Hrovat, "Predictive active steering control for autonomous vehicle systems," IEEE TCST 15(3), 2007 | 차량 NMPC 선행 사례 |
| 주차 경로 | D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, "Path planning for autonomous vehicles in unknown semi-structured environments," IJRR 29(5), 2010 / J. A. Reeds, L. A. Shepp, Pacific J. Math. 145(2), 1990 | Hybrid A*, 전후진 경로 |

**가중치 적응 MPC 선행연구.** X. Tang, L. Shi, B. Wang, A. Cheng, "Weight Adaptive Path Tracking Control for
Autonomous Vehicles Based on PSO-BP Neural Network," *Sensors* 23(1), 412, 2023, doi:10.3390/s23010412
(<https://www.mdpi.com/1424-8220/23/1/412>).

- **선행연구의 방법:**
  - 측정한 차량 속도와 도로 곡률을 입력으로, 오프라인 학습한 PSO-BP 신경망이 MPC 가중치를 온라인으로 산출한다.
    대상은 선형 시변 MPC(횡방향 경로 추종)의 횡오차 가중치 λy다.
  - 적응은 곡률 1/1000–1/30 /m, 속도 30–70 km/h 범위에서만 한다.
  - Prescan–CarSim–Simulink 시뮬레이션과 실차 주행으로 검증했다.
- **이 프로젝트와의 차이:**
  - α는 학습 없는 규칙식이다. smoothstep 요구도에 시간상수와 변화율 제한을 둔다.
  - α의 입력은 측정 속도가 아니라 **기준 경로** horizon의 곡률, 속도 변화, 후진, **cusp** 요구도다.
  - 가중치 하나가 아니라 가중치 집합 전체를 유계 볼록 보간한다.
  - 실제 최종 주차 목표(**실제 종단**)에 대한 비용을 별도 β 규칙식으로 분리했다.
  - 비선형 NMPC 하나(CasADi/IPOPT)로 도로 주행과 다중 cusp 후진 주차를 함께 처리한다.
  - 검증은 CARLA 시뮬레이션뿐이며 실차 실험은 없다.
- **말할 수 있는 범위:**
  - "가중치 적응 MPC" 자체는 새로운 것이 아니다. 이 프로젝트의 기여는 위 설계 조합과 CARLA 통합 검증이다.
  - 위 비교는 논문에 적힌 범위(입력, 대상 가중치, 제어기 종류)에 대한 것이다. 두 방법의 성능을 비교하지는 않았다.

### 3.2 설계상 차별점 (새로움이 아니라 이 시스템의 선택)

1. **하나의 NMPC core로 도로 주행과 다중 cusp 후진 주차를 처리한다.** 구간별 방향 부호 제약, 구간 경계에서 끝나는
   horizon, 구간 변경 시 warm start 초기화로 처리하며 모델과 solver는 바꾸지 않는다.
2. **α는 기준 경로에서만 계산한다.** 학습이나 실측 오차 피드백을 쓰지 않아 결정적이고 재현할 수 있다. 가중치는 항상
   유계 볼록 보간 범위 안이며, Fixed는 그 중간값이다.
3. **β는 실제 최종 목표에 대한 별도 비용으로 분리했다.** 기준 종단 비용과 섞지 않고, 엄격한 결합 검사를 통과할 때만
   노드 하나에 적용한다.
4. **안전 권한 분리.** solver는 기어·정지·소유권을 결정하지 않는다. 명령 유효시간, 단일 writer, 정지 후 변속,
   실측 기어 확인은 기존 감독기가 유지한다.
5. **증거 기반 승인.** 소스 identity(v2)로 실행한 코드와 승인 증거를 묶는다. 실패 기록도 보존한다.

### 3.3 발표에서 하면 안 되는 주장

- "Adaptive가 Fixed/Stock보다 우수하다" → 공통 평가기 반복 비교 결과가 나오기 전에는 말하지 않는다. 승인 실행 1–2회는 비교 실험이 아니다
- "가중치 적응 MPC를 처음 제안했다", "Tang et al.보다 성능이 좋다" → 선행연구가 있고(3.1), 성능 비교는 하지 않았다
- "안정성이 보장된다", "실시간이 보장된다" → 증명하지 않았다
- "α/β 각각의 효과" → 분리 실험이 없다(2.5절)
- "주차가 부드럽다" → 원시 동작 jerk가 크다(2.9절 8)
- "NMPC가 신호 정지를 안정적으로 유지한다" → 정지 중 재출발 펄스와 RED 정지선 통과 실패가 있다(2.9절 9)
- "RED 위반의 원인은 정지 유지 부재 하나뿐이다", "α는 RED 위반과 무관하다", "Adaptive 때문에 위반했다" → 셋 다 단정할 근거가 없다. 확인된 것은 주요 기여 요인과 재생 표본 20개에서 모드 간 차이가 작았다는 것(최대 0.007132 m/s²)뿐이다(2.9절 9)
- "정지 중 차가 뒤로 밀렸다" 또는 "전혀 뒤로 움직이지 않았다" → mm 단위의 순간 뒤움직임은 있었고, 정지 구간 누적으로는 전진했다(2.9절 9)
- "다른 PC에서 Docker로 재현된다" → 이미지 빌드부터 미검증이다(`docker/README.md`)
