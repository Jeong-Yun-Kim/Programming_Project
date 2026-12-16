# Town05 통합 NMPC 기술 명세와 검증 결과

12월 17일 발표 기준. 한 개의 비선형 예측 모델로 도로와 주차에서 **부호 속도와 물리 차체 방향을 유지하며 가속도와 조향을 함께** 선택한다. 도로 회전에서 확인한 횡오차 감소, 그때 증가한 명령 jerk, 동일 상태에서 확인한 β의 예측 효과는 각각 다른 증거다. [발표 질문과 답](final_nmpc_qa.md) · [발표용 그림과 재현 절차](studies/final_nmpc/README.md) · [시행별 표](studies/nmpc_ablation/tables/runs.csv)

## 1. 연구 목표와 비교군

Stock 도로 경로는 Autoware의 선형화 횡방향 MPC와 별도 종방향 PID를 사용한다. Stock 설치 설정은 OSQP, 기구학 모델, 축거 2.79 m, 조향 1차 지연 0.27 s, 예측 50단계다. Stock 주차는 이 프로젝트의 기존 parking follower가 담당한다. Fixed와 Adaptive는 같은 NLP·입력 한계·차량·감독기를 사용한다. 도로 NMPC 실행기는 조향 변환기도 steer map 피드포워드와 비례 피드백($k_p=1$)으로 교체한다. Stock→Fixed에는 모델·최적화·명령 변환의 차이가 함께 들어간다. 비용 정책의 비교에는 변환기와 모델을 공유하는 Fixed와 Adaptive를 쓴다. NMPC를 선택한 이유는 비선형 조향, 부호 속도, 최종 자세를 한 목적함수에서 다루기 위해서다. Stock도 같은 임무를 완주했다. [실행기의 변환기 교체](../scripts/run_nmpc_active.py#L226) · [조향 보정 설정](../configs/nmpc_actuator.yaml) · [Stock 구성](presentation_nmpc.md) · [세 모드 실제 비교](adaptive_safety_recovery.md)

## 2. 상태, 입력과 좌표

상태 $z=[X,Y,\psi,v]^\top$는 ROS map 평면 위치(m), 차체 물리 yaw(rad), 부호 종속도(m/s)다. 입력 $u=[a,\delta]^\top$는 부호 가속도(m/s²), 자전거 모델의 전륜 조향각(rad, 좌측 양수)이다. 후진에서는 $v<0$이므로 같은 조향의 yaw 변화 방향이 바뀐다. yaw를 뒤집지 않는다. 예측 궤적은 매 solve의 가설값이며, 다음 solve의 초기 상태에는 신선도 검사를 통과한 관측을 넣는다. 도로는 허용 나이 0.5 s 이내의 상태를 현재 시각까지 전파하는 지연 보상 없이 사용한다. [model.py의 step·tracking_errors](../ros2_ws/src/project_support/project_support/nmpc/model.py#L9)

- 도로는 odometry의 actor origin과 같은 기준의 계획 궤적을 그대로 넣는다. 후륜축 식을 이 기준에 적용하는 것은 근사다. 주차는 actor origin에서 경로를 투영하고 스케줄러를 계산한 뒤, 차체와 참조 및 실제 목표를 후륜축 좌표로 옮겨 푼다. 후륜축 위치는 $p_r=p_o-l_r(\cos\psi,\sin\psi)$다. 속도·차체 yaw는 유지한다. [도로 solve](../ros2_ws/src/project_support/project_support/nmpc_active_node.py#L305) · [주차 변환](../ros2_ws/src/project_support/project_support/nmpc/parking_coordinates.py#L10) · [HybridAStar.axle](../ros2_ws/src/project_support/project_support/hybrid_astar_parking.py#L195)
- 기하적 참조의 도로 공급자는 Autoware planner다. 주차는 Hybrid A*의 방향 있는 경로와 속도 프로파일을 사용한다. horizon은 현재 segment에 묶여 있고 끝점을 지나면 거기서 정지 참조를 유지한다. [sample_horizon과 remaining_to_goal](../ros2_ws/src/project_support/project_support/reference_trajectory.py#L344)

## 3. 연속 모델, 실제 이산화와 예측 시간

$$
f(z,u)=\left(v\cos\psi,\ v\sin\psi,\ \frac{v}{L}\tan\delta,\ a\right)^\top,\qquad \dot z=f(z,u).
$$

코드에서 실제 동역학 등식은 **전진 Euler** $z_{k+1}=z_k+h f(z_k,u_k)$다. 즉 위치와 yaw에는 현재 노드의 $v_k,\psi_k,\delta_k$를 쓰고, $v_{k+1}=v_k+h a_k$다. 다음 노드 속도를 이번 위치 갱신에 쓰지 않는다. $L=2.8605$ m, $h=0.10$ s, $N=20$이므로 상태 21개, 입력 20개, 2.0 s를 내다본다. CARLA 동기 물리 프레임은 0.05 s, 명목 최적화 주기는 0.10 s다. 호스트 지연·주차 명령 갱신 때문에 항상 정확히 두 프레임마다 새 명령이 적용된다고 해석할 수 없다. [숫자형·CasADi 이산식](../ros2_ws/src/project_support/project_support/nmpc/model.py#L9) · [차량 설정](../configs/carla.yaml) · [최적화 설정](../configs/nmpc_shadow.yaml)

도로는 0.10 s의 steady-clock 타이머로 풀고, 주차는 시뮬레이션 시간이 0.099 s 이상 진행되거나 감독 상태가 전환되거나 기존 명령의 벽시계 경과시간이 0.10 s에 도달하면 다시 푼다. 모델의 시간 간격과 호스트에서 계측한 콜백 간격은 각각 기록해야 한다. [도로 타이머](../ros2_ws/src/project_support/project_support/nmpc_active_node.py#L113) · [주차 갱신 조건](../scripts/nmpc_parking_runtime.py#L117)

## 4. 실제 최적화 문제

각 주기의 입력은 측정 상태 $\hat z$, 같은 segment의 참조 $r_k=(X^r_k,Y^r_k,\psi^r_k,v^r_k)$, 직전 입력 $u_{-1}$, 비용 파라미터다. 위치 오차 $d_k=(X_k-X^r_k,Y_k-Y^r_k)$에 대해

$$
e_{y,k}=-\sin\psi^r_k\,d_{k,x}+\cos\psi^r_k\,d_{k,y},\quad e_{\psi,k}=\operatorname{atan2}(\sin(\psi_k-\psi_k^r),\cos(\psi_k-\psi_k^r)),\quad e_{v,k}=v_k-v_k^r .
$$

$D u_k=(u_k-u_{k-1})/h=(j_k,\omega_k)$, $b_k=v_k^2\tan(\delta_k)/L$로 쓴다. 한 solve 동안 같은 $w$를 모든 stage에 사용한다. 합에 별도의 $h$ 승수는 없다. $z_0$가 측정값에 고정되므로 $k=0$의 세 추종 오차항은 최적화 중 상수다. 첫 입력의 크기와 변화율은 여전히 비용에 들어간다.

$$
\begin{aligned}
\min_{z_{0:N},u_{0:N-1}} J
={}&\sum_{k=0}^{N-1}\left(q_y e_{y,k}^2+q_\psi e_{\psi,k}^2+q_v e_{v,k}^2+q_a a_k^2+r_\delta\delta_k^2+q_j j_k^2+q_\omega\omega_k^2+q_b b_k^2\right)\\
&+8e_{y,N}^2+6e_{\psi,N}^2+4e_{v,N}^2\\
&+\beta\left(16\|p_m-p_g\|^2+12\,\operatorname{wrap}(\psi_m-\psi_g)^2+8(v_m-v_g)^2\right).
\end{aligned}
$$

마지막 줄은 유효한 목표 노드 $m$이 있을 때만 적용한다. $q_b=0$이므로 횡가속도 항은 식을 구성하는 코드에는 있고 현재 실행 비용에는 기여하지 않는다. 참조 종단 비용은 매 solve에서 $N$에 작용한다. β 항은 **지정된 하나의 목표 노드**에 2차원 위치 오차 전체를 더한다. $m=N$일 때도 두 비용이 각각 적용된다. 차체 종방향 위치 오차는 일반 추종 비용에 독립 항으로 들어가지 않는다. [solver._build의 오차·비용·mask](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L47) · [GoalPrecision.parameters](../ros2_ws/src/project_support/project_support/nmpc/goal.py#L20)

|제곱하는 양 (단위)|α=0 끝값|Fixed|α=1 끝값|다른 조건이 같을 때 가중치를 올리면|
|---|---:|---:|---:|---|
|횡오차 (m)|3.2|4|4.8|횡방향 이탈을 더 비싸게 평가|
|방향 오차 (rad)|2.4|3|3.6|차체 헤딩 정렬에 더 큰 비용|
|속도 오차 (m/s)|1.8|2|2.2|부호 속도 오차를 더 억제|
|가속도 (m/s²)|0.12|0.10|0.08|가감속 크기 억제|
|조향각 (rad)|0.24|0.20|0.16|큰 타이어각 억제|
|명령 jerk (m/s³)|0.07|0.05|0.03|직전 입력 대비 급한 가속 변경 억제|
|명령 조향률 (rad/s)|0.28|0.20|0.12|급한 조향 변경 억제|
|참조 종단 횡·yaw·속도 (m, rad, m/s)|8/6/4|8/6/4|8/6/4|호라이즌 끝의 참조 오차 억제|
|목표 노드 평면·yaw·속도 (m, rad, m/s)|16/12/8 × β|미적용|16/12/8 × β|지정 목표에서의 예측 오차 억제|

끝값 두 개 중 작은 값과 큰 값이 각 가중치의 하한·상한이다. 서로 다른 물리 단위를 제곱한 항의 계수이므로 숫자 크기만으로 중요도를 비교할 수 없다. 실제 응답은 다른 항·제약·액추에이터와 함께 결정된다. [고정 계수](../configs/nmpc_shadow.yaml) · [적응 범위와 목표 계수](../configs/context_adaptive_nmpc.yaml)

## 5. NLP의 등식·부등식과 외부 안전조건

|적용 위치|실제 조건|
|---|---|
|NLP 등식|$z_0=\hat z$ 및 20개 Euler 전이. 총 84개 스칼라 등식|
|NLP 상태 범위|모든 노드에서 $-1.0\le v_k\le11.11$ m/s. $k\ge1$에서는 전진 $v_k\ge0$, 후진 $v_k\le0$. 측정 $v_0$에는 전역 한계만 적용|
|NLP 입력 범위|$-1\le a_k\le1$ m/s², $\lvert\delta_k\rvert\le0.70$ rad|
|NLP 입력 변화|$\lvert\delta_k-\delta_{k-1}\rvert/h\le0.6981317$ rad/s (40°/s), 직전 입력→첫 입력 포함. 제약 20개|
|Soft cost|가속도 변화량/시간은 jerk 비용. jerk에 별도 hard bound가 없다. 참조 종단 비용 및 목표 비용도 허용오차를 강제하는 등식이 아니다|
|외부 planner·감독기|경로·차체 footprint 충돌 검사, 신호/정지선, 정지 인계, 소유권·명령 lease, 수신 신선도, 정지 후 실측 기어 확인, PARKED와 최종 합격 판정|

변속 감독기는 브레이크를 유지하며 속도 <0.08 m/s 상태가 0.3 s 이어진 뒤 기어를 요청하고 피드백 일치를 0.2 s 확인한다. 목표의 HOLD 진입과 최종 인수는 다른 시점이다. NMPC active의 최종 인수에는 위치 ≤0.25 m, yaw ≤1°, 속도 ≤0.05 m/s, 측정 주행의 보수적 clearance >0.50 m가 필요하다. 연구 목표 0.10 m는 별도 성능 목표다. [변속·목표 감독](../ros2_ws/src/project_support/project_support/parking_control.py#L75) · [실행 인수](../scripts/run_parking.py#L668)

측정이 전역 속도 한계 밖이면 초기 등식과 모순될 수 있다. 정지 중 미세한 음수 전진 속도는 $v_1\ge0$ 때문에 $a_0\ge-v_0/h$를 유발할 수 있다. RED 복구 시 solver를 계속 검증하면서 외부 도로 정지 유지기가 완전 정지 참조와 $|v|<0.05$ m/s에서 종방향 발행을 $v=0,a=-1$로 유지하도록 구현했다. 첫 이동 참조에 해제한다. [NLP bounds](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L100) · [방향 적용](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L173) · [RoadStopHold](../ros2_ws/src/project_support/project_support/nmpc/road_control.py#L92) · [RED 복구 로그 분석](adaptive_safety_recovery.md)

## 6. α 계산과 적용

$S(x)=z^2(3-2z),\ z=\operatorname{clip}(x,0,1)$로 둔다. 다음 네 요구도는 **동일 참조 horizon 한 개**에서 계산한다. $P_{85}$는 정렬된 표본 간 선형 분위수다.

$$
\begin{aligned}
d_\kappa&=S((P_{85}(|\kappa_{0:20}|)-0.005)/0.060),\\
d_a&=S((P_{85}(|v^r_{i+1}-v^r_i|/h)-0.15)/0.90),\\
d_R&=0.35\,\mathbf{1}_{\rm reverse},\qquad
d_C=S((1.875-s_C)/1.575)\quad\text{(cusp가 있을 때)},\\
\alpha_{\rm raw}&=\max(d_\kappa,d_a,d_R,d_C).
\end{aligned}
$$

곡률 단위는 m⁻¹, 요구 가속도는 m/s², $s_C$는 현재 세그먼트 끝 cusp까지 남은 호 길이(m)다. cusp가 없으면 $d_C=0$이다. 기록되는 preview Δv 범위나 절대 저속·장애물 여유는 이 max에 들어가지 않는다. 필터의 유효 간격을 $d$라 하면

$$
\alpha^+=\operatorname{clip}_{[0,1]}\!\left(\alpha+\operatorname{clip}_{[-rd,rd]}
[(\alpha_{\rm raw}-\alpha)(1-e^{-d/\tau})]\right),\quad
w_i=(1-\alpha^+)w_i^{(0)}+\alpha^+w_i^{(1)}.
$$

상승은 $(\tau,r)=(0.20\,s,3.0/s)$, 하강은 $(0.80\,s,1.5/s)$다. 급한 기동에 빨리 반응하고, 요구가 낮아질 때 명령 비용이 튀는 것을 줄이려는 설계다. 첫 간격은 $h$, 이후 경과시간은 $[10^{-9},h]$ s로 제한한다. 역행 또는 0.5 s 초과 시 α를 0에서 새로 시작한다. 21개 노드에 서로 다른 α를 주는 구조가 아니다. [특징과 필터](../ros2_ws/src/project_support/project_support/nmpc/context.py#L94) · [보간](../ros2_ws/src/project_support/project_support/nmpc/context.py#L221) · [주기 처리·실제 적용값](../ros2_ws/src/project_support/project_support/nmpc/context_runtime.py#L42)

R2/A 첫 시행의 57.45 s와 57.55 s에서 곡률 요구도는 0, 참조 속도 변화 요구도는 0.99151이었다. 초기 α=0에 위 식을 두 번 적용하면 0.300000, 0.572089로 로그와 일치한다. 첫 갱신에는 상승률 제한, 두 번째 갱신에는 지수 필터가 작용했다. [적용 가중치와 입력 요구도](studies/final_nmpc/data/alpha.csv)

## 7. β 계산과 주차 목표

경로·투영·horizon의 trajectory ID, segment 및 재샘플한 점들이 일치해야 한다. 유효한 FinalGoal, 실제 최종 segment, 정지 목표가 horizon 안에 있다는 조건이 모두 필요하다. 목표로 clamp된 첫 노드를 $m$으로 삼고, 이미 0번이 목표이면 측정 등식 다음인 1번을 쓴다. 모델용 목표는 해당 frame·segment에 묶이고, 그 노드 이후 참조가 정지·비cusp이며 목표 위치(1 µm), yaw(1 µrad), 목표 속도와 일치하는지 확인한다.

$$
\beta=\mathbf{1}_{\rm gate}\, S((1.50-s_g)/1.00)\,
 S(\max(0,t_{\rm proj}+Nh-t_{\rm end})/0.50).
$$

$s_g$는 참조 전체의 남은 호 길이(m), 마지막 인자는 horizon이 목표 시간보다 얼마나 여유 있게 넘어섰는지(s)다. 한계 바로 안에서는 거리가 짧아도 β가 작을 수 있다. β는 과거 값을 유지하지 않는다. 2413 RED, 도로→주차 접근, 중간 변속 정지에는 최종 주차 목표가 결속되지 않아 β=0이다. F는 고정·목표 비용 없음, A는 일곱 가중치 보간만, B는 고정·조건부 목표 비용, AB는 둘 다 사용한다. 로거의 스케줄러 β, 후보 β, 실제 적용 actual_beta는 구별한다. [끝점 일치 검증](../ros2_ws/src/project_support/project_support/reference_trajectory.py#L165) · [시간·거리 램프](../ros2_ws/src/project_support/project_support/nmpc/context.py#L182) · [실험 모드](../experiments/nmpc_ablation/policy.py)

재생 원본 4개에서 양수 게이트가 처음 기록된 최종 FOLLOW 표본의 남은 경로 길이는 0.559–0.608 m였다. 그 시점의 거리 램프는 이미 0.967–0.990인데 두 램프의 곱은 0.0025–0.1578이었다. 이 표본에서는 목표가 2 s 예측창에 들어온 시간 여유가 초기 β를 제한했다. P1/A actual의 첫 네 표본에서 남은 길이 0.608, 0.534, 0.461, 0.386 m에 대응하는 게이트 β는 0.0025, 0.3141, 0.8795, 1.0000이었다. 이 A 모드는 목표 비용을 적용하지 않았다. 원본당 6–12개 표본은 게이트가 열린 횟수다. 실제 적용 여부는 실행 모드에 달려 있다. [원본별 경로 거리·게이트·비용 β](studies/final_nmpc/data/replay.csv)

## 8. 실시간 실행과 책임 범위

1. CasADi가 프로젝트에서 정의한 상태 84개·입력 40개, 총 124개 결정변수의 식을 한 번 구성한다. 매 주기에 측정 상태, 21개 참조, 직전 입력, 11개 계수, 목표 파라미터·노드 마스크로 수치 문제를 갱신한다. IPOPT가 비선형 문제를 푼다. 경로 투영, 비용·제약 설계, 초기값·해 검증과 명령 매핑은 프로젝트 코드다. [문제 구성](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L39)
2. 최초에는 모든 노드에 측정 상태를 복제하고 입력은 0이다. 직전 성공 시 상태·입력열을 한 칸 밀고 마지막 값을 반복한다. primal 초기 추정만 전달한다. 경로/세그먼트 변경, 위치 점프 >5 m, 시각 역행·중복 또는 >0.5 s, 직전 실패에는 초기화한다. 도로 참조 ID에는 헤더 시각이 들어간다. 12월 12일 FULL 도로 기록에서는 548회 중 277회가 cold start였고 이 중 276회가 궤적 또는 세그먼트 ID 변경으로 기록됐다. [도로 ID 생성](../ros2_ws/src/project_support/project_support/reference_adapters.py#L156) · [기존 실행 집계](presentation_nmpc.md) · [solve](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L151)
3. 최대 100회 반복, IPOPT wall time 설정 0.08 s, tol $10^{-6}$. 이 시간 옵션은 backend에 전달된다. 노드가 계측한 콜백 시간에는 NLP 호출 이외의 작업도 포함된다. 명령 도달과 만료는 별도 gate가 감시하므로 80 ms를 종단간 보장 시간으로 해석할 수 없다. 성공 또는 acceptable backend 상태여도 목적값·해·제약이 유한하고 최대 위반이 $10^{-5}$ 이하여야 성공이다. 실패한 제어 해 발행을 차단하고 외부 gate·감독기가 정지·복원을 수행한다. [상태 분류](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L14) · [사후 검사](../ros2_ws/src/project_support/project_support/nmpc/solver.py#L188)
4. 도로의 직전 입력은 최종 gate의 가속도·조향 명령 피드백이다. 통상 첫 $a_0,\delta_0$를 쓰며 속도 필드는 **다음 참조 속도**다. 주차 active는 이전 발행 NMPC 입력 또는 정지 초기값·측정 조향을 사용한다. 연속 FOLLOW·같은 방향 segment에서만 실제 주차 명령을 내고 변속·HOLD에서는 감독기가 제동한다. $a$는 기어 방향을 곱한 effort로 바뀌고 보정표가 이를 throttle/brake로 변환한다. [도로 명령](../ros2_ws/src/project_support/project_support/nmpc_active_node.py#L309) · [주차 입력](../scripts/nmpc_parking_runtime.py#L95) · [주차 보정](../ros2_ws/src/project_support/project_support/nmpc/parking.py#L223)
5. 솔버 시간은 Python이 NLP backend를 호출해 반환받는 벽시계 시간이다. 도로 cycle 작업 시간, callback 사이 주기, 외부 관측기의 같은 stamp 제안→gate 수신 시차는 서로 다른 구간이다. 후자는 실제 페달 적용의 end-to-end 지연이 아니다. [시간 계측](../ros2_ws/src/project_support/project_support/nmpc_active_node.py#L233) · [리허설 시계열 표](studies/final_nmpc/data/timing.csv)

## 9. 실험으로 확인한 이득과 대가

|조건과 분모|관측 결과|이 자료로 답할 수 있는 범위|
|---|---|---|
|공통 평가, 등록 블록 1개, Stock/F/AB 각 1회 완주|도로 CTE RMSE 0.2050 / 0.0907 / 0.0887 m. 주차는 0.0385 / 0.0728 / 0.0735 m. 최종 위치 0.1982 / 0.1778 / 0.1902 m|도로 추종과 주차 추종의 순위가 다르다. 준비 실패와 pilot은 완주 오차 분모에서 제외|
|R1 20 m, F 2/2, A 1/2|CTE 평균 0.340 / 0.302 mm. A의 다른 1회는 출발 승인 전 중단|출발 가속이 커 직선에서도 α 평균 0.973. 유효한 짝 1개|
|R2 동일 경로 85 m, F·A 각 2/2|내부 CTE 0.12556 → 0.11949 m (−6.1 mm), 측량 경로 CTE 0.1821 → 0.1750 m. yaw RMSE 평균 2.028 → 2.058°, 속도 RMSE 0.2544 → 0.2711 m/s|실시간 궤적 기준 및 고정 경로 기준에서 횡오차가 작아졌다. R1과 첫 20 m가 겹치며 R3 독립 속도 조건은 미실행|
|같은 R2 네 실행|명령 jerk 0.883 → 1.130 m/s³(+28%), 실측 조향률 0.0230 → 0.0287 rad/s(+25%), 실측 가속도 차분 jerk 6.56 → 5.95 m/s³. 솔버 p95 평균 9.59 → 8.26 ms|모드당 2회. R1/F 안에서도 p95 8.57–10.03 ms. 일반적인 연산 우위나 승차감 우위는 미확정|
|주차 actual 16개 계획, 3개 시도|P1/A만 주차 진입·완료. 3회 안전 변속, 충돌·중첩 0, 최종 0.17882 m / 0.07013°. P1/F는 도로 freshness, P2/AB는 서버 기동 SIGSEGV|주차 폐루프 A−F, AB−B, B−F, AB−A 및 상호작용을 산출할 완전한 짝 0개|
|동일 상태 재생, F로 주차한 3회와 A로 주차한 1회에서 42개 상태 × 4모드|168/168 성공. B−F 예측 위치 오차 약 −2.97~−4.43 cm. AB−A도 −2.97~−4.44 cm. 실제 적용 arm의 첫 가속도와 로그 잔차 최대 $1.31\times10^{-7}$ m/s² 이하|목표 비용이 직접 줄이려는 예측 오차. 42개 인접 상태를 독립 주행으로 셀 수 없다|

R2 A의 시간 가중 평균 α는 0.899였다. Fixed의 보간 중간값 0.5를 넘은 주기는 첫 블록 191/192개, 둘째 192/193개였다. 두 번 모두 0.5 미만은 출발 첫 주기 하나였고, 낮은 α 영역을 지속해서 시험한 구간은 없었다. 선형 보간식에서 평균 $q_y\approx4.638,\ q_j\approx0.0340,\ q_\omega\approx0.136$으로, Fixed의 4/0.05/0.20보다 횡오차 비용이 크고 입력 변화 벌점이 작다. 관측된 횡오차-명령 jerk 절충과 방향이 맞는다. 일곱 계수가 함께 움직이고 높은 고정 가중치 대조군이 없어 어느 한 항 또는 **적응의 시간 변화 자체**가 원인이라고 특정할 수 없다. 실제 적용한 일곱 가중치와 입력 요구도는 두 A 실행의 매 발행 주기에 대해 보존했다. [R2 원표](studies/final_nmpc/data/road.csv) · [가중치 시계열](studies/final_nmpc/data/alpha.csv) · [공식 비교](studies/final_nmpc/data/comparison.csv)

β는 예측 위치 오차에 선명한 영향을 주었지만 다른 성분도 확인해야 한다. P2/AB shadow에서 실제 F가 만든 12개 상태를 재생하면 F→B의 목표 노드 평균 절대 yaw 오차는 0.2231→0.2218°, 평균 부호 속도 오차는 −0.0864→−0.0771 m/s, 평균 첫 가속도는 0.1369→0.1337 m/s², 평균 첫 조향은 0.00671→0.00666 rad다. B의 평균 목표 비용은 0.2824, F는 0이다. P1/A 후보 원본 6개에서는 B의 yaw 오차가 소폭 증가했다. 이 값은 한 상태에서 목적함수를 바꾼 비교다. 양수 게이트, 경로 잔여거리와 실제 직선거리, 예측 yaw·속도, 첫 제어입력을 모든 모드에 대해 공개했다. [168개 예측](studies/final_nmpc/data/replay.csv) · [실행별 효과·상호작용](studies/nmpc_ablation/README.md)

그림 4 왼쪽은 P1/A actual의 266.167 s에서 재계산한 한 표본이다. 당시 측정 속도는 −0.780 m/s, 기준은 −0.350 m/s였다. 후륜축 시작 위치는 목표 종축 좌표 +38.64 cm이고, 목표 노드 14에서 F와 B는 각각 −19.03 cm와 −12.48 cm를 예측했다. 두 예측이 모두 후진해 목표를 통과했고, B에서 통과량이 작았다. 실제 A 주행에서 265.867–266.167 s의 네 표본은 후진 감속 명령 $a=+0.41$~$+0.63$ m/s²에도 속도가 −0.76~−0.78 m/s였고, 다음 0.1 s 표본에서 −0.009 m/s가 됐다. 이후 다시 움직여 18.31 cm에서 HOLD로 넘어갔다. 이 로그에서 명령 매핑과 CARLA 저속 물리의 기여량은 분리할 수 없다. 네 원본의 B/AB 예측 평면 오차 평균은 여전히 11.16–12.35 cm였다. 원본별 평균 첫 입력의 β ON/OFF 차이는 절댓값 기준 최대 약 0.0361 m/s²와 0.0000853 rad였다. [그림 4와 예측 위치](studies/final_nmpc/figures/04-goal.svg) · [실행별 상태·첫 입력](studies/final_nmpc/data/replay.csv)

## 10. 한계, 미달성 목표와 다음 검증

|구분|근거와 영향|다음 검증|
|---|---|---|
|모델 · 설계상|평면 무슬립 근사, 조향·페달 동역학과 실제 액추에이터 지연 미포함. Stock 횡제어에는 조향 지연이 있다. 주차 B단계 비교에서 기준점을 후륜축으로 변환했을 때 횡속도 잔차 RMS 0.16846→0.00557 m/s, actor 원점에서 평가한 추종 CTE RMS 0.29578→0.06970 m였다|도로에서도 같은 입력을 두 기준점으로 재생해 위치·타이어각 잔차를 먼저 비교한다. [주차 비교 조건](nmpc_parking_control.md#staged-active-validation)|
|최적화 · 설계상|2 s 국소 예측과 초기 추정에 의존한다. 전역 최적해, 장기 안정성, 10 cm 종단 오차를 보장하는 제약은 없다|같은 기록으로 horizon·초깃값 민감도 평가 후 별도 승인|
|가중치 · 실측|R2에서 횡오차는 감소하고 명령 jerk·조향률은 증가. 제어 입력 매끄러움과 추종의 선택이 필요|동일 경로·속도에 고정 w(0.9)를 추가한 짝 비교|
|목표 감독 · 실측|P1/A는 HOLD 진입 0.18307 m, 최종 0.17882 m. 마지막 segment, 실제 기어 일치, 거리 ≤0.20 m 및 yaw ≤4°에서 제동 유지. 성공 네 주행은 HOLD 이후 0.7~4.3 mm만 더 접근했다. 이때부터 NMPC는 추가 정렬 명령을 보낼 수 없다|현 감독기는 10 cm 도달을 요구하지 않는다. 10 cm 안에서 처음 HOLD에 들어가는 상태도 조건을 만족한다. HOLD를 바꾼 뒤의 종단 오차는 미측정|
|통합 · 실측|P1/F는 이전 solve 10.64 ms 뒤 gate 출력 수신 나이 482.5 ms로 300 ms 기준 초과. P2/B shadow는 주차 상태 freshness 중단. 마지막 두 리허설은 완주했으나 전체 수동 시작은 5/10 완주|수신 큐·callback·I/O와 시뮬레이터 프레임을 동일 시간축으로 계측. 원인 미확정|
|운영·표본 · 실측|서버 기동 중 Vulkan SIGSEGV와 종료 SIGINT 후 planner −11은 다른 단계. 실제 주차 반복쌍·R3 부재, P3은 경로 검사만 통과. 다른 PC의 독립 Docker 미션과 실제 차량 검증도 미완료|기동·주행·종료 실패를 모두 기록하고 조건별 반복. 90% 성공률 추정은 보류|

CARLA에서 한 모델의 전·후진 추종과 정지·변속·소유권 인계를 관측했다. R2 두 짝의 내부 횡오차 변화(A−F)는 −6.1 ± 0.4 mm(평균 ± 표본 표준편차)였다. β의 위치 효과는 같은 상태에서의 예측값으로 확인했다. 검증된 발표 조건은 Town05·Lincoln MKZ·HUD OFF·fresh CARLA다. [주차 감독기](../ros2_ws/src/project_support/project_support/parking_control.py#L75) · [리허설 판정](final_host_rehearsal.md) · [Docker 검증 단계](../docker/README.md)

## 기존 설명을 읽을 때의 주의점

기존 발표 자료에 있던 도로 base_link 후륜축 설명을 바로잡았다. 이 브리지는 실제 CARLA actor 원점을 base_link로 발행하며 후륜축 변환은 주차 solve 경계에서 수행한다. [브리지 좌표 확인](reference_trajectory.md)

기본 설정의 주석 ‘No adaptive scheduling’은 고정 core 기본값을 설명한다. Adaptive 런타임은 solve 인자로 가중치·목표를 덮어쓴다. 초기 발표 요약의 ‘가속도 변화’에는 실제로 $1/h$ 나눗셈이 있고, β의 거리 설명에는 시간 여유 램프를 함께 적용해야 한다. 내부 CTE·측량 경로 CTE·공통 관측기 CTE는 다른 표본·참조에 대한 값이다. 리허설 요약의 road_callback_ms는 콜백 사이 간격(period_ms)이다. 한 콜백의 처리시간과 합산할 수 없다. [기본 설정](../configs/nmpc_shadow.yaml) · [실제 정책 전달](../ros2_ws/src/project_support/project_support/nmpc/context_runtime.py#L77) · [시차 그림](studies/final_nmpc/figures/06-timing.svg)
