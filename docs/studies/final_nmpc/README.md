# 최종발표 그림과 재현 방법

PNG는 260 dpi이고 SVG의 글자는 편집 가능한 텍스트다. 축과 오차의 기준점은 그림마다 명시했다. 표의 수치는 반올림 전 값을 담는다. [기술 명세](../../final_nmpc_technical_reference.md) · [Q&A](../../final_nmpc_qa.md)

|그림|읽는 방법|파일|
|---|---|---|
|1. 상태→참조→NLP→명령|α는 20단계에 공통인 일곱 계수, β는 목표 노드 한 곳에 들어간다. 코드에서 작성한 구조도다.|[SVG](figures/01-architecture.svg) · [PNG](figures/01-architecture.png)|
|2. 실제 α와 가중치|첫 R2/A 실행에서 발행한 192개 주기. 곡률, 요구도, 적용 횡오차 계수의 단위를 분리했다.|[SVG](figures/02-context.svg) · [PNG](figures/02-context.png) · [두 시행의 원표](data/alpha.csv)|
|3. R2 절충|모드별 2회, 선 하나가 같은 블록이다. CTE와 물리 jerk는 내려갔고, 명령 jerk·실측 조향률은 올랐다.|[SVG](figures/03-road.svg) · [PNG](figures/03-road.png) · [실행별 원표](data/road.csv)|
|4. 동일 상태의 β OFF/ON|왼쪽은 P1/A 실제 주행에서 게이트가 최대인 첫 상태를 선택했다. F/B가 각각 예측한 21개 후륜축 위치와 비용 적용 노드(■)를 표시했다. 오른쪽은 네 원본 주행에서 예측한 모드 간 차이다.|[SVG](figures/04-goal.svg) · [PNG](figures/04-goal.png) · [예측 좌표](data/predictions.csv) · [168개 해](data/replay.csv)|
|5. 검증 범위|완료/시도이며 0/0은 미착수다. 도로 7/8, 주차 actual 1/3, 주차 후보 shadow 3/5다. 이 밖에 fixed 선행 검증 5단계가 있었다. R3 미시행, P3은 경로 계획만 검증했다.|[SVG](figures/05-coverage.svg) · [PNG](figures/05-coverage.png) · [등록 분모](../nmpc_ablation/tables/coverage.csv)|
|6. 시간 측정 경계|리허설별 도로 solve 551개. 내부 cycle 작업과 콜백 사이 간격을 따로 표시했다. 제안→gate 시차는 독립 관측기에서 stamp가 맞은 540/541건씩의 중앙·최댓값이다. 실제 페달까지의 지연은 미측정이다.|[SVG](figures/06-timing.svg) · [PNG](figures/06-timing.png) · [집계표](data/timing.csv)|

### 재생성

메인 저장소만 있어도 그림을 그릴 수 있다. 프로젝트의 기존 NMPC Python 환경과 Matplotlib를 사용한다. 한글 글꼴은 발표 PC의 Noto Sans CJK를 사용했다. 모든 명령은 메인 저장소 루트에서 실행하고, 출력은 매번 새 디렉터리를 지정한다.

```bash
.venv/nmpc/bin/python scripts/plot_final_nmpc.py /tmp/final-nmpc-figures-01
```

실측 입력으로 표까지 다시 만들려면 별도 결과 저장소의 로컬 제출 커밋을 사용한다. 원격 반영 후 결과 저장소 읽기 권한이 있는 계정으로 조회할 수 있다. 결과 저장소를 메인 저장소 바로 아래 results에 두거나 경로를 인자로 전달한다. 저장된 기록만 읽으며 ROS 노드나 시뮬레이터를 띄우지 않는다. [결과 저장소](https://github.com/Jeong-Yun-Kim/Programming_Project_Results) · [지정 커밋의 근거 묶음](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/tree/02780b0be41c76a66ccce79612996b9118a84b9a/final_nmpc_submission_20261216)

```bash
source scripts/midterm_demo_env.sh
export OPENBLAS_NUM_THREADS=1
.venv/nmpc/bin/python scripts/prepare_final_nmpc_data.py derive results/final_nmpc_submission_20261216 /tmp/final-nmpc-data-01
.venv/nmpc/bin/python scripts/plot_final_nmpc.py /tmp/final-nmpc-figures-02 --data /tmp/final-nmpc-data-01
```

패킷의 sources.sha256.json은 원본 파일의 해시다. 도로 7개 완료 시행에서 solver 입력·발행 행으로 지표를 다시 집계하며, 각 주차 원본에서 최종 FOLLOW·양수 게이트 전수를 추출했다. 같은 42개 상태의 측정 초기값, 직전 입력 및 모델 참조에 네 모드를 cold start로 적용해 기존 16개 실행×모드 평균과 대조한다. [포장·검산 코드](../../../scripts/prepare_final_nmpc_data.py) · [공통 성능 평가의 비교군 원표](data/comparison.csv)
