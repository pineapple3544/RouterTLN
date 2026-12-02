# RouterTLN / v3 Scenario-Residual (experimental)

Berlin 엄격 무정지 시험에서 v16은 종료 전 판정된 8회 중 6회가 180초·10랩 이상을 통과했다. 현재 코드인 v17은 스캔 정합과 회피 방향 선택을 추가로 수정했고, ROS 실주행 검증은 대기 상태다. [시드별 기록과 재현 방법](experiments/berlin-official/strict-checkpoint.md)

**매 랩 장애물이 재배치되는 자율주행 레이싱에서, 장애물을 발견하기 전에 대표적인 회피 경로를 준비하고 발견 이후 경량 제어기로 실행할 수 있는가?**

기존 v1.5의 RaceTLN을 유지하고 Avoid만 새로운 GPU 시나리오 경로 계획과 CPU 잔차 제어 구조로 대체한다. 최고 속도 초기값은 3.5 m/s이며, 목표는 불필요한 감속 및 온라인 경로 생성 비용 감소다. 이전의 고정 장애물 배치 기반 랩 계획은 새 모드에서 사용하지 않는다.

> Berlin용 잔차 가중치와 공식 배치기 비교 기록을 포함한다. 검증 환경은 RTX 5070 Ti와 ROS Humble이며, 시험용 RTX 3080에서의 연산 시간은 별도 측정이 필요하다. [실험 조건과 결과](experiments/berlin-official/README.md)

- 기반: [v1.5 신뢰성 평가 및 기존 실행 방법](https://github.com/pineapple3544/RouterTLN/tree/v1.5)
- 기존 v1.5의 평가 수치는 고정 배치 결과이며 v3 또는 매 랩 재배치 시험의 결과로 간주하지 않는다.
- 기존 mode=moe 및 v1.5 CPU Docker Compose는 유지한다. 새 mode=scenario는 CUDA 개발 이미지가 필요하다.
- 수업 매뉴얼 ADP_Project_Manual.pdf 15–16쪽: race_manager는 랩마다 정적 장애물을 다시 배치한다. 확인한 배치기의 기본 장애물은 한 변 0.30 m의 회전 가능한 정사각형이다. 실제 배치 개수는 스포너 로그에 기록된다.

## RaceTLN 기본 주행 / 회피 잔차 비교

`scenario_hybrid_control:=true`는 v17 위에서 선택할 수 있는 실험 모드다. 맵과 LiDAR로 기준선 전방이 비었는지 확인한 뒤 RaceTLN에 제어를 넘긴다. 회피 구간에서는 GPU가 준비하고 현재 점유 지도로 재검증한 경로를 로보틱스 제어기가 추종한다. 좁은 통로의 조향 탐색과 속도 제한을 먼저 끝내고, Avoid가 실제 선택된 주기에만 기존 `models/v3/berlin.rcn`으로 조향·속도 잔차를 계산한다. 별도 학습 없이 같은 가중치를 사용한다.

예측 잔차 범위는 조향 ±0.08 rad, 속도 ±0.5 m/s다. 최종 목표 속도는 기본 추종 속도와 보정 조향의 횡가속도 상한 안에 둔다. 양의 주행 명령이 제동 궤적 검사에서 거부되면 같은 검사로 기본 추종 명령을 확인한 뒤 기존 보호 절차를 따른다. 로컬 통과 경로처럼 잔차망 입력을 구성할 수 없는 구간은 기하 제어기가 직접 주행한다.

공식 ROS 개발 컨테이너에서 이 브랜치의 `/build/el_controller`를 빌드한 뒤, 기존 엄격 무정지 패널의 같은 30개 Berlin 시드·4.6 m/s 상한으로 다음 두 설정을 비교할 수 있다.

```sh
python3 experiments/berlin-official/strict_panel.py hybrid-tracker --control-profile tracker --max-speed 4.6
python3 experiments/berlin-official/strict_panel.py hybrid-residual --control-profile residual --max-speed 4.6
```

각 시드의 `verdict.json`에서 180초 무정지·무충돌 및 10랩 이상 여부를 확인하고, 양쪽 모두 통과한 시드에서 베스트랩을 짝비교한다. `control.csv.scenario.csv`의 `residual_evaluated`는 CPU 잔차 추론 여부, `scenario_tracker_fallback`은 보호기가 기본 추종 명령을 채택한 사유다. 이 모드의 ROS 완주율·랩타임은 아직 미측정이다. 일반 `mode:=scenario`의 기본 설정과 기존 v17 엄격 패널은 명시적으로 새 옵션을 줄 때까지 종전 설정으로 실행한다.

## 구조

    LiDAR + 정적 지도 + scan-only localization
                      |
      관측 Free / Occupied / Unknown + 트랙 폭
                      |
          GPU 작업 스레드 (비동기 / 약 10 Hz 요청)
          + 실제 관측 기반 최우선 경로
          + 가시성 Atlas / 코너 사각지대 우선 가상 시나리오
          + 비용 기반 후보 선택 및 속도 계획
                      |
      최근 시나리오 캐시 / 현재 점유 지도 재검증
                 /              \
         Race (clear)          Avoid (obstacle)
         기존 RaceTLN           경로 추종 제어기
         CPU 40 Hz             CPU 40 Hz
                                + RCN 잔차 보정
                 \              /
          기존 독립 Safety Guard / /drive

RaceTLN은 자신이 학습한 기준 레이싱 라인에서만 사용한다. 현재 위치/방향이 기준선에 충분히 가깝고 전방 기준 경로의 차체 여유와 관측 거리 조건을 만족한 상태가 0.20초 유지되면 Race에 진입한다. 조건을 잃으면 Avoid로 전환한다. Race는 GPU 결과를 기다리지 않고, 기준선 검사 및 안전 속도 제한을 받는다. RaceTLN을 임의의 회피 경로 추종기로 사용하지 않는다.

Avoid는 현재 자세에서 전방 경로점을 추종한다. 경로 후보에는 횡방향 스플라인과 조향각·조향 속도 제한을 적용해 차량을 전진시킨 궤적이 포함된다. RCN은 기본 명령과 실제 LiDAR/경로/차량 상태의 관계를 학습한다. 예측 잔차를 적용한 명령은 다시 기존 제동 및 차체 검사에 통과해야 한다. 적합한 경로가 없으면 정지 명령을 내리고, 안전한 제동 명령도 찾을 수 없으면 기존 보호 정지를 유지한다.

## 시나리오 및 GPU 최적화

| 항목 | 초기 설정 |
|---|---|
| 목표 속도 상한 | 3.5 m/s |
| 공간 예측 범위 | 6 m / 49점 / 기준 0.125 m |
| 경로 후보 | 스플라인 625개, 조향 속도 제한 전진 궤적 625개, 관측된 장애물의 출구까지 이어지는 통로를 따라가는 전진 궤적 최대 625개 |
| 경로 구성 | cubic Hermite 횡방향 곡선 |
| 기본 장애물 | 한 변 0.30 m의 정사각형을 둘러싼 원 |
| 추가 크기 | 0.10 / 0.20 m (기본값 사용 시) |
| 초기 횡방향 샘플 간격 | 0.20 m |
| 추가 시나리오 | 제한된 두 장애물 조합 / 좁은 구간의 세분화 |
| GPU 요청 주기 / 추가 계산 예산 | 0.10 s / 55 ms (soft budget) |
| 캐시 | 최근 최대 48개 가상 후보 / 초기 유효 시간 0.55 s |
| 가시성 Atlas | 기준선 0.375 m 이하 간격 / 좌·중·우 진입 포즈 / 최대 8 m 후방 탐색 |
| 가시성 예측 | 181개 대표 LiDAR 빔 / 최소 2개 빔 / 연속 2개 공간 샘플 |
| 가시성 비용 | 최대 2개 긴급 가상 목표 / 초기 가중치 0.12 |
| CPU 제어 및 deadline | 25 ms / 40 Hz |

지도 폭은 기준 웨이포인트의 좌우 정적 벽까지 탐색해 자동 계산한다. 장애물 크기를 고려해 물리적으로 맵 내부에 놓을 수 있는 위치만 후보로 생성한다. 가상 장애물을 실제 점유 지도에 삽입하지 않는다. 실제 관측과 가까운 가상 배치만 실행 후보로 사용하며 현재 차량 상태와 최신 점유 지도를 다시 검사한다. 아직 관측하지 못한 공간은 자유 공간으로 확정하지 않는다. 관측 상태는 LiDAR 광선과 최근 관측 정보로 추정한다.

배치기가 반드시 통과 가능성을 보장한다는 가정은 기본적으로 비활성화한다. 원본 규격이 확인된 경우에만 scenario_assume_passable:=true로 단순 통과 폭 필터를 실험할 수 있다. 이 옵션도 동역학적 통과 가능성을 보장하지는 않는다.

CUDA는 각 가상 배치의 경로 후보를 병렬 평가한다. 충돌, 최대 곡률 및 조향/가감속 제한을 확인하고 예상 통과 시간과 안전 여유 및 조향 변화 비용을 사용한다. 인코스 선호는 별도 고정 좌표가 아니라 거리/속도/곡률을 통해 간접 반영한다. 비용 함수 및 탐색 방법은 아직 튜닝하지 않은 초기 유한 후보 탐색이며 전역 최적해를 보장하지 않는다.

실제 관측 경로 계산은 항상 먼저 처리한다. 추가 시나리오는 작업 시간이 남았을 때 소규모 배치로 처리하고 신규 요청이 들어오면 다음 배치부터 양보한다. CUDA 동기화는 GPU 작업 스레드에서만 수행한다. CPU는 점유 스냅샷 복사, 후보 검증, 제어 명령 생성, 최종 안전 검사를 수행한다. GPU 배치 자체는 강제 선점하지 않으므로 soft budget을 넘을 수 있다.

LiDAR로 추정한 차량 궤적이 지도의 결승선 선분을 정방향으로 처음 통과하면 계측을 시작한다. 이후 반 바퀴 이상 전진하고 결승선을 통과하면 동적 점유와 이전 배치의 경로·시나리오 캐시를 비운다. 시뮬레이터 장애물 토픽, GT odom, 숨겨진 seed는 제어기에 전달하지 않는다. 랩 경계와 배치 시점의 차이는 외부 관찰자가 별도로 기록한다. [공식 배치기 비교 실험](experiments/berlin-official/README.md)에서 실행 조건을 확인할 수 있다.

## 지도 기반 최초 관측 위치 / 코너 사각지대 우선순위

Visibility Atlas는 주행 시작 전 정적 점유 지도와 순환 기준 경로를 이용해 자동 구축한다. 각 가상 장애물 후보의 좌표/크기/횡방향 위치/통과 폭을 구하고, 장애물 뒤쪽 최대 8 m에서 접근하는 차량의 기준선과 좌우 오프셋 진입 포즈를 검사한다. LiDAR의 0.27 m 전방 오프셋, 대표 각도 범위/거리/빔 해상도를 사용해 가상 장애물의 내접 원을 향한 광선이 벽에 차단되는지 grid DDA로 검사한다. 두 개 이상의 빔이 닿고 두 개 연속 공간 샘플에서 조건을 만족한 위치를 보수적인 최초 관측 추정치로 사용한다. 이는 실제 연속 센서 프레임 검증이나 정확한 장애물 인식 보장이 아니다.

- 가시성 lead: 처음 관측될 것으로 예상되는 차량 위치부터 장애물 기준 station까지의 경로 거리 (m).
- 대응 여유 slack: (lead - required_distance) / 예상 속도 (s). required_distance는 제동 거리와 횡이동 시간 근사 중 큰 쪽, 센서/구동 지연 0.20 s, 차량 전방/장애물 여유를 사용한다. 음수는 고위험을 뜻하며 정확한 마지막 회피 가능 지점이 아니다.
- reveal ETA: 현재 위치에서 예측 관측 위치까지 남은 시간 (s).

가상 장애물 위치는 절대 실제 점유 셀로 삽입하지 않는다. 매 요청에서 현재 미관측 영역만 대상으로 atlas 후보를 추출하고, 대응 여유가 작고 곧 관측될 후보 / 좁은 통과 폭을 우선한다. 30 cm 기본 크기에 가벼운 우선순위 보정을 둔다. 실제 관측 기반 경로를 먼저 CUDA에서 계산한 뒤, 남은 작업 예산으로 상위 24개 후보의 가시성을 현재 점유 스냅샷에 대해 다시 계산한다. 이는 다른 실제 장애물이 만드는 추가 가림을 일부 반영한다. 추가 후보를 긴급도 순서로 계산하며 최근 계산된 연결 가능한 후보의 중복 계산을 줄인다. 두 장애물 조합은 제한적으로 추가한다.

GPU 비용에는 선택적으로 최대 두 개의 고위험 미관측 대상에 대해 후보 경로의 예상 관측 후 부족한 대응 거리를 제곱한 soft cost를 추가한다. 실제 후보 경로의 차량 위치/방향을 사용하므로 사각지대를 줄이는 회피 경로가 선택될 수 있다. RaceTLN의 기준선/전환 조건은 유지한다. 가상 장애물만으로 즉시 회피하거나 가속하는 정책을 도입하지 않으며 기존 관측 자유 공간 속도 제한과 Safety Guard를 유지한다.

Atlas는 정적 벽 정보를 사용하므로 랩 사이에도 재사용한다. 관측 점유와 실제 주행 후보 캐시는 기존대로 랩마다 무효화한다. 실제 LiDAR 배치/노이즈/차량 자세/장애물 방향에 따라 관측 시점이 달라질 수 있으며, 사전 계산된 관측 위치가 안전을 보장하지 않는다. 특히 최초 관측 시점이 늦어 물리적으로 회피할 수 없는 경우에는 속도 및 진입 위치에 대한 별도 검증이 필요하다. Atlas 생성 시간과 GPU visibility cost 부하 역시 실측 대상이다.

기존 시나리오 우선순위 비교는 scenario_visibility:=false, atlas 스케줄링만 비교할 때는 scenario_visibility_cost_weight:=0.0을 사용한다. scenario_optional_budget_ms:=0.0이면 가상 시나리오와 atlas를 비활성화한다.

## 빌드 / 실행

기존 강사 제공 misys:forza_full 이미지가 있는 PC에서 CUDA 개발 이미지를 사용한다. CUDA 12.8 / LibTorch cu128이며 RTX 3080 (sm_86), RTX 5070 Ti (sm_120)를 빌드 대상으로 한다. 호스트 NVIDIA 드라이버와 Docker GPU 접근은 별도로 준비한다.

~~~bash
git clone --branch codex/hybrid-control-authority --single-branch https://github.com/pineapple3544/RouterTLN.git
cd RouterTLN
bash scripts/dev.sh image
docker run -d --name routertln-v3-dev --gpus all --shm-size=2g \
  --mount "type=bind,source=$PWD,target=/workspace" \
  --mount type=volume,source=routertln-v3-build,target=/build \
  el-native:cuda12.8
docker exec routertln-v3-dev bash /workspace/scripts/build.sh
docker exec -it routertln-v3-dev bash
~~~

기존 v1.5의 CPU 전용 이미지에서는 CUDA scenario 모드를 실행할 수 없다. 빌드 스크립트는 기본적으로 두 아키텍처를 모두 포함한다. 필요하면 EL_CUDA_ARCHITECTURES=86 또는 120으로 빌드 대상을 선택할 수 있다.

아래 모든 터미널에서 동일한 컨테이너/ROS domain을 사용하고 다음 환경을 소싱한다.

~~~bash
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
cd /workspace
~~~

### 원본 시뮬레이터 / race_manager

터미널 1 (로컬 수정 브리지 미사용):

~~~bash
EL_LOCAL_STEADY_SIM=0 EL_MAP_DIR=/workspace/maps/berlin bash scripts/run_sim.sh
~~~

터미널 2 (강사 제공 장애물 배치기):

~~~bash
cfg="$(ros2 pkg prefix --share race_manager)/config/race_manager_params.yaml"
ros2 run race_manager obstacle_spawner --ros-args --params-file "$cfg" \
  -p waypoints_file:=/workspace/maps/berlin/global_waypoints.json \
  -p seed:=2026 -p num_obstacles:=3
~~~

터미널 3 (강사 제공 점수 기록기):

~~~bash
cfg="$(ros2 pkg prefix --share race_manager)/config/race_manager_params.yaml"
ros2 run race_manager scorer --ros-args --params-file "$cfg" \
  -p waypoints_file:=/workspace/maps/berlin/global_waypoints.json \
  -p map_name:=berlin -p seed:=2026 -p log_dir:=/workspace/runs/v3-official
~~~

터미널 4 (제어기):

~~~bash
/build/el_controller --ros-args \
  -p mode:=scenario -p inference_device:=cpu \
  -p map_dir:=/workspace/maps/berlin \
  -p race_checkpoint:=/workspace/models/v1.5/race.pt \
  -p max_speed:=3.5 -p deadline_ms:=25.0 \
  -p metrics:=/workspace/runs/v3-control.csv
~~~

RaceTLN은 기본 활성화한다. 순수 로보틱스 비교군은 -p scenario_race_tln:=false를 추가한다. v3 시나리오 모드는 기본으로 `/workspace/models/v3/berlin-path-residual.pt`를 사용하고 조향·속도 잔차망은 끈다. 무잔차 비교에는 `-p "residual_checkpoint:=''"`를 사용한다. 공식 평가 시에는 원본 채점기의 180초 / 최대 10랩 조건에 맞춰 종료하고 채점기 로그로 판정한다. 위 명령의 seed는 개발 예시이며 시험 seed와 무관하다. 원본 race_manager의 설치 상태와 파라미터가 실제 이미지에서 일치하는지 확인해야 한다. 기존 고정 배치 smoke.sh와 혼용하지 않는다.

| 옵션 | 용도 |
|---|---|
| scenario_period_s | 경로 요청 간격 |
| scenario_optional_budget_ms | 추가 가상 시나리오 작업 예산 (0이면 실제 관측 경로만) |
| scenario_max_age_s | 후보 유효 시간 |
| scenario_nominal_size_m | 기본 가상 장애물 크기 |
| scenario_position_step_m | 초기 위치 샘플 간격 |
| scenario_visibility | 지도 가시성 기반 우선순위 사용 (기본 true) |
| scenario_visibility_cost_weight | GPU 후보의 soft visibility 비용 가중치 (기본 0.12) |
| scenario_race_tln | 기존 RaceTLN 활성화 |
| path_residual_checkpoint | 가로 방향 경로 보정망. v3 시나리오 기본값은 `models/v3/berlin-path-residual.pt` |
| residual_checkpoint | 기존 조향·속도 보정 RCN1 또는 GPU 선택 탐색을 제어하는 WSP RCN2 경로. 명시하면 경로 보정망의 기본 로딩을 끈다 |
| scenario_record | 별도 학습 기록 JSONL 경로 |
| scenario_run_id | 학습용 실행 식별자 |

## 잔차 신경망 / 학습

기존 조향·속도 보정망은 `models/v3/berlin.rcn`에 있다. `residual_checkpoint`로 이 파일을 지정하면 기존 보정망을 CPU에서 실행한다. 비교 실험은 `scripts/official_berlin_trial.py`에 `--residual-checkpoint /workspace/models/v3/berlin.rcn --full-duration`을 추가한다. 기록에서 `residual_steer`와 `residual_speed`는 신경망 출력이고, `final_steer`와 `final_speed`는 보호 검사를 거친 명령이다.

가중치 SHA-256은 `ec271af7aac85ebaa275aaea1da3ec345c866568e8dbf8ae08abf4696c6dbcab`이다. 기준 커밋 `34d9587`의 교사 데이터로 학습했다. 보류 시드의 280개 프레임에서 무보정 대비 조향 MAE가 0.0531→0.0369 rad, 속도 MAE가 0.1200→0.1034 m/s였다.


새 모델 RCN은 CPU에서 64→48→32→2 MLP로 추론한다. 입력은 LiDAR 구간별 거리/유효율, 차량 상태, 기본 조향/속도, 참조 경로 추종 오차/곡률, 가상 장애물과 관측된 장애물의 위치/가시 폭·길이 차이 및 좌우 여유다. 관측된 폭/길이는 LiDAR에 보이는 부분의 추정치이며 실제 전체 크기를 보장하지 않는다.

조향 보정 범위 ±0.08 rad / 속도 보정 범위 ±0.5 m/s. 초기 구현에서는 최종 속도를 기본 안전 상한보다 높이지 못하게 제한한다. 별도의 안정성 인증은 없다.

1. 장애물 재배치 환경에서 신경망 없이 여러 run을 수집한다. 각 run의 식별자를 바꾼다.

~~~bash
# 위 제어기 실행 인자에 추가:
-p scenario_record:=/workspace/runs/train-001.jsonl \
-p scenario_run_id:=train-001
~~~

2. 기존 CUDA MPPI로 별도 학습 라벨을 생성한다.

~~~bash
/build/el_scenario_teacher /workspace/runs/train-001.jsonl /workspace/runs/labels-001.jsonl
~~~

3. 서로 다른 3개 이상의 run에서 라벨을 확보한 뒤 PyTorch 환경에서 훈련한다. run 단위로 학습/검증을 분리하며 보정량을 학습한다.

~~~bash
python3 tools/train_scenario_residual.py /workspace/runs/labels-*.jsonl \
  --out /workspace/models/rcn-v3.txt
~~~

4. 기존 실행 인자에 -p residual_checkpoint:=/workspace/models/rcn-v3.txt를 추가한다.

학습은 오프라인에서만 수행한다. 교사의 로컬 격자/동역학 근사와 실제 Safety Guard는 다르므로, 가중치 검증 손실만으로 주행 적합성을 판정하지 않는다. 수집 모드의 추가 격자 계산/파일 기록은 주행 지연을 유발할 수 있어 공식 성능 측정에서는 끈다.

가상 장애물에 쓸 GPU 연산을 줄이는 WSP 실험은 `models/v3/berlin-wsp.rcn`으로 선택 실행한다. 원본 잔차망의 조향·속도 출력은 유지한다. 시드 2026의 1·3·5개 배치에서 11랩을 마쳤고, 추가 시드에서는 위치 추정 상실이 발생했다. [GPU 시간과 실행별 결과](experiments/berlin-official/README.md#공식-폐루프-비교-결과)

경로 잔차망은 `-p path_residual_checkpoint:=/workspace/models/v3/berlin-path-residual.pt`로 실행한다. 이 인자를 주면 조향·속도 잔차망과 WSP는 꺼진다. Race TLN과 최종 제동 보호는 계속 작동한다. 이전 GPU 탐색이 만든 같은 랩의 가상 장애물 경로와 현재 LiDAR 관측이 연결될 때, CPU에서 네 개 지점의 횡방향 보정량을 추론한다. 보정 후 같은 쪽으로 통과하고 현재 차량에서 안전하게 연결·제동할 수 있는 경로만 채택한다. 검증을 통과하면 해당 요청의 GPU 탐색 전체를 생략하고, 나머지는 기존 탐색기를 실행한다. [공식 주행 비교](experiments/berlin-official/path-residual.md)


## 검증 계획 및 지표

| 비교군 | 설정 |
|---|---|
| 기준 | v1.5, 원본 재배치 환경에서 재측정 |
| A | scenario, RaceTLN off / RCN off |
| B | scenario, RaceTLN on / RCN off |
| C | B + RCN |
| D | B/C에서 scenario_optional_budget_ms=0 |
| E | B/C에서 scenario_visibility=false (동일 예산, 이전 순서) |
| F | B/C에서 scenario_visibility_cost_weight=0.0 (가시성 우선순위만) |

원본 race_manager 동일 seed 순서 / 장애물 1·3·5개 / 180초 또는 최대 10랩으로 비교한다. 성공 랩 수, best lap, 충돌과 보호 정지, CPU 제어 지연 P99/P99.9/max, 25 ms 초과 횟수, GPU 경로 계산 지연, 캐시 선택 비율 및 Race/Avoid 전환을 기록한다. 실제 시험 PC에서 동일한 안전 기준과 알고리즘을 사용한다.

기존 metrics CSV 및 새 metrics.scenario.csv에 epoch, generation, 후보 수, 경로 나이/계산 시간, 가시 거리, 기본/보정/최종 제어 명령, 정지 원인을 기록한다. 가시성 후보 수 / 해당 요청에서 추가 평가한 후보 수 / 가장 긴급한 후보의 추정 관측 거리(first_visible_lead_m), 대응 여유(response_slack_s), 관측까지 ETA(reveal_eta_s)도 기록한다. 후보가 없으면 거리/시간 값은 -1이다. CPU/GPU 구간 지연과 코너 진입 전후의 캐시 이용률을 비교한다.

~~~bash
ctest --test-dir /build --output-on-failure -R 'scenario_geometry|scenario_visibility|scenario_cuda_parity'
~~~

합성 지도에서 기하·가시성·CPU/GPU 점수 일치도를 검사한다. Berlin 원본 Gym 브리지와 공식 race_manager의 180초 주행에서는 제어 주기별 연산, 정지, 충돌, 재배치 시각을 별도 기록했다. 자세한 측정값은 [공식 배치기 실험](experiments/berlin-official/README.md)에 있다.

## 파일

| 파일 | 담당 |
|---|---|
| include/el/scenario_plan.hpp / src/scenario_plan.cu | CUDA 후보 및 비용 평가 / ray casting / visibility cost |
| include/el/scenario_visibility.hpp | 정적 가시성 Atlas / 대응 시간 기반 시나리오 순위 |
| tests/scenario_visibility.cpp | FOV / 벽 가림 / 랩 순환 / 긴급도 회귀 테스트 |
| include/el/scenario_driver.hpp / src/scenario_driver.cpp | 지도 분석 / 캐시 / 비동기 작업 / 기본 추종기 / RCN |
| include/el/core.hpp / src/core.cpp | 관측 상태 및 점유 스냅샷 |
| include/el/section_router.hpp | 기존 안전 검사 재사용 |
| src/node.cpp | RaceTLN/Avoid 전환 / ROS 실행 및 로깅 |
| src/scenario_teacher.cpp / tools/train_scenario_residual.py | 학습 라벨 및 RCN 학습 |
| tests/scenario_geometry.cpp / tests/scenario_cuda.cpp | 회귀 테스트 |

이전 모델/실험/평가 설명은 [v1.5 README](https://github.com/pineapple3544/RouterTLN/blob/v1.5/README.md)에 보존되어 있다. v3에서는 원본 시뮬레이터 및 채점기를 수정하지 않는다.
