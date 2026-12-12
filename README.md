# RouterTLN

Berlin 트랙을 달리는 F1TENTH용 ROS 2 제어기다. LiDAR와 정적 지도로 위치를 추정하고, 일반 주행과 장애물 회피에 기하 기반 제어기를 사용한다. LiDAR에 노이즈를 추가한 최종 30회 주행에서 매번 충돌 없이 10랩을 완주했다.

**장애물 수별 평균 랩타임은 1개 10.040초 · 3개 11.066초 · 5개 11.941초다.** 각 조건의 100랩을 따로 집계했다.

[실행 방법과 채점 기준](experiments/berlin-official/final-noise/README.md) · [제어 설정](experiments/berlin-official/final-noise/settings.json) · [시드와 실행 파일 해시](experiments/berlin-official/final-noise/manifest.json) · [최종 30회 기록](experiments/berlin-official/final-noise/stage10.json)

## 단계별 검증

단계마다 평균 랩타임이 장애물 1개와 3개에서 각각 12초 미만, 5개에서 12.3초 미만이어야 한다. 각 조건에서 완주율 99% 이상과 평균 제어 연산 15 ms 이하를 모두 충족해야 통과한다. 세 단계에서 같은 실행 파일과 설정을 사용했다. 시드 54개는 중복되지 않는다.

| 구분 | 조건별 주행 | 1개 평균 | 3개 평균 | 5개 평균 | 10랩 완주 | 유효 랩 | 충돌 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 기존 데모 | 3회 | 12.469초 | 13.821초 | 15.595초 | 8/9 | 81 | 0 |
| 기본 | 3회 | 10.160초 | 11.142초 | 11.835초 | 9/9 | 90 | 0 |
| 1차 확장 | 5회 | 9.993초 | 10.885초 | 11.926초 | 15/15 | 150 | 0 |
| 2차 확장 | 10회 | 10.040초 | 11.066초 | 11.941초 | 30/30 | 300 | 0 |

기존 데모는 [5ab3541에 포함된 실행 파일](docker/final-demo-reference/)을 기본 평가와 같은 9개 시드로 다시 측정했다. 고정된 출발 자세와 추가 LiDAR 노이즈를 적용했다. 속도 상한은 데모에서 9.0 m/s, 새 제어기에서 7.5 m/s다. 기본 평가에서 줄어든 평균 랩타임은 1개 2.309초 · 3개 2.679초 · 5개 3.759초다. 미완주한 주행도 정지 전에 기록한 유효 랩을 포함했다.

### 2차 확장 결과

| 요청 장애물 수 | 10랩 완주 | 최단 랩 | 평균 랩타임 | 최장 랩 | 주행별 최단 랩의 평균 | 평균 제어 연산 | 스캔부터 결정까지 평균 | 평균 명령 수신 간격 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [1개](experiments/berlin-official/final-noise/laps-1.csv) | 10/10 | 9.440초 | 10.040초 | 11.670초 | 9.582초 | 1.162 ms | 9.680 ms | 11.810 ms |
| [3개](experiments/berlin-official/final-noise/laps-3.csv) | 10/10 | 9.950초 | 11.066초 | 13.603초 | 10.197초 | 1.301 ms | 9.768 ms | 11.910 ms |
| [5개](experiments/berlin-official/final-noise/laps-5.csv) | 10/10 | 10.310초 | 11.941초 | 23.420초 | 10.738초 | 1.361 ms | 9.783 ms | 11.861 ms |

[최종 요약 CSV](experiments/berlin-official/final-noise/final-summary.csv)에 장애물 수별 최단·평균·최장 랩타임과 최단·최장 기록의 주행 번호, 시드와 랩 번호를 담았다. [최종 주행별 CSV](experiments/berlin-official/final-noise/final-runs.csv)에서 30회 각각의 기록과 공식 채점 지표를 확인할 수 있다. 표에서 장애물 수를 누르면 세 단계의 랩별 CSV가 열린다. 각 주행은 180초 안에 단일 세션으로 10랩을 마쳤다. 위치 재설정은 없었다. 5개를 요청한 100랩 중 8랩에서 공식 배치기가 장애물을 4개만 배치했다. 이 8랩도 표에 포함했다. 실제로 5개가 배치된 92랩만 따로 보면 평균 11.994초다.

최종 단계에서 측정한 제어 연산 279,731건은 평균 1.280 ms, 99백분위 3.755 ms였다. 25 ms를 넘긴 연산은 0건이었다. 세 단계를 합쳐 54/54회, 540랩을 완주했다. 이 수치는 공개한 로컬 시드와 노이즈에서 얻은 표본 결과다.

비동기 경로 탐색에 사용한 GPU 커널의 요청당 평균 시간은 1개 10.497 ms · 3개 10.095 ms · 5개 10.110 ms였다. GPU 경로 탐색은 제어 연산과 동시에 실행되므로 시간을 따로 집계했다.

### 정체가 발생한 배치

장애물 5개 조건에서 가장 느린 랩은 시드 `838512855`의 2랩으로 23.420초였다. 차가 스스로 다시 출발해 10랩을 마쳤고, 이 랩도 평균에 포함했다.

세 단계와 시드가 겹치지 않는 개발용 추가 주행에서는 별도 9회를 모두 완주했다. 장애물 5개가 몰리는 배치를 골라 실시한 3회 중 2회를 완주했다. 나머지 한 번은 시드 `142968014`에서 1랩을 마친 뒤 2랩에서 멈췄다. 충돌 없이 제한 시간에 도달했고 마지막 250회 연속으로 제어기가 정지 명령(`scenario_wait`)을 냈다. 이 진단 기록은 위의 54회와 별도로 집계했다.

## 제어 변경 사항

- [센서 처리](include/el/scan_filter.hpp)에서 깊이 차이가 작은 이웃 빔만 평균한다. [점유 지도](src/core.cpp)에 벽을 스치는 반사점 하나가 장애물로 남는 경우를 줄였다.
- [코너 진입선](include/el/bend_reference.hpp)은 안쪽 벽까지의 거리와 곡률로 계산한다. [연속 장애물 회피](include/el/bend_passage.hpp)에서는 조향 지연과 감속 중의 차량 움직임을 반영해 다음 통로로 이어지는 경로를 찾는다.
- [급커브 출구 조향](include/el/tracker_clearance.hpp)은 저속에서 차량의 방향이 코너 진행 방향을 따라가지 못할 때만 개입한다. 현재 조향각, 회전 속도와 미끄러짐을 반영해 1.72 m 앞까지 후보를 비교한다. 정지 거리 안의 관측과 여유 공간이 확인된 경우에만 최대 1.5 m/s로 보정한다.
- [경로 추종](src/scenario_driver.cpp)과 [제동 검사](include/el/section_router.hpp)는 현재 관측으로 통로와 정지 거리를 다시 확인한다. 평가 설정에서는 RaceTLN과 잔차 모델을 끄고 한 제어기로 주행한다.

[기본 9회](experiments/berlin-official/final-noise/stage3.json) · [1차 15회](experiments/berlin-official/final-noise/stage5.json) · [기존 데모 9회](experiments/berlin-official/final-noise/demo-9.json) · [시간 검증](experiments/berlin-official/final-noise/timing.json)

---

## 이전 릴리스의 Berlin 9시드 평가

이번 결과는 위 링크의 빌드와 단계별 실행기로 재현할 수 있다. 이전 배포 이미지와 오프라인 설치 파일에는 변경 전 제어기가 들어 있다.

<details>
<summary>이전 출발 조건, 9시드 평가와 데모 설치 방법 보기</summary>

기본 `race_manager`에서 장애물 1·3·5개를 각각 3개 시드로 평가했다. 차량은 레이싱 라인 밖을 포함한 사전 지정 위치에서 출발했고, 매 랩 장애물이 재배치됐다. 두 조건은 시드, 출발 자세, 실행 파일, 속도 상한 9.0 m/s 및 센서 보호 150 ms가 같다. 최대 180초 또는 10랩까지 달려 연속 무충돌 랩 수와 최고 랩타임을 집계했다. 일시 저속 뒤 주행을 이어간 랩도 인정했다. GT는 평가기의 출발 확인·채점·사후 분석에만 사용했다.

| 센서 입력 | 장애물 수 | 연속 무충돌 10랩 | 완료 랩 | 완료 랩 평균 | 가장 빠른 랩 | 충돌 |
|---|---:|---:|---:|---:|---:|---:|
| 기본 | 1 | 3/3 | 30 | 11.990초 | 10.960초 | 0 |
| 기본 | 3 | 3/3 | 30 | 13.422초 | 12.090초 | 0 |
| 기본 | 5 | 2/3 | 24 | 14.211초 | 12.760초 | 0 |
| **기본 합계** | | **8/9** | **84** | **13.136초** | **10.960초** | **0** |
| 추가 LiDAR 노이즈 | 1 | 3/3 | 30 | 12.195초 | 11.479초 | 0 |
| 추가 LiDAR 노이즈 | 3 | 3/3 | 30 | 13.413초 | 12.400초 | 0 |
| 추가 LiDAR 노이즈 | 5 | 1/3 | 23 | 14.474초 | 12.549초 | 0 |
| **노이즈 합계** | | **7/9** | **83** | **13.267초** | **11.479초** | **0** |

평균은 첫 공식 랩과 실패 전에 완료한 랩을 포함한다. 가장 빠른 랩은 해당 행의 모든 주행에서 얻은 최솟값이다. 시드별 최고 랩과 연속 랩 수는 결과 파일에 함께 기록했다. 기본 조건의 5장애물 시드 `804599659`는 4랩 뒤 전진 경로가 사라졌다. 같은 시드는 노이즈 조건에서 잠시 감속한 후 무충돌 10랩을 마쳤고 최고 12.819초를 기록했다. [18회 시드별·랩별 기록](experiments/berlin-official/offpath9/results.json) · [시드와 출발 자세](experiments/berlin-official/offpath9/starts.json)

**노이즈 강도.** 기본 조건은 시뮬레이터의 원래 센서 설정이다. 추가 조건에서는 각 유효 LiDAR 빔의 거리 `r`(m)에 표준편차 `0.015 + 0.001 × r` m의 독립 정규 오차를 더했다. 스캔 전체에 정상 표준편차 5 mm, 상관시간 0.5초인 공통 바이어스를 적용하고 각 유효 빔을 0.15% 확률로 결측 처리했다. 난수 시드는 장애물 시드와 `0x31BA82`의 XOR이다. 원본 헤더와 각도를 보존했고 IMU·오도메트리에는 추가 노이즈를 넣지 않았다. 9개 bag의 동일 시각 프레임 6,316쌍에서 측정한 거리 오차 RMS는 주행별 17.9~18.7 mm, 추가 결측률은 0.136~0.154%였다. 실제 평가의 비공개 노이즈 강도는 알 수 없다. [노이즈 구현](experiments/berlin-official/noisy_scan.py)

노이즈에서 10랩을 채우지 못한 두 시드는 모두 장애물 5개 조건이었다. `228855975`는 5랩 후 장애물 오른쪽으로 진입해 다음 코너에서 막혔다. 정지 자세에서 벽만 남겨도 기본 탐색 후보 1,875개 중 통과한 경로가 없었다. `1685762365`는 8랩 후 벽 옆 추가 점유 셀 때문에 후보가 사라졌다. 차량 1 m 이내의 해당 셀 15개를 제거한 오프라인 대조에서 후보 4개가 복구됐다. 첫 경로 대기 8.21초 뒤 원본 스캔 간격도 151.4 ms로 벌어져 센서 보호가 작동했다. [점유 격자 대조 결과](experiments/berlin-official/offpath9/diagnostics) · [정합 및 진입 궤적 비교](experiments/berlin-official/offpath9/bag-comparison.png)

### 10랩을 채우지 못한 장애물 배치

왼쪽은 해당 랩의 전체 배치와 정지까지 달린 구간, 오른쪽은 같은 코너의 확대도다. 주황색은 당시 채점기가 게시한 장애물, 파란 실선은 실패 주행, 붉은 ×는 최종 정지 위치다. 초록 점선은 같은 시드·랩·배치를 통과한 상대 센서 조건의 궤적이다. 지도와 궤적은 주행 후 평가용 로그에서 추출했다.

**기본 센서 · 시드 804599659 · 5랩째.** 4랩 완료 후 코너에서 멈췄다. 비교 궤적은 같은 랩을 통과한 추가 노이즈 주행이다.

![기본 센서 804599659의 5랩째 장애물 다섯 개, 정지 위치와 비교 궤적](experiments/berlin-official/offpath9/layouts/804599659.png)

**추가 노이즈 · 시드 228855975 · 6랩째.** 장애물 양쪽으로 진입 궤적이 갈라진다. 5개 설정으로 실행했으며 이 랩에서 채점기가 실제 게시한 장애물은 4개였다.

![노이즈 228855975의 6랩째 실제 장애물 네 개와 코너에서 갈라진 두 궤적](experiments/berlin-official/offpath9/layouts/228855975.png)

**추가 노이즈 · 시드 1685762365 · 9랩째.** 두 차량이 장애물의 같은 쪽을 지났지만 노이즈 주행은 코너 벽 앞에서 멈췄다.

![노이즈 1685762365의 9랩째 장애물 다섯 개와 정지 직전의 벽 옆 궤적](experiments/berlin-official/offpath9/layouts/1685762365.png)

## 이전 Docker 이미지로 실행

Linux x86-64 또는 WSL2, Docker, NVIDIA GPU가 필요하다. 컨테이너에서 GPU를 쓸 수 있도록 드라이버와 Docker GPU 연동을 설정하고, 강의에서 제공한 원본 `misys:forza_full` 이미지를 Docker에 로드한다. 제어기 이미지는 ROS 2 Humble, LibTorch 2.9.1+cu128, Berlin 지도, Race 가중치 및 CUDA 탐색기를 포함한다. 시뮬레이터와 채점기는 강의 원본 이미지에서 실행한다. [제어기 Docker 이미지 다운로드](https://github.com/pineapple3544/RouterTLN/releases/tag/berlin-tracker-9-offpath-v1)

```bash
git clone https://github.com/pineapple3544/RouterTLN.git
cd RouterTLN
bash docker/berlin-tracker/load.sh
python3 experiments/berlin-official/run_release.py 1535836446 1
python3 experiments/berlin-official/run_release.py 1535836446 1 --noise
```

인자는 시드와 장애물 수(1·3·5)다. 표의 시드와 장애물 수를 지정하면 저장된 2D 출발 자세를 재사용한다. 다른 조합은 기본 출발점에서 시작한다. 실행할 때마다 `runs/release/` 아래에 새 폴더를 만들며, 공식 점수 JSON·주행 로그·ROS 2 bag을 저장한다. 다운로드한 이미지는 인터넷 연결 없이 실행할 수 있다. 배포용 실행 파일은 CUDA SM 75·80·86·89·90·120용으로 빌드했다. 표를 측정한 SM 120 원본도 이미지의 `/build/el_controller.evaluated`에 포함했다.

배포 이미지 구동 확인은 위 18회와 별도로 수행했다. 이 PC에서 다중 GPU 아키텍처용 실행 파일로 추가 노이즈 시드 `1535836446`(장애물 1개)를 주행해 무충돌 10랩, 최고 11.820초를 기록했다. 패키징 중 평가용 원본 실행 파일로 진행한 선행 구동 확인에서는 센서 타임아웃이 발생해 무충돌 3랩에서 끝났다. 다른 GPU 기종에서의 주행 성능은 미검증이다. [구동 확인 2회](experiments/berlin-official/offpath9/container-check.json)

## 이전 속도 프로필의 Berlin 평균 랩타임 검증

속도 상한 9.0 m/s, 잔차 없는 tracker, 적응형 연산 ON으로 기본 race_manager에서 각 180초를 달렸다. 기존 5장애물 시드 1001과 99912391의 첫 랩 포함 평균은 각각 13.595초와 13.484초였다. 설정을 고정한 뒤 사전 추첨 시드를 장애물 1·3·5개에서 한 번씩 확인한 평균은 각각 12.279초, 12.876초, 13.457초였다. 다섯 주행 모두 정지·충돌 없이 13~14랩을 완주했다. 총 67개 완주 랩의 평균은 13.122초였다. [시드·설정·랩별 기록과 녹화 경로](experiments/berlin-official/tracker-pace-results.json)

## 연산량 적응 ON/OFF

시나리오 모드에서 `scenario_adaptive_compute`를 켜면 제어 시간이 마감에 가까울 때 비동기 플래너의 가상 장애물 탐색량과 CPU의 완만한 전환 시도를 줄인다. 기본값은 `false`다. 실행 중에도 ROS 2 파라미터를 바꿀 수 있으며 다음 제어 주행 판단부터 반영한다.

```bash
ros2 param set /el_native_controller scenario_adaptive_compute true
ros2 param set /el_native_controller scenario_adaptive_compute false
```

| 단계 | 선택 연산 |
|---|---|
| `off` | 기존 탐색 예산과 전환 설정을 사용한다. |
| `full` | 가시성 후보를 최대 24개 정밀 평가하고 GPU 배치당 최대 4개 장애물 가설을 처리한다. 선택 작업을 새로 시작하는 시한은 기존 예산과 다음 계획 요청 주기의 80% 중 먼저 도달하는 시점이다. |
| `reduced` | 기존 시간 예산을 절반으로 줄이고 가시성 후보를 최대 6개, GPU 배치를 가설 1개로 제한한다. 요청 하나에서 추가로 계산하는 가설은 최대 2개다. |
| `primary_only` | 기본 계획을 게시한 뒤 추가 가설 탐색을 중단하고 완만한 전환 후보 검사를 생략한다. |

기본 마감 25 ms에서 제어 계산이 20 ms 이상이면 `full`에서 `reduced`로, 25 ms 이상이면 어느 단계에서든 `primary_only`로 내려간다. 15 ms 이하가 8회 연속이면 한 단계 복구한다. 적응을 켠 상태에서 현재 주기가 가드 진입 전에 이미 20 ms를 썼다면 그 주기의 완만한 전환 시도도 생략한다. 마감을 바꾸면 이 기준도 비례해서 바뀐다. 관측 장애물에 대한 경로 탐색, 경로 유효성 검사, 독립 제동 가드, 마감 초과 시 정지는 모든 단계에서 수행한다. 이미 실행 중인 GPU 배치는 끝까지 수행하므로 작업 시작 시한이 완료 시한을 보장하지는 않는다.

동일 시드로 OFF와 ON을 비교하는 명령이다.

```bash
for mode in off on; do
  python3 experiments/berlin-official/strict_panel.py "compute-$mode" 178876957 \
    --control-profile tracker --max-speed 9.0 --adaptive-compute "$mode"
done
```

`control.csv.scenario.csv`의 `compute_level`은 해당 주기에 사용한 단계이고 `smoothing_budget_allowed`는 시간 예산이 전환 검사를 허용했는지를 나타낸다. 실제 전환 검사 여부는 `transition_tested`에 기록한다. 두 실행의 `control.csv`에서 `compute_ms`의 p95/p99와 마감 초과 횟수를, `gpu.csv`에서 선택 배치의 후보 수를, 공식 주행 결과에서 충돌·완주·랩타임을 비교할 수 있다.

## 속도에 따라 달라지는 추종기와 가드

잔차망을 끈 하이브리드 `tracker`의 기본 상한과 설정 가능한 최대 상한은 9.0 m/s다. 매 제어 주기에 측정 속도와 다음 계획 주기까지 도달 가능한 목표 속도 중 큰 값으로 정지 거리와 회피 준비 거리를 계산한다. 상한을 운행 중인 속도보다 낮게 지정해도 실제 감속이 끝날 때까지 그 속도에 필요한 공간을 확인한다.

잔차 없는 tracker의 기본 종가속도는 8.0 m/s², 계획 감속도는 6.0 m/s², 횡가속도 한계는 9.2 m/s²다. 아래 표에는 계획 감속도와 지연 0.20초, 정지 여유 0.12 m를 적용했다. 각 행은 차량이 해당 상한에 이미 도달한 경우다.

| 속도 | 필요한 관측 정지 거리 | 열린 구간 계획 길이 | Race 재진입 전 연속 확인 시간 |
|---|---:|---:|---:|
| 3.5 m/s | 1.84 m | 6.00 m | 0.274초 |
| 4.6 m/s | 2.80 m | 6.00 m | 0.279초 |
| 5.5 m/s | 3.74 m | 6.00 m | 0.282초 |
| 9.0 m/s | 8.67 m | 9.60 m | 0.257초 |

속도가 높아지면 회피 준비 거리와 추종 선행 거리가 늘고, 계획을 재사용할 수 있는 시간과 완만하게 조향을 전환할 수 있는 시간이 줄어든다. Race 판단에는 정지 거리까지 이어지는 LiDAR 관측, 예상 횡방향 오차, 실제 RaceTLN 조향에서의 횡가속도 한계가 적용된다. 계획 길이와 지도 스냅샷 반경은 속도에서 계산한다. 계획 길이는 LiDAR의 사용 가능 거리(최대 18 m)에서 차체 여유 0.75 m를 뺀 범위를 사용하며, 센서 거리가 짧아지면 허용 속도도 낮아진다. 가까운 장애물 통과에는 기존 0.125 m 경로 간격을 사용한다. 필요한 정지 거리를 확인할 수 없으면 Race가 해제된다.

가드는 Gym 전진 속도 응답에 맞춰 가속 명령의 상한을 `실측 속도 + 설정 가속도 / 4.755`로 계산한다. 요청 속도, 센서 범위와 조향이 허용하는 한도 안에서 실제로 발행할 명령을 두 차량 모델로 검사한다. 원래 속도가 거부되고 같은 조향에서 낮은 속도가 통과하면, 두 속도 사이를 최대 네 번 더 검사해 통과한 속도를 채택한다. 넓은 회피 통로에서는 선택된 경로를 따라 LiDAR 관측과 차체 여유가 연속된 거리만큼 통과 속도를 높일 수 있다. 양의 속도 후보는 속도에 따라 달라지는 명령 유지 시간 이후 정지할 때까지 차체 전방의 관측 자유 공간이 이어져야 한다. 첫 감속 후보는 계획 감속도와 명령 유지 시간으로 계산한다. 정지 명령에는 미관측 구간에서도 제동할 수 있도록 물리 충돌 검사를 적용한다.

9 m/s 회귀 테스트는 Berlin 지도를 두 배로 확대한 직선에서 18 m 모의 관측 후 Race 판단, 경로 생성, 최종 가드가 9 m/s를 허용하는지 확인한다. 10 m만 관측하거나 전방 12 m에 장애물이 있으면 전속력 명령이 거부된다. 이 직선 회귀 테스트는 계획 감속도 3 m/s²를 명시한다. 폐루프 측정에서는 속도 상한과 외부 오도메트리가 기록한 실제 최고 속도를 따로 집계한다.

이전 속도 설정(커밋 `aeb86ab`)에서는 시드 99912391의 기존 녹화 25~42초에서 추출한 561개 스캔을 동일한 자세로 대조했다. 단독 기준선 판단에서 Race를 허용한 입력은 이전 버전 102개, 해당 커밋 76개였다. 가드만 따로 각 입력에서 초기화해 직전 기록 명령을 검사했을 때 두 버전 모두 양의 속도 요청을 0으로 바꾼 경우는 0건이었다. 폐루프 완주율, 랩타임 및 전체 제어 주기의 25 ms 마감은 별도 주행 평가 대상이다. [원본 녹화](experiments/berlin-official/transition-d7e553f/recordings.json)

같은 시드와 바이너리에서 상한만 바꾸는 비교 명령이다. 주기별 기준 속도, 필요 정지 거리, 계획 최대 사용 시간, 가드 예측 시간은 `control.csv.scenario.csv`의 `envelope_speed_mps`, `required_stop_m`, `plan_age_limit_s`, `guard_preview_s`에서 확인할 수 있다.

```bash
for cap in 4.6 5.5 9.0; do
  python3 experiments/berlin-official/strict_panel.py "tracker-9mps-compare-$cap" 178876957 \
    --control-profile tracker --max-speed "$cap" --transition-smoothing both --same-side-pairs on
done
```

**전환 수정 전 기준은 잔차망을 끈 하이브리드 `tracker`이며 속도 상한은 4.6 m/s다.** Berlin 정방향에서 사전 추첨한 새 시드 30개 중 **27개(90%)가 180초 무충돌 10랩 이상**, **24개(80%)가 엄격 무정지 기준까지** 충족했다. 총 316랩을 완주했고 공식 충돌은 0건이었다. [30개 시드별 결과와 실패 기록](experiments/berlin-official/tracker-holdout30/README.md)

## 회피 진입과 복귀

이 브랜치의 `tracker`는 Race→Avoid, 장애물 통과가 관측되어 Avoid에서 기준선 복귀를 시작하는 시점, Avoid→Race에서 최대 0.25초 동안 완만한 조향 후보를 확인한다. 모드 전환과 목적 모드의 속도 명령은 즉시 적용한다. 후보 조향은 직전에 발행한 명령에서 초당 1.2 rad 이내로 움직인다. 조향 지연을 반영한 0.35초 예측이 원래 명령의 궤적에 가까워지는지, 차폭 양쪽과 중앙에 최근 LiDAR 자유 공간이 있는지, 벽과 장애물을 피해 제동할 여유가 있는지 확인한다. 한 검사라도 실패하면 해당 전환의 완화를 중단하고 그 주기부터 원래 명령과 보호 절차를 사용한다.

`scenario_smooth_entry`와 `scenario_smooth_exit`는 독립적인 ROS 파라미터다. 잔차 없는 하이브리드 추종기는 둘 다 기본으로 켠다. `control.csv.scenario.csv`의 `transition_tested`와 `transition_smoothed`는 후보 검사와 채택 여부를 기록한다. 아래는 같은 회귀 시드에서 네 설정을 비교하는 명령이다. 호스트에서 아래 빌드 절차를 먼저 마쳐야 한다.

```bash
for arm in off entry exit both; do
  python3 experiments/berlin-official/strict_panel.py "transition-$arm" 178876957 \
    --control-profile tracker --max-speed 4.6 --transition-smoothing "$arm" --same-side-pairs off
done
```

진입·복귀 완화를 함께 켠 두 시드에서 각각 180초 무정지·무충돌 10랩을 완주했다. 1001은 평균 랩이 16.573 → 16.398초, 99912391은 16.413 → 16.498초였다. 두 주행에서 남은 감속 구간은 Avoid가 연속 장애물 사이에서 중앙으로 복귀하거나 반대쪽으로 건너갈 때 관측됐다. [측정 결과·궤적·다음 수정 계획](experiments/berlin-official/transition-d7e553f/README.md) · [두 주행의 ROS 2 bag](https://github.com/pineapple3544/RouterTLN/releases/tag/berlin-transition-d7e553f-bags)

## Avoid 내부의 연속 장애물 경로

잔차 없는 `tracker`는 LiDAR로 관측한 두 장애물이 가까이 있고 두 번째 장애물을 최근 0.20초 안에 확인했으면, 첫 장애물을 피하던 쪽으로 두 번째 장애물까지 지나는 후보도 평가한다. 기존 Hybrid A* 경로와 두 번째 장애물 1.25 m 이상 뒤의 같은 단면에서 비교한다. 조향 지연과 조향 속도, 회전 중 차체가 차지하는 공간, 제동에 필요한 관측 자유 공간을 확인한다. 예상 통과 시간이 0.025초 넘게 줄고, 각 장애물에 대한 추정 여유 손실이 0.015 m 이하이며 점유 격자 여유 손실이 0.01 m 이하일 때 채택한다. 선택된 주기의 경로 이름은 `scenario_pair_track`이다.

시드 1001의 기존 녹화에서 LiDAR와 기록 자세로 재구성한 두 시점이 회귀 테스트에 들어 있다. 3랩 60.964초 입력에서는 같은 쪽 후보를 선택했고, 11번째 배치 200.364초 입력에서는 기존 경로를 유지했다. 테스트는 기록된 자세에서의 계획 결정을 검증한다. 수정 후 폐루프 랩타임과 충돌률은 아직 측정하지 않았다. [테스트 입력](tests/fixtures/pair-passage) · [원본 녹화와 이전 주행 결과](experiments/berlin-official/transition-d7e553f/README.md)

ROS 파라미터는 `scenario_same_side_pairs`이며 잔차 없는 하이브리드 추종기에서 기본으로 켜진다. 같은 바이너리와 전환 설정으로 기존 30시드 패널을 비교할 수 있다.

```bash
for arm in off on; do
  python3 experiments/berlin-official/strict_panel.py "pair-$arm" \
    --control-profile tracker --max-speed 4.6 --transition-smoothing both --same-side-pairs "$arm"
done
```

## 새 시드 30개 주행 결과

| 요청 장애물 수 | 엄격 통과 | 180초 무충돌·10랩 이상 | 시드별 최고 랩 평균 | 첫 랩 포함 평균 랩타임 | 완주한 고유 배치 |
|---|---:|---:|---:|---:|---:|
| 1개 | 9/10 | 10/10 | 14.415초 | 14.890초 | 108개 |
| 3개 | 6/10 | 8/10 | 15.201초 | 15.819초 | 102개 |
| 5개 | 9/10 | 9/10 | 15.618초 | 16.627초 | 98개 |
| 전체 | 24/30 | 27/30 | 15.078초 | 15.779초 | 308개 |

기본 `race_manager`가 매 랩 장애물을 다시 배치했다. 중복을 제외하면 **308개 배치에서 한 랩 이상 완주**했고, 각 주행의 마지막 미완주 랩까지 포함하면 336개 배치를 관측했다. 180초 완주율의 표본은 30개 시드다. 랩타임은 실패 시드가 완주한 랩도 포함해 시드별로 평균을 낸 값이다. [랩별 배치 ID](experiments/berlin-official/tracker-holdout30/layouts.csv) · [사전 추첨 순서와 실행 조건](experiments/berlin-official/tracker-holdout30/manifest.json)

두 수동 주행에서 장애물을 통과한 뒤 기준선 쪽으로 조향하면서 속도가 떨어지는 구간을 확인했다. 시드 1001에서는 회피 진입 때도 조향 명령이 한 번에 0.245 rad 바뀌었다. 다음 실험에서 진입 곡률을 완만하게 잇는 효과와 장애물 통과 후 복귀를 늦추는 효과를 각각 비교한다. [구간별 근거·다음 수정 계획·ROS 2 bag](experiments/berlin-official/avoid-exit-review/README.md)

## 추종기 수정 전후 비교 · 기존 9개 시드

장애물 1·3·5개 조건마다 기존 회귀 시드, 신규 개발 시드, 별도 확인 시드를 하나씩 사용했다. 속도 상한은 양쪽 모두 4.6 m/s였다.

| 지표 | 기존 하이브리드 추종기 (`5ca4229`) | 현재 추종기 |
|---|---:|---:|
| 엄격 통과 | 8/9회 | **9/9회** |
| 전체 완주 랩 합계 | 87랩 | **100랩** |
| 공식 충돌 | 0건 | **0건** |
| 시드별 최고 랩 평균 | 15.340초 | **14.836초** |
| 첫 완주 랩을 포함한 시드별 평균 랩타임의 평균 | 16.050초 | **15.675초** |
| 제어 연산 25 ms 초과 | 0회 | **0회** |

통과하려면 180초 동안 10랩 이상을 기록하고, 공식 충돌·텔레포트·제어 오류가 모두 0건이어야 한다. 출발 후 외부 오도메트리에서 속도 0.12 m/s 이하로 기록된 구간과 위치 변화로 판정한 정지 구간도 각각 0초여야 한다. 랩타임 두 행은 양쪽 모두 통과한 **같은 8개 시드**만 비교했다. 그중 7개에서 최고 랩이 빨라졌고 1개는 같았다. 별도로 추첨한 마지막 3개 시드는 모두 통과했다. [실행별 판정·바이너리 해시·중간 후보 결과](experiments/berlin-official/tracker-envelope-results.json)

## 한 제어 주기에서 일어나는 일

1. **위치와 통로를 추정한다.** LiDAR 스캔을 Berlin 정적 지도에 정합해 차량의 위치와 방향을 추정한다. 광선이 지나간 공간, 반사점, 미관측 공간을 구분하고 근접 반사점을 묶어 장애물을 추정한다. 랩이 바뀌면 이전 장애물 관측과 경로 캐시를 초기화한다. 시뮬레이터의 실제 장애물 배치와 자차 위치는 외부 평가기가 결과를 대조할 때 사용한다.
2. **Race와 Avoid 중 제어 명령을 낼 쪽을 선택한다.** 차가 기준선에 가깝고 전방 차체 폭과 가시 거리가 충분한 상태가 0.20초 이어지면 CPU의 RaceTLN이 조향·속도를 제안한다. 그 외에는 비동기 플래너가 만든 경로를 현재 점유 격자로 다시 검사하고 기하 제어기가 추종한다. 플래너는 CUDA로 경로 후보를 병렬 평가하고, 좁은 통로에서는 조향 변화와 차체 앞뒤의 이동을 고려해 탐색한다.
3. **조향과 속도를 함께 정한다.** 열린 구간에서는 조향 지연을 반영한 차축 위치에서 목표점을 계산한다. RaceTLN과 추종기가 같은 방향을 제안하고 양쪽 속도 한계에 여유가 있을 때 더 가속한다. 회피 구간에서는 장애물 양쪽 면적에서 가까운 벽 끝을 찾아 통과 방향을 정하고, 미래 자세에서 멈출 공간까지 점검한다.
4. **독립 보호기가 최종 명령을 검사한다.** 즉시 제동과 명령 유지 후 제동을 모두 검사한다. 일반 속도 후보가 거부되면 0.30초 유지 검사까지 통과한 저속 후보를 쓸 수 있다. 안전한 명령을 찾지 못하면 제동한다. CPU 제어 주기는 25 ms(40 Hz), 센서 타임아웃은 150 ms다.

장애물 3개 시드 `1691928154`가 이 변경을 잘 보여준다. 실패 직전 같은 스캔에서 장애물 왼쪽 여유를 트랙 단면으로만 재면 1.73 m였지만, 굽이 안쪽으로 튀어나온 벽 끝까지는 0.63 m였다. 벽 끝을 반영한 탐색은 오른쪽 통로를 골랐다. 기존 주행은 2랩 뒤 정지했고, 수정 후에는 11랩을 완주했다. [실패 분석과 시드별 랩타임](experiments/berlin-official/tracker-envelope.md)

## 잔차를 끈 이유

이전 커밋에서 같은 3개 시드를 사용해 기존 v17 호환 설정, 하이브리드 추종기, 같은 추종기에 제어 잔차를 켠 설정을 비교했다. 두 하이브리드 설정 모두 3/3회 통과했다. 잔차를 끈 쪽은 총 32랩과 최고 랩 평균 15.443초, 켠 쪽은 31랩과 15.660초였다. 현재 하이브리드 모드는 가중치 파일을 명시하면 제어 잔차를 비교할 수 있고, 검증한 `tracker`에서는 제어·경로 잔차 추론이 모두 꺼진다. [세 설정의 주행 결과](experiments/berlin-official/hybrid-control-comparison.md)

## 이전 Docker 빌드와 Berlin 주행 재현

검증 환경은 WSL Ubuntu, Docker의 NVIDIA GPU 지원, ROS 2 Humble, RTX 5070 Ti다. 개발 이미지는 강사 제공 `misys:forza_full`에서 CUDA 12.8과 LibTorch를 사용해 빌드한다. 공식 평가 실행기는 원본 이미지 ID를 고정한다. 아래 명령은 해당 원본 이미지가 로컬에 있는 새 환경을 기준으로 한다. [Dockerfile](docker/Dockerfile) · [공식 실행기와 이미지 ID](experiments/berlin-official/pristine_panel.py)

```bash
git clone --branch codex/clearance-aware-transitions https://github.com/pineapple3544/RouterTLN.git
cd RouterTLN
bash scripts/dev.sh image
docker tag el-native:cuda12.8 el-migration:el-native-dev
docker run -d --name router-v3-official-1126 --gpus all --shm-size=2g \
  --mount "type=bind,source=$PWD,target=/workspace,readonly" \
  --mount type=volume,source=routertln-tracker-build,target=/build \
  el-migration:el-native-dev
docker exec router-v3-official-1126 bash /workspace/scripts/build.sh
```

빌드 스크립트는 Release 빌드 후 CTest를 실행한다. 아래는 호스트의 저장소 루트에서 장애물 5개의 기존 회귀 시드 하나를 180초 동안 돌리는 예다. 실행기가 빌드 컨테이너에서 제어기 바이너리를 복사하고 원본 시뮬레이터, 배치기, 채점기를 띄운다. 새 주행을 측정할 때는 새 패널 이름을 사용한다. [패널 실행기](experiments/berlin-official/strict_panel.py)

```bash
python3 experiments/berlin-official/strict_panel.py tracker-example 178876957 \
  --control-profile tracker --max-speed 4.6
```

결과는 `runs/official-20261126/pristine-berlin/tracker-example/r1-178876957-5/`에 저장된다. `verdict.json`에는 엄격 통과 여부, `race_result*.json`에는 공식 랩·충돌 기록, `drive/control.csv.scenario.csv`에는 제어 주기별 선택 이유와 잔차 추론 여부가 기록된다. 인자에서 시드를 생략하면 실행기의 기존 30개 시드 패널을 돈다. 위 표의 9개 시드와 실행 방법은 별도로 기록했다. [9개 시드 재현 방법](experiments/berlin-official/tracker-envelope.md)

ROS 노드를 직접 실행할 때는 `mode:=scenario`, `scenario_hybrid_control:=true`, `scenario_verify_track_join:=true`, `max_speed:=4.6`을 함께 지정하고 잔차 체크포인트는 비워 둔다. `mode:=scenario`만 지정하면 기존 시나리오 설정이 선택된다.

## 코드와 실험 기록

| 살펴볼 내용 | 위치 |
|---|---|
| LiDAR 정합과 위치 추정 | [scan_localizer.hpp](include/el/scan_localizer.hpp) |
| Race/Avoid 전환과 ROS 명령 발행 | [node.cpp](src/node.cpp) |
| 비동기 경로 계획, 경로 추종, 속도 결정 | [scenario_driver.cpp](src/scenario_driver.cpp) · [CUDA 후보 평가](src/scenario_plan.cu) |
| 통로 탐색과 독립 제동 검사 | [passage_search.hpp](include/el/passage_search.hpp) · [section_router.hpp](include/el/section_router.hpp) |
| WSP·경로 잔차·GPU 계산량 비교 | [Berlin 실험 색인](experiments/berlin-official/README.md) · [경로 보정 대조 실험](experiments/berlin-official/path-delta-ablation.md) |
| 고정 장애물로 평가한 이전 버전 | [v1.5 코드와 평가 결과](https://github.com/pineapple3544/RouterTLN/tree/v1.5) |

## 이전 평가용 실행 파일

평가한 Linux x86-64 제어기와 실행 스크립트는 [docker/final-demo-reference](docker/final-demo-reference)에 있다. 강의 원본 Docker 이미지 `misys:forza_full`과 NVIDIA GPU를 준비하고 저장소 루트에서 실행한다. 첫 명령으로 이동한 뒤 설치 파일을 한 번 내려받으면 오프라인으로 주행할 수 있다.

```bash
cd docker/final-demo-reference
./fetch-installer.sh
sha256sum -c SHA256SUMS
DEMO_FROM_INSTALLER=1 ./run.sh 5 1001 --rviz
```

인자는 장애물 수와 시드 순서다. 화면 없이 주행하려면 `--rviz`를 생략한다. [Docker 이미지 빌드와 사용법](docker/final-demo-reference/README.md) · [설치 파일 다운로드](https://github.com/pineapple3544/RouterTLN/releases/tag/final-demo-reference-v1)

</details>
