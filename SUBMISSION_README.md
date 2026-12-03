# RouterTLN — 최종 제출 (자율주행프로그래밍 1조)

LiDAR 스캔만으로 Berlin 트랙을 달리는 F1TENTH 제어기다. 기준선이 비어 있으면 학습된 RaceTLN이 조향·속도를 내고, 장애물이 있으면 CUDA로 경로 후보를 평가하는 비동기 플래너와 기하 추종기가 회피한다. 모든 명령은 독립 보호기가 제동 가능 여부를 검사한 뒤 발행한다. 저장소: <https://github.com/pineapple3544/RouterTLN>

## [레이스 스택 사용법]

아래 명령을 그대로 복사해 실행한다. ROS 환경 설정(`source`)은 스크립트가 처리한다. **NVIDIA GPU와 `--gpus all`이 필요하다** (경로 플래너가 CUDA로 동작한다).

**1. 설치** (`misys:final_demo`를 받았다면 건너뛴다)

```bash
# 호스트에서
docker run -it --gpus all --name final_demo misys:forza_full bash
# 컨테이너 안에서
curl -fsSL https://raw.githubusercontent.com/pineapple3544/RouterTLN/main/install_final_demo.sh -o install_final_demo.sh
sudo bash install_final_demo.sh
# "[install] OK"가 나오면 호스트에서
docker commit final_demo misys:final_demo
```

실패하면 실패한 단계와 로그 경로(`~/routertln-install.log`)를 출력하고 멈춘다. 다시 실행하면 끝난 단계는 건너뛴다. 평가 PC의 RTX 3080(`sm_86`)은 기본으로 포함되고, 설치 중 감지한 GPU 아키텍처도 자동으로 추가된다.

**2. 데모 실행**

```bash
xhost +local:        # 호스트에서, RViz 창을 띄울 때만
docker run -it --gpus all -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix misys:final_demo bash
~/run_demo.sh 1      # 랩마다 장애물 1개
~/run_demo.sh 3      # 랩마다 장애물 3개
~/run_demo.sh 5      # 랩마다 장애물 5개
```

- 두 번째 인자는 race_manager 시드다 (기본 `2026`). 예: `~/run_demo.sh 5 3105`
- 장애물 배치와 랩타임·충돌 기록은 기본 이미지의 `race_manager_launch.xml`을 수정 없이 사용한다 (`map_name:=berlin`).
- 평가와 같이 10랩 또는 주행 180초 중 먼저 오는 조건에서 끝난다. **Ctrl-C**로 일찍 끝낼 수 있다. 끝나면 race_manager 요약(최고 랩, 충돌 수)을 출력한다.
- 결과: `/workspace/runs/demo-<시각>-obs<N>-seed<S>/` (`race_result_*.json`, 제어기 기록 `drive/control.csv*`, 로그)
- 화면이 없으면 `DEMO_HEADLESS=1 ~/run_demo.sh 1`

장애물 수와 관계없이 설정은 하나다: `mode=scenario`, 하이브리드 `tracker`, 잔차망 끔, 속도 상한 9.0 m/s, 적응형 연산·같은 쪽 장애물 쌍·회피 진입/복귀 완화 켬, 제어 주기 25 ms (`experiments/berlin-official/run_release.py`와 동일). 세 평가 주행 사이에 매개변수를 바꾸지 않는다.

## [변경 사항들]

`misys:forza_full` 대비 설치 스크립트가 추가하는 것의 전부다. **F1TENTH Gym, `race_manager`, `forza_ws`의 소스와 설정은 수정하지 않는다.**

| 구분 | 경로 / 패키지 | 내용 |
|---|---|---|
| apt 패키지 | `cuda-toolkit-12-8`, `gcc-11`/`g++-11`, `ninja-build`, `libyaml-cpp-dev`, `libpng-dev`, `nlohmann-json3-dev`, `libeigen3-dev`, `python3.10-dev`, `python3-scipy`, `rsync` | 빌드 도구와 CUDA. 이미 있는 패키지는 건너뛴다 |
| LibTorch | `/opt/libtorch` (2.9.1+cu128) | 신경망 추론 |
| 라이브러리 경로 | `/etc/ld.so.conf.d/routertln.conf` | LibTorch와 CUDA 런타임 경로 |
| 코드·모델·맵 | `/home/misys/RouterTLN` | 저장소 전체 (`models/`, `maps/berlin/` 포함) |
| 링크 | `/workspace` → `/home/misys/RouterTLN`, `/build` → `.../build` | 스크립트와 기본 매개변수가 쓰는 경로 |
| 맵 | `forza_ws/race_stack/stack_master/maps/berlin` | 최신 `misys:forza_full`에는 강사가 배포한 Berlin 평가 맵(race_stack `a30af44`)이 있고, RouterTLN `maps/berlin`과 파일이 동일함을 설치 중에 확인한 뒤 그대로 둔다. 이 맵이 없는 이전 이미지에서만 `/workspace/maps/berlin` 링크를 추가한다 |
| Gym 캐시 | F1TENTH Gym `__pycache__`의 numba 캐시 | 첫 주행에서 커널 컴파일로 센서가 늦어져 멈추는 것을 막기 위해 설치 중 한 번 컴파일한다 |
| 실행 파일 | `~/run_demo.sh`, `~/README.md` | 데모 실행기와 이 문서 |

## [내부 조사가 요구되는 파일들]

`git log --stat --author="<이름>"` 결과를 기준으로 팀원별로 정리한다. 한 파일 안에서 함수별 담당자가 다르면 해당 함수 위에 `// <함수> 함수는 <이름> 담당` 주석을 단다. 전체 커밋 기록: `/home/misys/git_commit_history.txt`, 저장소(`.git` 포함): `/home/misys/RouterTLN`

### 최종 코드

| 팀원 (git 계정) | 파일 / 함수 | 내용 |
|---|---|---|
| 고낙연 (`pineapple4566`, `KN_Yeon`) | 확인 필요 | |
| 김주환 (`Zoe Kim`) | `install_final_demo.sh`, `run_demo.sh`, `SUBMISSION_README.md` | 설치 스크립트, 데모 실행기, 제출 문서 |
| 김주환 (`Zoe Kim`) | `docs/hardcoding-audit.md`, `docs/eval-obstacle-behavior.md` | 하드코딩·GT 점검, 공식 장애물 동작 분석 |
| 장훈기 | 확인 필요 | |
| 장현서 | 확인 필요 | |

### 최종 코드에 포함되지 않은 중간 결과물 (팀원 동의 후 기재)

| 팀원 | 위치 | 내용 | 최종 코드에 포함되지 않은 이유 |
|---|---|---|---|
| 김주환 | 브랜치 `Juhwan_Kim-eval-prep` | CPU 전용 빌드, 10·20랩 장기 주행 테스트 도구, 스캔 노이즈 주입, 제어기 안정화 옵션 | v1 기준 작업으로, v3에서 구조가 바뀌어 대체됨 |
| 확인 필요 | | | |

**GT 사용 여부:** 제어기가 구독하는 토픽은 `/scan` 하나다 (`src/node.cpp`의 `create_subscription`은 이것뿐이다). `/car_state/odom_GT`는 race_manager 채점기와 실행기의 관측 노드가 판정에만 쓴다.

**하드코딩 여부:** 주행 경로의 소스에 웨이포인트 인덱스, x/y 좌표, 구간 번호, 시드별 상수가 없다. 점검 방법과 결과: `docs/hardcoding-audit.md`

## [자체 평가 결과]

`/home/misys/final_demo.mp4`의 세 주행(장애물 1·3·5개, 각 최대 3분 또는 10랩)에서 측정한 값이다. best lap time은 highest lap count를 기록한 연속 무충돌 구간 안의 랩 중 가장 빠른 랩이다.

| 항목 | 값 |
|---|---|
| obs1_best_lap_time | TBD 초 |
| obs1_highest_lap_count | TBD 랩 |
| obs3_best_lap_time | TBD 초 |
| obs3_highest_lap_count | TBD 랩 |
| obs5_best_lap_time | TBD 초 |
| obs5_highest_lap_count | TBD 랩 |

참고: 개발 중 사전 추첨한 새 시드 30개로 같은 조건을 반복 측정한 결과는 `experiments/berlin-official/tracker-holdout30/`에 있다 (27/30 무충돌 10랩 이상, 시드별 최고 랩 평균 15.078초).
