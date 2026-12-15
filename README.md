# GeoPilot 관전 패치

기존 Pace 이미지 `misys:final_demo`를 그대로 사용한다. 원본 race_manager 기록 창과 강의 3D RViz가 따로 열리며, RViz에는 첫 배치부터 매 랩 새 장애물이 한꺼번에 나타난다. 기록 창은 첫 채점 파일이 만들어지면 열린다. 새로 빌드하거나 제출 컨테이너를 지울 필요가 없다.

## 처음 받기

WSLg 또는 Ubuntu 데스크톱의 **호스트 터미널**에서 실행한다. Docker와 NVIDIA GPU가 연결돼 있어야 한다.

```bash
git clone --depth 1 --single-branch -b codex/geopilot-view https://github.com/pineapple3544/RouterTLN.git ~/GeoPilot-View
```

이미 이 폴더가 있으면 다음 한 줄로 갱신한다.

```bash
git -C ~/GeoPilot-View pull --ff-only
```

## 기존 폴더에 적용

```bash
bash ~/GeoPilot-View/install.sh ~/GeoPilot-Pace
cd ~/GeoPilot-Pace/pace
bash run.sh 5 2026
```

설치 위치가 `~/GeoPilot` 또는 `~/autodrive/GeoPilot-Pace`라면 해당 경로를 쓴다. 경로를 생략하면 세 위치 중 한 곳만 존재할 때 자동으로 찾는다. 이미 실행 중인 주행은 그대로 두고 다음 주행부터 적용한다.

- `61a8b24` 또는 `7cc8ada`의 깨끗한 main 체크아웃은 포함된 Git 번들로 [cbca57d](https://github.com/pineapple3544/RouterTLN/commit/cbca57d2eede82da47f58f973a4638262a52c187)까지 오프라인으로 갱신한다. 깊이 1 복제본도 지원한다.
- 같은 버전에 재적용하면 파일을 확인한다. 기존 `pace/results/`와 이미지, 컨테이너는 유지한다.
- 다른 버전이나 추적 중인 파일의 수정 사항이 있는 경우 기존 폴더를 덮어쓰지 않는다. 아래 독립 실행 명령을 사용할 수 있다.

## 패치 폴더에서 바로 실행

기존 저장소가 없어도 설치된 Pace 이미지로 실행할 수 있다. 첫 줄은 파일과 이미지만 확인하고, 둘째 줄은 주행을 시작한다.

```bash
bash ~/GeoPilot-View/install.sh --check
bash ~/GeoPilot-View/run.sh 5 2026
```

첫 숫자는 장애물 수(1·3·5), 두 번째는 시드다. 기본은 3D 관전이며 `--rviz`는 2D 관전, `--lidar-only`는 기록 창 없이 LiDAR 추정 장애물만 표시, `--headless`는 화면 없이 주행한다. 독립 실행 로그는 `~/GeoPilot-View/pace/results/`에 남는다. 기존 이름의 컨테이너를 재사용하려면 호스트에서 `bash ~/GeoPilot-View/pace/run_demo.sh 5 2026`을 실행한다.

관전 모드의 RViz는 `/sim/obstacles/markers`로 실제 장애물 배치(GT)를 표시한다. 제어기는 센서 입력으로 `/scan`만 구독한다. 원본 시뮬레이터, race_manager, 제어기, 이미지 안의 `/home/misys/run_demo.sh`는 수정하지 않는다. 화면에서도 GT를 제외하려면 `--lidar-only`를 붙인다.
