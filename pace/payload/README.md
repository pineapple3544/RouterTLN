# GeoPilot Pace · Berlin 주행 및 평가 안내

## [레이스 스택 사용법]

**이미 컨테이너 안이라면 1번부터 시작하세요.** GPU나 화면이 연결되지 않았다면 2번에서 Ubuntu 호스트 터미널로 돌아가세요. `docker` 명령은 호스트에서만 입력합니다. 외부 인터넷이나 Git 저장소가 없어도 이 이미지로 주행할 수 있습니다.

### 1. 컨테이너 안에서 확인하고 주행하기

아래 네 줄을 순서대로 실행하세요. `nvidia-smi -L`에 GPU가 한 개 이상 나오고, 3D 화면을 쓰려면 DISPLAY 값과 X11 소켓이 있어야 합니다. 예를 들어 `:0`이면 `X0`입니다.

```bash
cd /home/misys
nvidia-smi -L
echo "$DISPLAY" && ls /tmp/.X11-unix/
bash run_demo.sh --check
```

`--check`는 제어기, 강의 설정 5개와 3D RViz 설치를 확인합니다. `Missing submission media`는 영상 또는 발표 PDF가 빠졌다는 경고입니다. 주행은 가능하지만 공식 제출 전에 보완해야 합니다.

**기본 관전 화면과 평가용 화면**

X11 연결이 있으면 `bash run_demo.sh 5 2026`으로 강의 3D RViz와 원본 race_manager 기록 창을 각각 엽니다. `bash run_demo.sh --check-view`는 주행 없이 화면 연결과 관전 기능을 확인합니다. 기록 창은 첫 채점 파일이 생성되면 열립니다. 창 위치와 크기는 직접 조절할 수 있습니다.

기본 관전 화면에는 시뮬레이터의 실제 장애물 배치(GT)가 표시됩니다. RViz에서도 GT를 제외하려면 `bash run_demo.sh 5 2026 --lidar-only`로 실행하세요. 이때는 기록 창을 열지 않습니다. 제어기는 두 방식 모두 센서 입력으로 공식 `/scan`만 사용합니다.

**강의 3D RViz 주행 명령어 형식**

```text
bash run_demo.sh {장애물 수} {seed} --rviz-3d
```

중괄호는 입력하지 마세요. 두 자리에 숫자를 순서대로 넣고 공백으로 구분하세요.

- `{장애물 수}`에는 평가 조건에 맞게 `1`, `3`, `5` 중 하나를 입력하세요.
- `{seed}`에는 해당 조건의 장애물 배치를 정하는 채점 시드(0 이상의 정수)를 입력하세요.
- `--rviz-3d`는 강의 3D RViz 화면을 여는 옵션입니다. 그대로 입력하세요.

아래 예시의 `2026`을 지정된 채점 시드로 바꾸세요. 한 번에 한 줄만 실행하고, 주행이 끝나면 다음 명령을 입력하세요.

```bash
bash run_demo.sh 1 2026 --rviz-3d
bash run_demo.sh 3 2026 --rviz-3d
bash run_demo.sh 5 2026 --rviz-3d
```

`run_demo.sh`는 아래 ROS 2 환경을 자동으로 불러온 다음 Berlin 시뮬레이터, 강의 원본 race_manager, LiDAR 기반 레이스 스택과 선택한 RViz를 시작합니다. 다른 터미널에서 노드를 따로 실행할 필요가 없습니다.

```bash
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
```

2D 화면이나 화면 없는 주행은 아래 예시 중 하나를 사용하세요. 화면 없이도 GPU가 필요합니다.

```bash
bash run_demo.sh 3 2026 --rviz
bash run_demo.sh 1 2026 --headless
```

랩마다 시간과 충돌 수가 표시됩니다. 한 세션에서 연속 10랩을 마치거나 첫 결승선 통과 후 180초가 되면 주행과 채점이 멈춥니다. 터미널에 강의 원본 채점기의 랩별 기록, 충돌 수, 세션 표와 JSON 경로가 표시됩니다. **결과 확인 후 실행한 터미널에서 Ctrl+C를 눌러 RViz와 기록 창을 닫으세요.** 기본 관전 모드에서는 PNG도 저장합니다. `--headless`는 자동 종료됩니다.

10랩을 마친 경우에도 원본 표의 `finished`가 `- (stopped by hand)`일 수 있습니다. 세션 표의 `ended by`에서 `10 laps`를, 실행기에서 `Result · ten_laps`를 확인하세요. 원본 표의 별표는 전체 유효 랩 중 최단 기록입니다. 채점기는 연속 무충돌 랩 수가 가장 많은 세션에서 최단 기록을 고르고, 랩 수가 같으면 최단 랩이 빠른 세션을 선택합니다. `obsN_highest_lap_count`와 `obsN_best_lap_time`이 최종 출력입니다. `/home/misys/results/`의 각 실행 폴더에 `race_result*.json`, `race-manager.log`, `drive/control.csv`가 저장됩니다.

### 2. Ubuntu 호스트에서 GPU와 X11을 연결해 셸 열기

Ubuntu x86-64의 로컬 데스크톱 터미널을 사용하세요. Docker, NVIDIA 드라이버와 NVIDIA Container Toolkit, X11 또는 XWayland, xauth가 필요합니다. 연결을 빠뜨린 기존 셸에서 `export DISPLAY`만 실행해도 GPU와 소켓이 추가되지는 않습니다. 기존 주행이 끝나면 아래 방법 중 하나를 선택하세요.

**실행 스크립트가 있는 경우.** 최신 `pace` 폴더에서 아래 명령을 실행한 후, 새 셸에서 1번을 진행하세요. 모든 주행이 끝나면 `exit`로 셸을 닫습니다. 호스트의 `results/shell-*`에 기록을 복사하고 컨테이너를 종료합니다.

```bash
cd ~/GeoPilot-Pace/pace
bash shell.sh
```

**이미지만 있는 경우.** 호스트의 같은 터미널에서 아래 블록을 실행하세요. `docker image inspect "$image"`가 실패하면 설치된 태그를 `docker image ls`로 확인하세요. `xauth`는 현재 화면의 쿠키만 전달합니다. 쿠키 값은 화면에 출력하거나 공유하지 마세요.

```bash
image=misys:final_demo
docker image inspect "$image" --format '{{.Id}}'
echo "$DISPLAY"
ls /tmp/.X11-unix/
cookie=$(mktemp)
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
id=$(docker run -d --pull=never --network none --gpus all --init \
  -e DISPLAY -e XAUTHORITY=/dev/shm/geo.auth -e QT_X11_NO_MITSHM=1 \
  -e QT_QPA_PLATFORM=xcb -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro --entrypoint sleep "$image" infinity)
docker exec -i "$id" bash -c 'umask 077; cat > "$XAUTHORITY"' < "$cookie"
rm -f -- "$cookie"
docker exec -it -w /home/misys "$id" bash --noprofile --norc
```

새로 열린 셸에서 1번의 명령을 실행하세요. `could not connect to display`가 나오면 원래 Ubuntu 데스크톱에서 `DISPLAY`와 `XAUTHORITY`가 올바른지 확인하고 새로 연결하세요. 현재 화면에 대한 인증이 없는 상태에서 `xhost +`로 접근을 개방하지 마세요.

**수동 연결을 마친 경우.** 컨테이너 안에서 `exit`를 입력한 뒤, 위에서 `id`를 설정한 동일한 호스트 터미널에서 기록을 저장하고 이 컨테이너만 종료합니다.

```bash
out=$(mktemp -d "$PWD/geopilot-results-XXXXXXXX")
docker exec "$id" tar -C /home/misys/results -cf - . | tar --no-same-owner -C "$out" -xf -
echo "$out"
docker stop "$id"
```

**주행만 바로 시작하려면** 호스트에서 `cd ~/GeoPilot-Pace/pace` 후 `bash run.sh 5 2026 --rviz-3d`를 실행해도 됩니다. 셸 방식과 동시에 실행하지 마세요.

### 강의 3D RViz와 장애물 표시

설치 과정에서 강의의 `forza_rviz.rviz`와 `ego_racecar.xacro`를 읽고 표시 플러그인을 오프라인으로 빌드한다. 화면 설정, 차체, 기준선과 트랙 경계, 플러그인은 `/opt/routertln/course`에 설치된다. 주행 시 인터넷 연결과 추가 빌드가 필요 없다. 차량 위치는 LiDAR로 추정하며 바퀴는 중립 각도로 표시한다. **Views**에서 **Current View**를 접은 뒤 **Start corner** 또는 **Hairpin**을 더블클릭하면 해당 구간을 확대할 수 있다. **No tf data**가 표시될 수 있다. 시뮬레이터 TF 연결은 차단한 상태로 두고 **Ego Robot (LiDAR)**와 지도 표시를 확인한다.

기본 관전 모드에서는 2D와 3D RViz가 `/sim/obstacles/markers`를 받아 첫 배치부터 매 랩 실제로 생성된 장애물을 한꺼번에 표시한다. `--lidar-only`에서 보이는 상자는 이번 랩에서 LiDAR로 감지한 장애물이다. 관측이 끊기면 마지막 추정 위치에 남고, 다시 감지하면 갱신된다. **Obstacles**로 표시를 끄고 켤 수 있다. 정적 지도와 LiDAR로 추정한 차량 위치를 이용해 결승선 통과를 판단하고, 랩이 바뀌거나 차량 재배치로 추정 위치가 크게 바뀌면 표시를 초기화한다. 직전 랩과 위치가 겹치는 상자는 새 반사점으로 다시 확인한다. 표시 기록은 RViz 안에서만 사용하며 제어기와 채점기로 전달하지 않는다.

### 충돌 후 RViz에서 다시 출발하기

1. `--rviz` 또는 `--rviz-3d`로 실행한다. 충돌로 차가 멈추면 RViz 위쪽의 **2D Pose Estimate**를 누른다.
2. 레이스라인을 따라 충돌 지점보다 **3m를 넘게 뒤쪽**의 빈 차로를 누르고 진행 방향으로 드래그한 뒤 놓는다. 경계 오차를 감안해 3m보다 여유를 둔다. 충돌 지점 앞으로 옮기면 새 세션이 열리지 않는다.
3. 원본 Gym 브리지가 `/initialpose`를 적용한다. 별도 노드 `manual_relocalization`은 메시지 도착만 감지하고 `/el/reset_memory`에 빈 요청을 한 번 보낸다. 제어기는 직접 위치를 받지 않고 LiDAR로 다시 위치를 추정한다. 요청 결과는 주행 폴더의 `manual-reset.log`에서 확인한다. 주행 중에는 초기화가 거절될 수 있다.
4. 장애물 배치와 180초 제한은 유지된다. 재배치 직후의 부분 랩은 점수에서 제외한다. 최종 출력은 공식 채점기가 인정한 한 세션 안에서 완주 랩 수와 최고 랩을 함께 고른다.

### 원본 컨테이너에 설치하기

원본 컨테이너에 같은 데모를 설치하는 절차도 호스트에서 시작한다. 원본 이미지가 이미 로컬에 있어야 한다. 아래 예시는 새 컨테이너를 만들며 네트워크에 연결하지 않는다.

```bash
image=misys:final_demo
id=$(docker create --pull=never "$image")
docker cp "$id:/home/misys/install_final_demo.sh" ./install_final_demo.sh
docker rm "$id"
demo=$(docker run -d --pull=never --network none --gpus all --init --entrypoint sleep misys:forza_full infinity)
docker cp ./install_final_demo.sh "$demo:/tmp/install_final_demo.sh"
docker exec -u root "$demo" bash /tmp/install_final_demo.sh
docker exec "$demo" /home/misys/run_demo.sh --check
docker exec "$demo" /home/misys/run_demo.sh 1 2026
docker exec "$demo" /home/misys/run_demo.sh 3 2026
docker exec "$demo" /home/misys/run_demo.sh 5 2026
docker cp "$demo:/home/misys/results" ./reinstalled-results
docker stop "$demo"
```

이미 컨테이너 셸에 접속했다면 `/home/misys/run_demo.sh 5 2026`처럼 실행한다. X11 소켓과 DISPLAY가 전달된 컨테이너에서는 뒤에 `--rviz` 또는 `--rviz-3d`를 붙인다. 주행별로 `race_result*.json`, `race-manager.log`, `drive/control.csv`, `drive/gpu.csv`, `drive/observations.json`을 확인할 수 있다. 공식 채점기가 한 세션에서 연속 10랩을 인정하거나 첫 결승선 통과 후 180초가 지나면 주행과 채점이 멈추고 화면은 Ctrl+C를 누를 때까지 유지된다. 충돌 전후의 랩 수를 더하지 않으며, 재출발해도 제한 시간은 초기화되지 않는다. 자동 후진과 자동 재배치는 사용하지 않는다.

### 제출 전 확인

`/home/misys/final_presentation.pdf`는 30쪽 강의노트, `final_presentation.pptx`는 발표자 노트가 포함된 원본입니다. 두 파일과 데모 영상은 이 이미지의 `install_final_demo.sh`에도 포함됩니다. 아래 명령으로 두 파일의 손상 여부를 확인하세요.

```bash
cd /home/misys
sha256sum -c presentation.sha256
```

GitHub 공개본은 발표자를 팀원 번호로 표기합니다. 채점용 PC에는 호스트의 pace 폴더에서 `bash update_presentation.sh "$HOME/Downloads/GeoPilot-submission.zip"`을 실행하고 `Presentation: submission` 문구를 확인하세요. 공개본도 파일 검사를 통과하므로 이 구분이 필요합니다.

실제 제출 태그는 `misys:final_demo`입니다. 컨테이너 안에서 아래 검사를 실행하세요. 영상과 발표자·대본이 들어 있는 강의노트 PDF가 모두 필요합니다.

```bash
cd /home/misys
bash run_demo.sh --check-submission
```

## [변경 사항들]

- `docker/final-demo/install_view.sh`가 `scripts/course_rviz/plugin/`을 빌드해 `/opt/routertln/course`에 설치한다. `docker/final-demo/berlin.rviz`와 강의 3D 화면은 같은 랩 단위 장애물 표시 기능을 사용한다.

- `/home/misys/RouterTLN`에 소스와 Git 이력, Berlin 지도, 제어기와 평가 도구를 설치했다. `/workspace`는 이 저장소를 가리킨다. `/build/el_controller`는 CUDA 경로 탐색과 기하 기반 제어를 수행한다. RaceTLN과 신경망 보정은 사용하지 않는다.
- `/home/misys`에 이 안내서, `run_demo.sh`, `install_final_demo.sh`, `git_commit_history.txt`, `.routertln-package`와 결과 폴더를 준비했다. `/home/misys/run_demo.sh --check-submission`은 영상과 발표 PDF의 포함 여부도 확인한다.
- 강의 자료 `final_setting.tar.gz`의 `stack_master/config/SIM/sim.yaml`, `utilities/nodes/race_manager/config/race_manager_params.yaml` 및 `utilities/nodes/race_manager/race_manager/`의 `obstacle_spawner.py`, `report.py`, `scorer.py`를 소스와 ROS 설치 경로에 원본 그대로 배치했다. `stack_master/maps/berlin`과 ROS 설치 경로의 지도는 저장소의 Berlin 폴더를 가리킨다. Gym과 채점 알고리즘에는 팀이 수정한 코드가 없다.
- 제출 주행에서는 공식 `/scan`을 그대로 받고 정적 Berlin 지도와 함께 사용한다. 자체 노이즈는 벤치마크와 영상 녹화에서만 추가한다. 모든 조건에서 속도 상한은 8.1 m/s로 고정했다. 강의 평가의 센서 노이즈 크기는 비공개다.
- 차량 위치는 스캔과 지도 벽을 정합해 추정한다. 장애물의 위치·방향·한 변 길이는 원래 해상도의 LiDAR 반사점으로 추정한다. 정사각형 단면을 가정하며 크기는 고정하지 않는다. 가림으로 양쪽 끝이 보이지 않으면 반사점과 직전 관측을 사용한다.
- 연속 장애물에서는 LiDAR로 다음 면이 확인될 때 통과 경로를 다시 계산한다. 급커브에서는 조향 전환 시간과 제동거리를 반영해 진입 속도를 제한하고, 경로가 끊긴 저속 구간에서는 눈앞의 회전 경로와 정지 공간을 다시 확인한다.
- 제어기는 자차·장애물 GT 토픽이나 시뮬레이터 TF를 구독하지 않는다. 관전 모드에서만 RViz가 실제 장애물 마커를 구독한다. 공식 채점기와 시뮬레이터의 GT 처리는 강의 원본 그대로다.

## [내부 조사가 요구되는 파일들]

아래 경로는 모두 `/home/misys/RouterTLN`의 Git 이력에 속한다. 실제 작성자와 파일별 변경량은 `git -C /home/misys/RouterTLN log --stat` 및 `/home/misys/git_commit_history.txt`에서 확인한다.

- `src/node.cpp`, `src/core.cpp`, `include/el/scan_filter.hpp`, `include/el/lidar_box.hpp`, `include/el/scan_localizer.hpp`에서 센서 입력, 점유 지도, 위치 추정과 연산 제한을 처리한다.
- `src/scenario_driver.cpp`, `src/scenario_plan.cu`, `src/path_reuse.cpp`, `include/el/scenario_plan.hpp`, `include/el/bend_reference.hpp`, `include/el/bend_passage.hpp`, `include/el/chicane.hpp`, `include/el/tracker_clearance.hpp`, `include/el/section_router.hpp`에서 후보 경로, 연속 장애물 통과, 조향과 제동 검사를 처리한다.
- `CMakeLists.txt`, `src/tracker_only.cpp`, `docker/final-demo/`, `scripts/official_berlin_trial.py`, `experiments/berlin-official/` 및 `tests/`에 빌드, 실행, 노이즈, 회귀 평가와 기록 검증 절차가 있다. 기존 신경망 실험 파일은 비교 이력이며 이번 주행에 사용하지 않는다.

- `scripts/course_rviz/plugin/display.cpp`, `lap_boxes.hpp`, `course.py`, `include/el/lap_epoch.hpp`와 `tests/rviz_lap_boxes.cpp`에서 화면 표시와 랩 경계 판정 및 검증을 확인한다.

### Git 이력과 담당 범위

최종 주행 코드의 담당 표기는 **KN_Yeon**으로 통일했다. Git 작성자명 `KN_Yeon`과 `pineapple4566`은 동일한 GitHub 계정 `pineapple3544`의 기록이다. 원래 커밋은 보존했고, 아래 표는 구현과 디버깅 근거를 정리했다. 주석 추가와 서식 변경은 기여량 산정에서 제외한다.

| 담당 | 구현 및 검증 | 대표 커밋 |
|---|---|---|
| KN_Yeon | CUDA 경로 후보 탐색과 속도 계획, 가려진 코너의 시야 평가 | `3334bd1`, `ef35a65`, `592280f` |
| KN_Yeon | 장애물 쌍 통과 경로 비교, 조향 전환과 정지 거리 검증 | `915556c`, `d7e553f`, `aeb86ab` |
| KN_Yeon | LiDAR로 장애물 크기 추정, 팀 노드의 GT·시뮬레이터 TF 입력 제거 | `5b33f9f`, `22b396d` |
| KN_Yeon | 센서 공백 복구, 가려진 출구의 재계획, 저속 복귀와 반대 조향 검사 | `6ad469d`, `2a6fb3f`, `77282df`, `e6e56d4` |
| KN_Yeon | 오프라인 설치, 반복 주행 결과 검증, 각 랩과 최종 최고 랩 출력 | `ada8625`, `2fcb3fd`, `a131254` |

**별도 브랜치에 남은 작업** · Git 작성자 `Zoe Kim`이 [Juhwan_Kim-eval-prep](https://github.com/pineapple3544/RouterTLN/tree/Juhwan_Kim-eval-prep)에서 CPU 빌드·장시간 시험과 노이즈 주입을 준비했고(`58bd233`, `b8a9ea8`), [submission/final-demo](https://github.com/pineapple3544/RouterTLN/tree/submission/final-demo)에서 CUDA 설치·GT 점검과 데모 설정을 작업했다(`5305b45`, `9279e2d`, `51289d0`). [test/3080ti-results](https://github.com/pineapple3544/RouterTLN/tree/test/3080ti-results)에는 RTX 3080 Ti의 장애물 수별 시험과 노이즈 비교가 있다(`61893ea`, `08c2813`). 해당 커밋들은 최종 주행 소스에 병합되지 않아 이미지의 Git 이력과 함수별 담당 목록에서 제외했다.

[함수별 담당자와 근거 커밋](RouterTLN/docs/function-owners.csv)에는 주행 코드, 헤더, 실행 도구와 시험 함수의 경로를 기록했다. `docker/final-demo/berlin.rviz`는 수동 재배치 도구를 설정하고 `docker/final-demo/manual_reset.py`가 재배치 알림을 처리한다. `scripts/run_berlin_rviz.sh`는 화면 연결을 준비한다.

- `docker/final-demo/manager_view.py`는 관전용 장애물 표시와 원본 보고서 창을 준비한다. `docker/final-demo/demo.py`는 창을 열고 종료 시 원본 채점 결과와 보고서 PNG를 저장한다.

### 조향 선택의 근거

평가용 `tracker`는 한 제어기 안에서 관측한 통로 폭, 직전 조향, 다음 장애물의 가시성에 따라 조향식을 선택한다. 열린 경로에서는 조향 지연을 반영해 목표점을 추종하고, 좁은 통로에서는 경로에 더 가깝게 붙는다. 매 랩 고난도 3개 시드 `1915086726`에서는 가려진 두 번째 장애물이 나타나 6랩에서 정지했다. 두 면을 함께 관측하면 출구까지 다시 계획하는 이유다. 일반 5개 시드 `1685762365`의 8랩 정지 이후에는 저속에서 반대로 꺾을 때도 차체가 회전할 공간을 확인한다. 두 시드 모두 최종 시험에서 10랩을 마쳤다. [상황별 분기와 실패 기록](RouterTLN/docs/berlin-steering.md)

## [자체 평가 결과]

GeoPilot Pace 데모 영상의 채점 기록입니다. 각 조건의 한 세션에서 10랩을 연속 무충돌 완주했습니다. 녹화에는 자체 노이즈를 적용했으며 평가 주행은 공식 /scan을 사용합니다. 영상은 `/home/misys/final_demo.mp4`에 있습니다. 영상과 발표 PDF의 실제 포함 여부는 `bash /home/misys/run_demo.sh --check-submission`으로 확인합니다.

| 항목 | 값 | 시드 |
|---|---:|---:|
| obs1_best_lap_time | 7.931 s | 1039897739 |
| obs1_highest_lap_count | 10 | 1039897739 |
| obs3_best_lap_time | 9.019 s | 667371378 |
| obs3_highest_lap_count | 10 | 667371378 |
| obs5_best_lap_time | 9.159 s | 838512855 |
| obs5_highest_lap_count | 10 | 838512855 |

관전 기능과 세션 종료 조건을 반영한 이미지 소스 커밋 `136413b1ac4b66ecb2474db6142ea83c77af5b2d`

제어기 소스 커밋 `834ec60bd4c068c9d05610473e848d55ec7b547e`

실행 파일 SHA-256 `2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e`
