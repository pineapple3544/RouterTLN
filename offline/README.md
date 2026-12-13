# RouterTLN · Berlin

## [레이스 스택 사용법]

호스트는 Linux x86-64, Docker, NVIDIA 드라이버와 Docker GPU 연동이 필요하다. `misys:final_demo`를 이미 불러온 PC에서는 아래 명령부터 실행한다. 설치 폴더에서 새로 빌드할 때만 원본 `misys:forza_full` 이미지와 호스트의 `bash build.sh`가 필요하다. 실습실 이미지 이름은 `misys:final_demo`다. 아래 명령은 호스트 터미널에서 한 줄씩 실행한다. 각 주행에서 시뮬레이터, 공식 race_manager, 노이즈 노드와 제어기가 한 컨테이너에서 시작되고 종료된다. ROS 환경 설정은 실행기가 처리한다. 숫자 2026은 시험용 시드다. 채점자는 각 줄의 마지막 숫자를 지정된 시드로 바꾼다.

```bash
docker run --rm --pull=never --network none misys:final_demo --check
docker run --rm --pull=never --network none --gpus all --init misys:final_demo 1 2026
docker run --rm --pull=never --network none --gpus all --init misys:final_demo 3 2026
docker run --rm --pull=never --network none --gpus all --init misys:final_demo 5 2026
```

각 랩이 끝나면 방금 마친 랩의 시간과 해당 랩의 장애물·벽 충돌 수를 표시한다. 주행이 끝나면 연속 무충돌 랩 수가 가장 많은 세션에서 최단 랩의 번호와 시간을 표시한다. 연속 랩 수가 같으면 최단 시간이 빠른 세션을 선택한다.

RViz를 함께 띄우고 기록을 보관하려면 X11 데스크톱에서 다음을 실행한다. 이 명령은 이미지에 들어 있는 호스트 실행기를 꺼낸다. GUI 없이 기록만 남기려면 각 명령의 `--rviz`를 뺀다. 결과는 현재 폴더 아래 `results`의 주행별 폴더에 저장된다. 위의 `--rm` 예시는 터미널에 요약만 남긴다. 파란 차체와 화살표는 추정한 위치와 방향이다. 주황색 상자는 LiDAR로 인식한 장애물이다. 관측이 부족하면 상자가 나타나지 않을 수 있다. 분홍색 점은 노이즈를 적용한 LiDAR 반사점이다.

```bash
id=$(docker create --pull=never misys:final_demo)
docker cp "$id:/home/misys/RouterTLN/docker/final-demo/run.sh" ./run-berlin.sh
docker cp "$id:/home/misys/RouterTLN/scripts/run_berlin_rviz.sh" ./run_berlin_rviz.sh
docker rm "$id"
bash ./run-berlin.sh 1 2026 --rviz
bash ./run-berlin.sh 3 2026 --rviz
bash ./run-berlin.sh 5 2026 --rviz
```

원본 컨테이너에 같은 데모를 설치하는 절차도 호스트에서 시작한다. 원본 이미지가 이미 로컬에 있어야 한다. 아래 예시는 새 컨테이너를 만들며 네트워크에 연결하지 않는다.

```bash
id=$(docker create --pull=never misys:final_demo)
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

이미 컨테이너 셸에 접속했다면 `/home/misys/run_demo.sh 5 2026`처럼 실행한다. X11 소켓과 DISPLAY가 전달된 컨테이너에서는 뒤에 `--rviz`를 붙인다. 주행별로 `race_result*.json`, `race-manager.log`, `drive/control.csv`, `drive/gpu.csv`, `drive/observations.json`을 확인할 수 있다. 10랩 또는 공식 180초 평가 창에서 먼저 도달한 조건으로 끝나며 자동 후진과 재배치는 사용하지 않는다.

### 발표 PDF 추가와 제출 전 확인

팀에서 발표자와 발표 스크립트를 포함한 강의노트 PDF를 확정한 뒤, **호스트에서 설치 압축을 푼 폴더**로 이동한다. `/path/to/notes.pdf`를 실제 PDF 경로로 바꾸고, 출력 경로에는 아직 없는 폴더를 지정한다.

```bash
python3 -B add_pdf.py "/path/to/notes.pdf" ../berlin-with-pdf
bash ../berlin-with-pdf/build.sh
docker run --rm --pull=never --network none misys:final_demo --check-submission
```

이 절차는 제어 실행 파일과 녹화본을 그대로 유지하고 설치 파일과 이미지에 `/home/misys/final_presentation.pdf`를 포함한다. `--check`는 주행 설치 상태를, `--check-submission`은 영상과 발표 PDF의 포함 여부와 파일 해시까지 확인한다. PDF의 페이지 수와 내용은 제출자가 확인한다.

## [변경 사항들]

- `/home/misys/RouterTLN`에 소스와 Git 이력, Berlin 지도, 제어기와 평가 도구를 설치했다. `/workspace`는 이 저장소를 가리킨다. `/build/el_controller`는 CUDA 경로 탐색과 기하 기반 제어를 수행한다. RaceTLN과 신경망 보정은 사용하지 않는다.
- `/home/misys`에 이 안내서, `run_demo.sh`, `install_final_demo.sh`, `git_commit_history.txt`, `.routertln-package`와 결과 폴더를 준비했다. `/home/misys/run_demo.sh --check-submission`은 영상과 발표 PDF의 포함 여부도 확인한다.
- 강의 자료 `final_setting.tar.gz`의 `stack_master/config/SIM/sim.yaml`, `utilities/nodes/race_manager/config/race_manager_params.yaml` 및 `utilities/nodes/race_manager/race_manager/`의 `obstacle_spawner.py`, `report.py`, `scorer.py`를 소스와 ROS 설치 경로에 원본 그대로 배치했다. `stack_master/maps/berlin`과 ROS 설치 경로의 지도는 저장소의 Berlin 폴더를 가리킨다. Gym과 채점 알고리즘에는 팀이 수정한 코드가 없다.
- 주행 중 제어기는 노이즈를 추가한 LiDAR 스캔과 정적 Berlin 지도만 사용한다. 모든 조건에서 속도 상한은 8.1 m/s로 고정했다. 강의 평가의 센서 노이즈 크기는 비공개다.
- 차량 위치는 스캔과 지도 벽을 정합해 추정한다. 장애물의 위치·방향·한 변 길이는 원래 해상도의 LiDAR 반사점으로 추정한다. 정사각형 단면을 가정하며 크기는 고정하지 않는다. 가림으로 양쪽 끝이 보이지 않으면 반사점과 직전 관측을 사용한다.
- 연속 장애물에서는 LiDAR로 다음 면이 확인될 때 통과 경로를 다시 계산한다. 급커브에서는 조향 전환 시간과 제동거리를 반영해 진입 속도를 제한하고, 경로가 끊긴 저속 구간에서는 눈앞의 회전 경로와 정지 공간을 다시 확인한다.
- 제어기·기록기·RViz는 자차나 장애물의 GT 토픽과 시뮬레이터 TF를 구독하지 않는다. 공식 시뮬레이터와 채점기 내부의 GT 처리는 배포본 그대로다. 기록기는 채점 랩 수를 종료 판정에만 쓰고, 장애물 수와 시드를 제어기에 전달하지 않는다. 화면은 정적 지도와 제어기의 추정값을 보여 준다.

## [내부 조사가 요구되는 파일들]

아래 경로는 모두 `/home/misys/RouterTLN`의 Git 이력에 속한다. 실제 작성자와 파일별 변경량은 `git -C /home/misys/RouterTLN log --stat` 및 `/home/misys/git_commit_history.txt`에서 확인한다.

- `src/node.cpp`, `src/core.cpp`, `include/el/scan_filter.hpp`, `include/el/lidar_box.hpp`, `include/el/scan_localizer.hpp`에서 센서 입력, 점유 지도, 위치 추정과 연산 제한을 처리한다.
- `src/scenario_driver.cpp`, `src/scenario_plan.cu`, `src/path_reuse.cpp`, `include/el/scenario_plan.hpp`, `include/el/bend_reference.hpp`, `include/el/bend_passage.hpp`, `include/el/chicane.hpp`, `include/el/tracker_clearance.hpp`, `include/el/section_router.hpp`에서 후보 경로, 연속 장애물 통과, 조향과 제동 검사를 처리한다.
- `CMakeLists.txt`, `src/tracker_only.cpp`, `docker/final-demo/`, `scripts/official_berlin_trial.py`, `experiments/berlin-official/` 및 `tests/`에 빌드, 실행, 노이즈, 회귀 평가와 기록 검증 절차가 있다. 기존 신경망 실험 파일은 비교 이력이며 이번 주행에 사용하지 않는다.

## [자체 평가 결과]

final_demo.mp4에 대응해 제공된 각 주행의 공식 채점 기록이다. 발표 PDF 미첨부.

한 세션의 연속 무충돌 랩 수를 우선하고 동률이면 해당 세션의 최단 랩으로 비교했다.

| 항목 | 값 | 시드 |
|---|---:|---:|
| obs1_best_lap_time | 9.320 s | 1039897739 |
| obs1_highest_lap_count | 10 | 1039897739 |
| obs3_best_lap_time | 9.750 s | 667371378 |
| obs3_highest_lap_count | 10 | 667371378 |
| obs5_best_lap_time | 10.649 s | 838512855 |
| obs5_highest_lap_count | 10 | 838512855 |

소스 커밋 `a131254b0aa37cb79f82d59419f7540657f70c68`

실행 파일 SHA-256 `d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6`
