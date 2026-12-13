# Berlin 평가용 Docker 이미지

### 이미지에 내장된 강의 3D RViz

Ubuntu 데스크톱 터미널에서 실행한다. 설치 폴더에 있는 호스트 실행기를 사용한다. `--rviz-3d`는 강의용 차량과 3D 카메라, `--rviz`는 기본 추정 화면을 연다. 화면 옵션을 생략하면 화면 없이 주행한다. 세 모드 모두 한 대의 시뮬레이터와 같은 제어기를 사용한다.

```bash
bash run.sh 5 2026 --rviz-3d
```

Docker 이미지만 받은 경우에도 다음 한 줄로 이미지 속 호스트 실행기를 불러와 주행할 수 있다. X11 또는 XWayland, xauth와 NVIDIA GPU를 사용할 수 있는 Docker가 필요하다.

```bash
docker run --rm --pull=never --network none --entrypoint cat misys:final_demo /workspace/scripts/run_berlin_rviz.sh | bash -s -- 5 2026 --rviz-3d
```

설치 과정에서 강의의 `forza_rviz.rviz`와 `ego_racecar.xacro`를 읽고 표시 플러그인을 오프라인으로 빌드한다. 화면 설정, 차체, 기준선과 트랙 경계, 플러그인은 `/opt/routertln/course`에 설치된다. 주행 시 인터넷 연결과 추가 빌드가 필요 없다. 차량 위치와 주황색 장애물은 LiDAR 추정값이며 바퀴는 중립 각도로 표시한다. **Views**에서 **Current View**를 접은 뒤 **Start corner** 또는 **Hairpin**을 더블클릭하면 해당 구간을 확대할 수 있다. **No tf data**가 표시될 수 있다. 시뮬레이터 TF 연결은 차단한 상태로 두고 **Ego Robot (LiDAR)**와 지도 표시를 확인한다.

두 RViz 화면의 주황색 상자는 이번 랩에서 LiDAR로 감지한 장애물이다. 관측이 끊기면 마지막 추정 위치에 남고, 다시 감지하면 갱신된다. **Obstacles**로 표시를 끄고 켤 수 있다. 정적 지도와 LiDAR로 추정한 차량 위치를 이용해 결승선 통과를 판단하고, 랩이 바뀌거나 차량 재배치로 추정 위치가 크게 바뀌면 표시를 초기화한다. 직전 랩과 위치가 겹치는 상자는 새 반사점으로 다시 확인한다. 표시 기록은 RViz 안에서만 사용하며 제어기와 채점기로 전달하지 않는다.

### 충돌 후 RViz에서 다시 출발하기

1. `--rviz` 또는 `--rviz-3d`로 실행한다. 충돌로 차가 멈추면 RViz 위쪽의 **2D Pose Estimate**를 누른다.
2. 레이스라인을 따라 충돌 지점보다 **3m를 넘게 뒤쪽**의 빈 차로를 누르고 진행 방향으로 드래그한 뒤 놓는다. 경계 오차를 감안해 3m보다 여유를 둔다. 충돌 지점 앞으로 옮기면 새 세션이 열리지 않는다.
3. 원본 Gym 브리지가 `/initialpose`를 적용한다. 별도 노드 `manual_relocalization`은 메시지 도착만 감지하고 `/el/reset_memory`에 빈 요청을 한 번 보낸다. 제어기는 직접 위치를 받지 않고 LiDAR로 다시 위치를 추정한다. 요청 결과는 주행 폴더의 `manual-reset.log`에서 확인한다. 주행 중에는 초기화가 거절될 수 있다.
4. 장애물 배치와 180초 제한은 유지된다. 재배치 직후의 부분 랩은 점수에서 제외한다. 최종 출력은 공식 채점기가 인정한 한 세션 안에서 완주 랩 수와 최고 랩을 함께 고른다.

강의에서 제공한 `misys:forza_full`에 제어기, 지도, ROS 실행기와 제공된 최종 설정을 설치한다. 설치 결과의 이름은 `misys:final_demo`다. 주행할 때 네트워크, 외부 연산 서버, 호스트의 소스 폴더가 필요하지 않다.

## GitHub에서 미리 받기

인터넷에 연결된 PC에서 아래 명령을 실행하고 [`offline` 폴더](https://github.com/pineapple3544/RouterTLN/tree/main/offline)를 통째로 옮긴다. 설치와 주행은 네트워크를 끈 상태로 가능하다.

```bash
git clone https://github.com/pineapple3544/RouterTLN.git
cd RouterTLN/offline
sha256sum -c SHA256SUMS
```

[설치 파일 하나](https://raw.githubusercontent.com/pineapple3544/RouterTLN/main/offline/install_final_demo.sh)에 강의 배포본 5개 파일과 검증한 제어기, Git 이력, 1·3·5개 주행 영상이 들어 있다. 이 파일은 내부에 바이너리 데이터를 담고 있으므로 텍스트 편집기로 다시 저장하지 않는다. 배포 폴더의 `package.json`에 적힌 `commit`은 이 설치 파일을 생성한 소스 커밋이다. 설치 파일에는 해당 소스 커밋까지의 개발 이력을 넣었다. 이후 GitHub에 추가한 평가 기록과 배포 파일은 포함하지 않는다.

## 실습실 PC에 완성 이미지 가져오기

실습실에 원본 이미지가 없다면 개발 PC에서 먼저 `offline/build.sh`로 이미지를 만든다. 다음 명령은 호스트에서 실행한다. 파일을 옮길 때 `final_demo.tar`와 `final_demo.tar.sha256`, `offline` 폴더 안의 `run.sh`와 `run_berlin_rviz.sh`를 한 폴더에 둔다. 전체 이미지 파일은 저장소에 포함하지 않는다.

```bash
# 개발 PC
docker image save -o final_demo.tar misys:final_demo
sha256sum final_demo.tar > final_demo.tar.sha256
```

```bash
# 실습실 PC, 옮긴 파일이 있는 폴더
set -e
sha256sum -c final_demo.tar.sha256
if old=$(docker image inspect -f '{{.Id}}' misys:final_demo 2>/dev/null); then
    docker tag "$old" "misys:final_demo-backup-${old:7:12}"
fi
docker image load -i final_demo.tar
docker run --rm --network none --pull=never misys:final_demo --check
bash run.sh 1 2026
bash run.sh 3 2026
bash run.sh 5 2026 --rviz
```

`misys:final_demo`는 이미지 태그다. 매 주행마다 `run.sh`가 새 컨테이너를 만든다. 기존 컨테이너를 재시작하는 `docker start`로 이 태그를 실행할 수 없다. 실습실에서 이미지를 가져왔다면 아래 빌드 단계는 생략한다.

## 강의 원본 이미지가 있는 PC에서 설치하기

Linux x86-64, Docker와 NVIDIA GPU를 사용할 수 있는 실습실 호스트에서 압축을 풀고 **설치 폴더 안에서** 실행한다. 이 폴더에는 `install_final_demo.sh`와 `SHA256SUMS`가 있다. 원본 이미지가 로컬에 있어야 한다.

```bash
docker image inspect misys:forza_full --format '{{.Id}}'
sha256sum -c SHA256SUMS
bash build.sh
docker run --rm --network none --pull=never misys:final_demo --check
bash run.sh 1 2026
bash run.sh 3 2026
bash run.sh 5 2026
```

마지막 숫자를 평가 시드로 바꾼다. 각 명령은 새 컨테이너 하나에서 주행하며 결과는 호스트의 `./results/` 아래로 복사된다. `RESULTS_DIR`로 저장 위치를 바꿀 수 있다. 예전 `misys:final_demo`가 있으면 빌드 스크립트가 이전 이미지 ID를 포함한 백업 태그를 붙인다. 새 이미지는 설치 검사에 통과한 뒤에만 최종 이름으로 등록된다.

일반 실행과 두 RViz 모드는 공식 `/scan`을 그대로 사용한다. 공식 센서에 포함된 노이즈는 유지한다. 벤치마크 실행기 `lidar_panel.py`는 컨테이너에 `ROUTERTLN_PANEL=1`을 설정해 자체 노이즈를 추가한 `/evaluation/scan_noise`를 사용한다. 이 모드는 기록을 `/evidence`에 남긴다. 단일 벤치마크 예시는 다음과 같다.

```bash
docker run --rm --network none --pull=never --gpus all --init -e ROUTERTLN_PANEL=1 misys:final_demo 5 2026
```

일반 실행 시 시작 로그에 `official /scan`, 벤치마크에서는 `benchmark /evaluation/scan_noise`가 표시된다. `drive/observations.json`의 `lidar_noise`와 `noisy_scan_frames`는 팀이 추가한 노이즈만 집계한다.

X11 또는 WSLg에 연결된 호스트에서 `bash run.sh 5 2026 --rviz`를 실행한다. 파란 차체와 화살표는 추정한 위치와 방향, 주황색 상자는 LiDAR에서 추정한 장애물, 분홍색 점은 LiDAR 반사점이다. 정적 지도와 `/el/lidar_view`를 표시하며 시뮬레이터의 GT나 TF를 사용하지 않는다.

### 실습실의 Rootless Docker

새 설치 폴더에는 [화면 주행용 실행기](../../scripts/run_berlin_rviz.sh)가 포함된다. `run.sh`와 같은 폴더에 두고 `--rviz`로 실행하면 자동으로 사용한다. 이전 실행기의 `/tmp/demo-xauth` 마운트와 종료 후 로그 복사 오류를 피할 수 있다. 저장소를 이미 내려받았다면 별도 다운로드가 필요 없다.

```bash
cd RouterTLN/offline
sha256sum -c SHA256SUMS
bash run.sh 5 2026 --rviz
```

인자는 장애물 수와 시드다. 이 실행기는 호스트의 `xauth`로 현재 화면의 인증 정보만 읽어 컨테이너의 임시 메모리로 전달한다. RViz는 소프트웨어 OpenGL로 표시하고 제어기는 계속 NVIDIA GPU를 사용한다. 종료 시 기록을 `./results/`로 전달한다. 실패하면 화면에 표시되는 로그에서 `rviz.log`의 첫 오류를 확인한다. 호스트의 화면 접근 제어를 해제할 필요가 없다.

## 소스에서 별도로 다시 빌드하기

깨끗한 Git 체크아웃, Python 3.10 이상, 로컬의 `misys:forza_full`, Docker의 NVIDIA GPU 연동이 필요하다. 아래 명령은 **저장소 루트**에서 실행한다. 이미 제공된 설치 폴더를 쓰는 경우 소스 빌드는 생략한다. 소스 빌드에 필요한 강의 원본 `final_setting.tar.gz`를 가지고 있다면 다음 추출 단계를 건너뛰고 `--settings`와 `--archive`에 원본 경로를 지정해도 된다.

```bash
# 검증된 설치 파일에서 강의 원본 압축 파일만 꺼낸다.
mkdir -p runs
(cd offline && sha256sum -c SHA256SUMS) &&
  start=$(LC_ALL=C awk '$0=="__ROUTERTLN_ARCHIVE__"{print NR+1;exit}' offline/install_final_demo.sh) &&
  test -n "$start" &&
  tail -n +"$start" offline/install_final_demo.sh | tar -xOf - final_setting.tar.gz > runs/final_setting.tar.gz
echo '261cfdabd44afb909d8901828b94cf36db66651fb43f18a10dcc7fda30ac342a  runs/final_setting.tar.gz' | sha256sum -c -
```

아래 명령은 배포 당시 소스와 Git 이력을 설치 파일에서 꺼내 다시 빌드한다. `main`에 포함된 과거 설치 파일이 새 패키지에 중첩되지 않는다. `runs/berlin-source`와 `runs/berlin-kit`은 아직 없는 경로로 지정한다. 영상과 발표 자료는 이 빌드에서 생략한다. 제출용 영상이 들어 있는 배포본은 `offline/build.sh`로 설치한다.

```bash
set -e
(cd offline && sha256sum -c SHA256SUMS)
start=$(LC_ALL=C awk '$0=="__ROUTERTLN_ARCHIVE__"{print NR+1;exit}' offline/install_final_demo.sh)
test -n "$start"
tail -n +"$start" offline/install_final_demo.sh | tar -xOf - source.bundle > runs/source.bundle
mkdir runs/berlin-source
git -C runs/berlin-source init -q
git -C runs/berlin-source fetch --no-tags ../source.bundle HEAD
git -C runs/berlin-source switch --detach FETCH_HEAD
python3 -B runs/berlin-source/docker/final-demo/package.py runs/berlin-kit --settings runs/final_setting.tar.gz
bash runs/berlin-kit/build.sh
bash runs/berlin-kit/run.sh 5 2026
```

`package.py`가 네트워크를 차단한 원본 컨테이너에서 C++ 및 CUDA 코드를 컴파일하고 CTest를 실행한다. 평가용 빌드는 `ROUTERTLN_TRACKER_ONLY=ON`으로 고정한다. 신경망 런타임을 링크하지 않으며 SM 89 기계어와 PTX가 실행 파일에 들어 있는지 검사한다. CUDA 빌드가 만든 임시 이름 등에 따라 다시 빌드한 파일의 SHA-256은 달라질 수 있다. 이미 검증한 실행 파일을 그대로 쓸 때는 해당 파일과 빌드 시 기록한 `source.sha256`을 같은 폴더에 두고 `--binary /path/to/el_controller`를 추가한다. CMake 설정, 헤더와 소스가 일치해야 한다.

설치 파일 하나에 Git 이력과 소스, 제어기, 제공된 원본 설정과 선택한 미디어를 담는다. 설치 과정은 강의 압축 파일의 SHA-256과 설치 경로별 해시를 검사한다. Gym과 race_manager의 알고리즘은 강의 제공본을 사용한다. 설치된 소스 및 이력은 `/home/misys/RouterTLN/.git`, `/home/misys/git_commit_history.txt`에서 확인할 수 있다.

## 설치 파일 하나로 재현하기

설치 폴더에서 아래 명령을 실행한다. 원본 컨테이너에 `install_final_demo.sh`만 복사하고 외부 마운트 없이 설치와 주행을 시험한다. 이미 이미지가 설치되어 있다면 [컨테이너용 안내서](HOME.md)의 명령으로 설치 파일을 꺼낼 수도 있다.

```bash
id=$(docker run -d --init --network none --pull=never --gpus all --entrypoint sleep misys:forza_full infinity)
docker cp install_final_demo.sh "$id:/tmp/install_final_demo.sh"
docker exec -u root "$id" bash /tmp/install_final_demo.sh
docker exec "$id" /home/misys/run_demo.sh --check
docker exec "$id" /home/misys/run_demo.sh 5 2026
docker cp "$id:/home/misys/results" ./reinstalled-results
docker stop "$id"
docker rm "$id"
```

같은 설치 파일을 다시 실행하면 기존 설치 상태를 검사한다. 다른 빌드로 교체할 때는 새 원본 컨테이너를 쓴다.

## 영상과 발표 PDF

`package.py`의 `--media`에 로컬 제출 자료 폴더를 지정한다. `final_demo.mp4`를 넣을 때는 촬영한 세 번의 원본 기록도 다음 구조로 제공한다.

```text
media/
  final_demo.mp4
  final_presentation.pdf
  obs1/
    race_result_*.json
    drive/artifacts.json
    drive/observations.json
  obs3/  (obs1과 같은 구조)
  obs5/  (obs1과 같은 구조)
```

영상 속 주행의 장애물 수, 시드, 노이즈 기록, 실행 파일 해시와 ROS 구독 기록을 대조한다. RViz의 별도 TF 리스너는 발행자가 없는 전용 토픽만 구독해야 한다. `/home/misys/README.md`에는 각 기록의 최장 무충돌 세션 안에서 얻은 최단 랩과 랩 수를 기입한다. 영상이 없으면 출처가 다른 기록을 영상 점수로 표기하지 않는다.

**발표 자료를 나중에 넣을 때**는 전달받은 설치 폴더에서 아래 명령을 실행한다. 첫 줄은 PDF를 넣은 새 설치 폴더를 만들고 기존 파일을 보존한다. 소스 재컴파일이나 재주행은 필요 없다.

```bash
python3 -B add_pdf.py /path/to/notes.pdf ../berlin-with-pdf
bash ../berlin-with-pdf/build.sh
docker run --rm --network none --pull=never misys:final_demo --check-submission
```

`--check`는 주행에 필요한 설치 상태와 동봉된 미디어의 해시를 검사한다. `--check-submission`은 영상과 PDF가 모두 있는지도 확인한다. 발표자, 발표 스크립트, 페이지 수와 내용은 직접 확인해야 한다.

## 같은 이미지로 단계별 평가하기

위 추출 단계에서 `runs/final_setting.tar.gz`를 준비하고 저장소 루트에서 실행한다. `runs/replay`와 `runs/replay-report`는 새 폴더 이름을 쓴다. 중단된 실행은 미완성 주행 폴더가 없을 때만 첫 명령에 `--resume`을 붙여 이어갈 수 있다. 첫 명령은 전체 주행, 두 번째는 원본 로그 재검증과 요약 내보내기, 세 번째는 요약 파일만으로 통계와 판정을 다시 확인하는 절차다. 이후 LiDAR 추정 크기·ROS 구독·첫 랩 그림·동시 주행 시간·센서 간격과 기존 버전의 시드별 비교를 기록하고 재검증한다.

```bash
exp=experiments/berlin-official
python3 -B "$exp/lidar_panel.py" runs/replay --archive runs/final_setting.tar.gz --demo-image misys:final_demo --jobs 4 --retry-once
python3 -B "$exp/lidar_panel.py" runs/replay --verify --compact runs/replay-report
python3 -B "$exp/stability_report.py" runs/replay-report --verify
python3 -B "$exp/lidar_evidence.py" runs/replay runs/replay-report
python3 -B "$exp/lidar_evidence.py" runs/replay runs/replay-report --verify
python3 -B "$exp/panel_timing.py" runs/replay --csv runs/replay-report/intervals.csv
python3 -B "$exp/panel_timing.py" runs/replay --csv runs/replay-report/intervals.csv --verify
python3 -B "$exp/compare_lidar.py" --current runs/replay-report
python3 -B "$exp/compare_lidar.py" --current runs/replay-report --verify
```

일반, 공식 규칙 고난도, 매 랩 고난도에 장애물 1·3·5개를 각각 3회씩 적용한다. 아홉 그룹이 모두 통과해야 5회, 10회로 확장한다. 각 단계는 새로운 시드를 사용한다. 평가할 배치는 단계별로 27개, 45개, 90개로 총 162개다. 최종 표는 마지막 단계만 사용한다.

- 일반은 장애물 1개와 3개 각각 평균 12초 미만, 5개 평균 12.3초 미만이다.
- 두 고난도 시험은 장애물 개수별 평균이 각각 12.5초 이하여야 한다.
- 각 그룹에서 10랩 무충돌 완주율 99% 이상과 평균 제어 연산 시간 15ms 이하를 요구한다. 반올림 전의 기록으로 판정한다. 가장 빠른 랩과 가장 느린 랩도 별도로 기록한다.

호스트의 평가 도구는 기본적으로 한 번에 하나씩 실행한다. `--jobs 4`를 붙이면 같은 장애물 수에서 최대 네 개의 독립 컨테이너를 병렬 실행한다. 각 컨테이너는 네트워크와 ROS 통신을 서로 공유하지 않으며 같은 GPU와 호스트 CPU를 사용한다. 단계별 판정은 사전에 고정한 순서로 다시 정렬해 계산한다. CPU·GPU 경합 때문에 센서 간격이 늘어나면 `--jobs 1`, `--jobs 2` 또는 `--jobs 3`으로 줄일 수 있다. 실습실에서 한 번씩 달릴 때는 `bash run.sh` 명령을 사용한다.

### 로컬 평가에서 미완주 처리

현재 GitHub 저장소의 호스트 평가 도구에서 `--retry-once`를 쓰면 미완주한 배치에 한해 이미지·설정·시드를 그대로 유지해 한 번만 더 달린다. 원본 기록은 그대로 두고 같은 폴더 옆에 `-retry`를 붙여 저장한다. 두 번째도 실패하면 이미 시작한 세션을 기록한 뒤 확장을 중단한다. 새 평가를 시작할 때는 출력 폴더를 바꾼다. 입력 불일치나 로그 검증 오류는 재시도하지 않는다. 옵션을 생략하면 한 번만 달린다.

- `attempts.csv`는 첫 시도와 재시도 전체를 보여 준다. `selected`가 참인 행은 배치별로 채택한 한 세션이다. 첫 시도에서 완주하면 그대로 채택하며 최단 랩을 노려 다시 달리지 않는다.
- `stages.csv`와 `final-summary.csv`에는 최초 완주율 `first_completion_pct`, 재시도 수 `retry_count`, 모든 시도 기준 완주율 `all_attempts_completion_pct`, 채택한 세션 기준 완주율 `completion_pct`가 함께 있다. `passed`는 채택한 세션을 기준으로 판정하며 첫 시도만으로 완주율 목표를 넘겼는지는 `first_completion_passed`에서 확인한다.
- 재시도는 로컬 벤치마크 규칙이다. 실습실 실행 명령 `bash run.sh`와 이미지 안의 원본 race_manager는 자동 재시도를 하지 않는다. 이미지에 포함된 소스의 기준 커밋과 호스트 평가 도구의 최신 커밋은 서로 다를 수 있다.

주행 전마다 Docker가 실제로 적용한 이미지 ID, 네트워크 격리와 CPU 제한 여부를 확인하고 각 주행의 `runtime.json`과 단계별 JSON에 기록한다. 이 시험에서는 CPU 할당량과 코어 수를 제한하지 않는다. 일반과 공식 규칙 고난도에서는 주행 파일을 마운트하지 않는다. 매 랩 고난도는 장애물 조합 목록만 바꾼 설정 사본을 읽기 전용으로 전달하는 별도 시험이다. 채점 코드는 모두 동일하다.

주행과 주행 사이에 중단됐다면 첫 명령에 `--resume`을 붙인다. 이미지와 설정을 대조하고 저장된 주행을 다시 검증한다. 미완주 기록을 덮어쓰지 않는다. 제어기나 설정을 변경했다면 새 경로에서 첫 단계부터 실행한다.
