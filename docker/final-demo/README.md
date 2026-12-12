# Berlin 평가용 Docker 이미지

강의에서 제공한 `misys:forza_full`에 제어기, 지도, ROS 실행기와 제공된 최종 설정을 설치한다. 설치 결과의 이름은 `misys:final_demo`다. 주행할 때 네트워크, 외부 연산 서버, 호스트의 소스 폴더가 필요하지 않다.

## GitHub에서 미리 받기

인터넷에 연결된 PC에서 아래 명령을 실행하고 [`offline` 폴더](https://github.com/pineapple3544/RouterTLN/tree/main/offline)를 통째로 옮긴다. 설치와 주행은 네트워크를 끈 상태로 가능하다.

```bash
git clone https://github.com/pineapple3544/RouterTLN.git
cd RouterTLN/offline
sha256sum -c SHA256SUMS
```

[설치 파일 하나](https://raw.githubusercontent.com/pineapple3544/RouterTLN/main/offline/install_final_demo.sh)에 강의 배포본 5개 파일과 검증한 제어기, Git 이력, 1·3·5개 주행 영상이 들어 있다. 이 파일은 내부에 바이너리 데이터를 담고 있으므로 텍스트 편집기로 다시 저장하지 않는다. 배포 폴더의 `package.json`에 적힌 `commit`은 이 설치 파일을 생성한 소스 커밋이다. 설치 파일을 추가한 커밋 바로 전까지의 이력을 포함한다.

## 실습실 PC에서 설치하기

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

X11 또는 WSLg에 연결된 호스트에서는 `bash run.sh 5 2026 --rviz`로 지도와 차량을 확인한다. 시각화할 때만 디스플레이 소켓을 읽기 전용으로 전달한다. 파란 화살표는 차량, 주황색은 장애물, 분홍색은 제어기와 같은 `/evaluation/scan_noise`의 점이다. RViz는 표시용으로 GT를 읽고 제어기는 LiDAR와 정적 지도를 사용한다. 기본 주행에는 RViz가 필요 없다.

### 실습실에서 RViz 창이 바로 닫힐 때

`rviz exited` 뒤에 `/tmp/demo-xauth`와 `remount-ro` 오류가 보이면 [화면 주행용 실행기](../../scripts/run_berlin_rviz.sh)를 사용한다. 이미 `misys:final_demo`가 설치돼 있다면 이 파일 하나만 호스트로 옮긴다. 기존 이미지와 설치 폴더는 그대로 둔다.

Ubuntu 그래픽 세션의 일반 사용자 터미널에서 실행한다. 아래 첫 두 줄은 인터넷에 연결된 상태에서 한 번만 실행한다. 오프라인에서는 파일을 미리 복사하고 세 번째 줄부터 실행한다.

```bash
curl -fL https://raw.githubusercontent.com/pineapple3544/RouterTLN/main/scripts/run_berlin_rviz.sh -o run_berlin_rviz.sh
echo 'e1686228c77c14fc7b1d0736e887747806cfe825cbd4356043d7995b36c17432  run_berlin_rviz.sh' | sha256sum -c -
bash run_berlin_rviz.sh 5 2026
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

아래 명령은 별도 영상과 발표 자료 없이 주행용 이미지를 빌드한다. 제출용 영상이 들어 있는 배포본은 `offline/build.sh`로 설치한다.

```bash
python3 -B docker/final-demo/package.py runs/berlin-kit --settings runs/final_setting.tar.gz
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

영상 속 주행의 장애물 수, 시드, 노이즈 기록, 실행 파일 해시를 대조한다. `/home/misys/README.md`에는 각 기록의 최장 무충돌 세션 안에서 얻은 최단 랩과 랩 수를 기입한다. 영상이 없으면 출처가 다른 기록을 영상 점수로 표기하지 않는다.

**발표 자료를 나중에 넣을 때**는 전달받은 설치 폴더에서 아래 명령을 실행한다. 첫 줄은 PDF를 넣은 새 설치 폴더를 만들고 기존 파일을 보존한다. 소스 재컴파일이나 재주행은 필요 없다.

```bash
python3 -B add_pdf.py /path/to/notes.pdf ../berlin-with-pdf
bash ../berlin-with-pdf/build.sh
docker run --rm --network none --pull=never misys:final_demo --check-submission
```

`--check`는 주행에 필요한 설치 상태와 동봉된 미디어의 해시를 검사한다. `--check-submission`은 영상과 PDF가 모두 있는지도 확인한다. 발표자, 발표 스크립트, 페이지 수와 내용은 직접 확인해야 한다.

## 같은 이미지로 단계별 평가하기

위 소스 빌드 절차의 추출 단계에서 `runs/final_setting.tar.gz`를 준비한 후 저장소 루트에서 실행한다. 배포 이미지로 평가할 수 있으므로 재컴파일은 생략해도 된다. 결과 경로는 실행마다 새 폴더를 지정한다. 아래 첫 명령은 장애물 1·3·5개를 각각 3회 주행하고 기준을 통과할 때만 5회, 10회로 확장한다. 다음 두 명령은 고난도 시험이다. 장애물 1개는 3회와 5회까지 진행하고, 10회 확장에서는 3개와 5개만 주행한다. 최종 통계는 각 조건의 마지막 단계만 사용한다. 각 단계에 새 시드를 사용하므로 일반은 54회, 두 고난도 시험은 각각 44회다.

```bash
exp=experiments/berlin-official
python3 -B "$exp/final_panel.py" runs/replay-regular --archive runs/final_setting.tar.gz --demo-image misys:final_demo
python3 -B "$exp/stress_panel.py" official runs/replay-official --archive runs/final_setting.tar.gz --demo-image misys:final_demo
python3 -B "$exp/stress_panel.py" continuous runs/replay-continuous --archive runs/final_setting.tar.gz --demo-image misys:final_demo
python3 -B "$exp/final_timing.py" runs/replay-regular
python3 -B "$exp/final_timing.py" runs/replay-official
python3 -B "$exp/final_timing.py" runs/replay-continuous
```

고난도 주행 사이에 평가를 중단했다면 같은 명령에 `--resume`을 붙이고 기존 결과 경로와 같은 이미지 이름을 지정한다. 실행기는 이미지와 설정의 해시를 확인하고 완료한 주행의 원본 기록을 다시 채점한다. 미완주 결과도 유지한다. 기록이 중간에 끊겨 검증할 수 없는 폴더가 있으면 중단하므로, 이 경우 별도 경로에서 처음부터 다시 실행한다.

기본 동시 실행 수는 1이다. 일반과 공식 규칙 고난도에서는 주행 파일을 마운트하지 않는다. 연속 고난도는 별도 시험으로, 장애물 생성 규칙만 바꾼 설정 사본 하나를 읽기 전용으로 전달한다. 설치 이미지나 채점 코드는 변경하지 않는다. [평가 방법과 결과](../../experiments/berlin-official/stable-noise/README.md)에 시드 구성과 각 시간의 정의를 정리했다.
