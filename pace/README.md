# GeoPilot Pace 설치와 실행

[전체 안내](https://github.com/pineapple3544/RouterTLN#readme) · [주행 이미지](https://github.com/pineapple3544/RouterTLN/releases/tag/geopilot-pace-834ec60bd)

## 기존 GeoPilot-Pace 이미지 업데이트

평가 PC의 Ubuntu 호스트에서 기존 저장소를 갱신한다. `main`의 기존 설치본에는 새 복제본이 필요 없다. 첫 줄의 경로는 로컬 WSL에서 `~/autodrive/GeoPilot-Pace`다. WSL에서 이미 내려받은 경우 Git 단계는 건너뛴다.

```bash
cd ~/GeoPilot-Pace
git pull --ff-only origin main && bash pace/install.sh --offline
docker run --rm --network none --pull=never misys:final_demo --check-submission
```

기존 Pace 이미지로 오프라인 빌드하고 검증을 통과하면 `misys:final_demo` 태그를 갱신한다. `bash pace/update_session.sh`도 같은 설치 경로를 사용한다. 설치한 실명 발표 자료와 영상은 유지한다. 실행 중이거나 중지한 기존 컨테이너의 파일은 바뀌지 않는다. `docker start`로 예전 컨테이너를 다시 열면 생성 당시 이미지가 사용된다.

**새 컨테이너로 바로 주행**하려면 호스트에서 다음 명령을 사용한다. 스크립트가 GPU와 현재 화면의 X11 인증을 연결한다.

```bash
cd ~/GeoPilot-Pace/pace
bash run.sh 5 2026
```

**새 컨테이너의 셸에서 실행**하려면 같은 폴더에서 `bash shell.sh`를 실행한 뒤 다음 명령을 입력한다.

```bash
cd /home/misys
bash run_demo.sh --check-view
bash run_demo.sh 5 2026
```

두 실행 방식 중 하나를 선택한다. 실행기와 관전 기능은 이미지의 `/home/misys/run_demo.sh`에 내장된다. 화면 인증은 호스트 로그인마다 달라지므로 이미지에 저장하지 않는다. 직접 컨테이너를 만들 때도 GPU, DISPLAY, X11 소켓과 현재 인증을 전달해야 한다. 자세한 명령은 [컨테이너 내부 안내서](https://github.com/pineapple3544/RouterTLN/blob/main/pace/payload/README.md)에 있다.

한 세션에서 연속 10랩을 마치거나 첫 결승선 통과 후 180초가 되면 주행과 채점이 멈춘다. 터미널에서 강의 원본의 랩별 시간·충돌 수·세션 표와 JSON 경로를 확인한 뒤 **같은 터미널에서 Ctrl+C**를 눌러 RViz와 기록 창을 닫는다. 호스트에서 `bash run.sh`로 실행했다면 창을 닫은 후 PC에 복사된 파일 경로도 표시된다. `--headless`는 자동 종료된다.

- 기본 관전 모드는 실제 배치(GT)를 RViz에 표시한다. 화면에서도 GT를 제외하려면 `bash run_demo.sh 5 2026 --lidar-only`를 사용한다.
- 예전 컨테이너 하나만 갱신하려는 경우에만 저장소 루트에서 `bash pace/update_session.sh --container final_demo`를 사용한다. 이 명령은 이미지를 교체하지 않는다.
- Git 없이 설치한 PC에서는 [터미널·관전 패치](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/pace-session-terminal-136413b.tar.gz) 전체를 기존 설치 폴더에 풀고 `bash pace/install.sh --offline`을 실행한다.

## WSL과 Ubuntu에서 관전하기

위 명령으로 이미지를 갱신하면 이후에는 재설치할 필요가 없다. WSLg 또는 Ubuntu 데스크톱에서 최신 저장소의 `pace` 폴더로 이동한다. 예시는 WSL에 저장소를 `~/autodrive/GeoPilot-Pace`로 복제한 경우다.

```bash
cd ~/autodrive/GeoPilot-Pace/pace
bash run.sh 5 2026
```

첫 숫자는 장애물 수(1·3·5), 두 번째는 시드다. **강의 3D RViz와 원본 race_manager 기록 창이 각각 열린다.** 첫 채점 파일이 생기면 기록 창이 나타나며, 두 창은 따로 이동하거나 크기를 조절할 수 있다. RViz의 초기 카메라와 2D Pose Estimate는 그대로 유지한다.

| 화면 | 호스트에서 실행할 명령 |
|---|---|
| 3D RViz와 기록 창 (기본) | `bash run.sh 5 2026` |
| 2D RViz와 기록 창 | `bash run.sh 3 2026 --rviz` |
| LiDAR 추정 장애물만 표시하고 기록 창 끄기 | `bash run.sh 5 2026 --lidar-only` |
| 화면 없이 주행 | `bash run.sh 1 2026 --headless` |

기존 `--rviz-3d`도 기본 관전 화면을 연다. 관전 시 RViz가 `/sim/obstacles/markers`를 받아 첫 배치부터 매 랩 실제로 생성된 장애물을 한꺼번에 표시한다. 실제 배치 수는 요청보다 적을 수 있다. 기록 창에는 강의 원본의 랩·세션·충돌 정보가 나온다. **관전 화면에는 시뮬레이터의 실제 배치(GT)가 포함된다.** 제어기는 계속 공식 `/scan`만 센서 입력으로 쓴다. 화면까지 GT를 제외하려면 `--lidar-only`를 사용한다.

`run.sh`는 주행마다 임시 컨테이너를 만들고 종료 후 현재 폴더의 `results/`에 로그와 채점 JSON을 저장한다. 관전 모드에서는 원본 보고서 PNG도 남긴다. 최신 이미지의 내장 실행기를 우선 사용하며 구버전에만 임시 관전 파일을 전달한다. Git으로 옮길 때는 `pace/`와 상위 저장소의 `docker/`, `scripts/`, `experiments/`가 함께 있어야 한다.

### 처음 설치할 때

Ubuntu x86-64에서 Docker와 NVIDIA GPU 연동을 준비한 뒤 `~/GeoPilot-Pace/pace`에서 `bash install.sh`를 실행한다.

Release 파일 10개(약 9.4 GiB)는 `install.sh`가 내려받아 `image.sha256`과 대조하고 Docker에 직접 로드한다. 네트워크 연결 없이 설치하려면 온라인 PC에서 `bash install.sh --download-only`를 실행한 다음 `pace/image-parts/`를 포함한 저장소 전체를 옮겨 `bash install.sh --offline`을 실행한다. 설치 시 데모 영상과 공개용 발표 자료를 함께 넣는다.

## 데모 영상과 이미지 설치

[최종 데모 영상 다운로드](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/final_demo.mp4) · [랩별 기록 CSV](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/video-sessions.csv)

영상은 Berlin에서 자체 LiDAR 노이즈를 켜고 녹화한 5분 7초 분량이다. 장애물 1·3·5개를 요청한 세 주행 모두 한 세션에서 10랩씩 무충돌 완주했다. 최단 랩은 각각 7.931초, 9.019초, 9.159초다. 평가 주행은 자체 노이즈 없이 공식 스캔을 사용한다.

아래 명령은 구버전 이미지를 설치하거나 교체할 때 사용한다. 관전 기능이 내장된 최신 이미지에는 추가 패치가 필요 없다.

```bash
cd ~/GeoPilot-Pace/pace
bash install.sh --offline
```

설치가 끝나면 `Ready misys:final_demo`가 표시된다. 기존 `geopilot:pace-834ec60bd` 이미지를 인식하면 다운로드 없이 전환한다. 이미 Pace가 설치된 `misys:final_demo`가 있으면 이를 우선 사용한다. 이전 Berlin 제출 이미지에 발표 PDF가 들어 있거나 제어기를 식별할 수 없으면 교체를 중단한다.

**업데이트 시 보존 범위** · 검증을 통과한 이미지에만 `misys:final_demo`를 붙이고 전환에 사용한 예전 Pace 태그를 해제한다. 백업 태그를 새로 만들지 않는다. 기존 백업, 다른 프로젝트의 이미지, 실행 중인 컨테이너, 주행 로그는 자동으로 삭제하지 않는다. 기존 컨테이너는 예전 이미지를 계속 사용하므로 주행을 마친 뒤 `bash shell.sh`로 새로 접속한다.

같은 폴더에서 다음 주행은 `bash run.sh 5 2026`만 실행한다. 영상은 호스트의 `pace/payload/final_demo.mp4`와 컨테이너의 `/home/misys/final_demo.mp4`에 있다. 호스트에서 `pace` 폴더로 이동한 후 `xdg-open payload/final_demo.mp4`로 재생할 수 있다. 발표 자료는 [강의노트 PDF](presentation/final_presentation.pdf)와 [발표자 노트를 포함한 PPTX](presentation/final_presentation.pptx)로 제공한다.

### 공식 PC의 발표 자료 갱신

기본 설치는 발표자를 팀원 1~4로 표시한 공개본을 사용한다. 채점용 실명본은 GitHub에 올리지 않는다. 기존 Pace 이미지가 있는 PC에는 별도로 전달받은 `GeoPilot-submission.zip`을 다운로드 폴더에 저장하고 최신 main의 `pace` 폴더에서 실행한다.

```bash
bash update_presentation.sh "$HOME/Downloads/GeoPilot-submission.zip"
docker run --rm --pull=never --network none misys:final_demo --check-submission
docker run --rm --pull=never --network none --entrypoint bash misys:final_demo -ec 'cd /home/misys && sha256sum -c presentation.sha256'
```

`Presentation: submission`과 `Ready misys:final_demo`를 확인한다. `--check-submission`은 영상과 PDF 무결성을 검사하므로 공개본도 통과한다. PPTX까지 확인하려면 마지막 명령을 쓴다. 재설치 스크립트에도 같은 두 파일이 들어간다. 업데이트는 네트워크가 없어도 가능하며 기존 컨테이너에는 적용되지 않는다. 새 컨테이너는 `bash shell.sh`로 연다. 최초 설치 시에는 `PACE_SUBMISSION_ZIP="$HOME/Downloads/GeoPilot-submission.zip" bash install.sh`로 한 번에 적용할 수 있다. 실명본이 설치된 후에는 일반 설치를 다시 실행해도 실명본을 유지한다.

## 기존 final_demo 컨테이너에서 RViz 실행

이미 `misys:final_demo`가 설치돼 있으면 **Ubuntu 데스크톱 호스트**에서 실행한다. 프롬프트가 `misys@...`이면 먼저 `exit`로 나간다.

```bash
cd ~/GeoPilot-Pace/pace
bash run_demo.sh 5 2026 --rviz-3d
```

호스트 실행기는 현재 화면의 X11 인증과 연결을 확인한 뒤 내장 실행기를 시작한다. 구버전에만 임시 관전 파일을 전달한다. 첫 숫자는 장애물 수(1, 3, 5), 두 번째는 채점 시드다. 2D 화면을 쓰려면 마지막 옵션을 `--rviz`로 바꾼다. 같은 컨테이너에서 한 번에 한 주행만 실행한다.

컨테이너 안에서 여러 번 실행하려면 호스트에서 `bash run_demo.sh --shell`로 들어가 아래 명령을 사용한다.

```bash
bash run_demo.sh --check-submission
bash run_demo.sh 5 2026 --rviz-3d
```

`exit`로 나오면 임시 인증 파일을 지운다. 일반 `docker exec`로 새로 연 셸에는 인증이 전달되지 않으므로 데스크톱에 다시 로그인하거나 컨테이너를 재시작해도 호스트 실행기로 접속한다. 로그는 컨테이너의 `/home/misys/results`에 유지된다.

- `final_demo`가 없으면 GPU와 X11 소켓을 연결하고 네트워크를 끈 상태로 생성한다. 중지된 Bash 또는 sleep 컨테이너는 다시 시작한다. 실행 후에도 컨테이너는 남는다.
- 기존 컨테이너의 이미지가 오래됐거나 X11 소켓, GPU 또는 네트워크 설정이 다르면 기존 컨테이너를 보존한다. 새 이름으로 실행하려면 `GEOPILOT_CONTAINER=final_demo_rviz bash run_demo.sh 5 2026 --rviz-3d`를 사용한다.
- `Authorization required` 또는 `could not connect to display`가 나오면 현재 화면의 Ubuntu 터미널에서 `echo "$DISPLAY"`와 `command -v xauth`를 확인한다. 인증 쿠키를 출력하거나 X11 접근 제한을 해제할 필요가 없다.

## GPU와 X11을 연결해 컨테이너 안에서 실행하기

Ubuntu 데스크톱 호스트에서 다음 명령을 실행한다. `shell.sh`는 GPU, 현재 화면의 X11 소켓과 인증 쿠키만 전달하고 네트워크를 끈다. 호스트에서 직접 `bash run.sh`로 주행 중이라면 종료한 뒤 진행한다.

```bash
cd ~/GeoPilot-Pace/pace
bash shell.sh
```

기본 이미지와 제출 이미지 모두 `misys:final_demo`다. 새 셸에서 작업 폴더를 변경하지 않고 아래 명령을 순서대로 실행한다. 두 번째 숫자 2026은 예시 시드다.

```bash
cat /home/misys/README.md
nvidia-smi -L
echo "$DISPLAY"
bash run_demo.sh --check
bash run_demo.sh 5 2026 --rviz-3d
```

`run_demo.sh`가 ROS 2와 레이스 스택 환경을 설정하고 시뮬레이터, 공식 채점기와 제어기를 시작한다. 옵션을 생략하면 3D 관전 화면이 열린다. LiDAR 전용 화면은 `bash run_demo.sh 5 2026 --lidar-only`로 연다. 종료 후 `exit`를 입력하면 호스트의 `results/shell-*`에 로그를 저장한다. 이미지 외에 파일이 없는 환경을 위한 수동 Docker 명령은 [컨테이너 내부 안내서](https://github.com/pineapple3544/RouterTLN/blob/main/pace/payload/README.md)에 있다.

### 연속 10랩 종료 조건 적용

이 버전의 `pace` 폴더 전체를 사용한다. `payload/session.bundle`에 실행기 변경분이 들어 있어 설치된 Pace 이미지를 다시 다운로드할 필요가 없다. Docker BuildKit이 네트워크 없이 실행기와 내장 `install_final_demo.sh`를 함께 갱신한다.

강의 원본 `race_manager`가 장애물을 배치하고 세션별 무충돌 랩을 집계한다. 실행기는 원본 채점 로그의 `sessions[].lap_count`를 읽어 한 세션에서 10랩을 달성하거나 첫 결승선 통과 후 180초가 지나면 주행과 채점을 끝내고 Ctrl+C를 누를 때까지 화면을 유지한다. 충돌 전후의 랩은 합산하지 않는다. 예를 들어 첫 세션 1랩 후 충돌하고 재배치 직후 부분 랩을 한 번 기록했다면 누적 12번째 통과가 두 번째 세션의 10랩이다. 재배치로 평가 시간이 늘어나지 않는다.

```bash
cd ~/GeoPilot-Pace/pace
bash install.sh --offline
```

기존 `misys:final_demo`의 서류만 갱신할 때는 그 대신 `bash update_readme.sh misys:final_demo`를 사용한다. 이 명령은 구버전 제어기를 Pace로 교체하지 않는다. 실제 제출 전에는 사용하려는 이미지의 제어기와 영상 버전, 발표 PDF를 대조한다.

## 강의 이미지에서 직접 빌드하기

이 절차는 전체 이력이 있는 Git 저장소에서만 사용할 수 있다. Release의 실행 도구 묶음에는 전체 Git 이력이 없다. 얕은 복제본은 저장소 루트에서 `git fetch --unshallow origin`으로 이력을 먼저 받는다.

- `build.sh`는 SHA-256을 검증하고 `misys:final_demo`를 준비한다.
- `assemble.py`는 전체 Git 복제본에서 실험 커밋의 이력과 `payload` 파일을 묶는다. 호스트의 브랜치와 커밋은 그대로 유지된다.
- `Dockerfile`은 원본 이미지 또는 호환되는 기존 제출 이미지를 기반으로 별도의 레이어에서 설치한다. 컨테이너 안에 `/home/misys/install_final_demo.sh`와 강의 기본 3D RViz가 포함된다.
- `run.sh`는 벤치마크와 같은 제어기를 쓰는지 확인한 뒤 시뮬레이터 한 개를 시작한다.

원본에서 재설치할 때는 `bash pace/build.sh misys:forza_full`, 기존 LiDAR 제출 이미지에서 설치할 때는 `bash pace/build.sh misys:final_demo`로 기반 이미지를 지정할 수 있다. 이미 같은 버전의 이미지가 있으면 재사용한다. 지원 목록에 없는 이전 이미지를 사용하면 설치가 중단된다. 이 경우 저장한 전체 Docker 이미지를 불러온다.
