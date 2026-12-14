# GeoPilot Pace 설치와 실행

[전체 안내](https://github.com/pineapple3544/RouterTLN#readme) · [주행 이미지](https://github.com/pineapple3544/RouterTLN/releases/tag/geopilot-pace-834ec60bd)

Ubuntu x86-64에서 Docker와 NVIDIA GPU 연동을 준비하고 이 폴더에서 실행한다.

```bash
bash install.sh
bash run.sh 5 2026 --rviz-3d
```

기존 `geopilot:pace-834ec60bd`를 `bash install.sh --offline`으로 한 번 갱신한 뒤에는 `bash run.sh 5 2026 --rviz-3d`만 실행해도 된다. 2D는 `--rviz`, 화면 없이 실행할 때는 옵션을 생략한다. 첫 번째 숫자는 장애물 수(1, 3, 5), 두 번째는 시드다. X11 또는 XWayland 터미널에서 xauth를 사용할 수 있어야 RViz가 표시된다.

Release 파일 10개(약 9.4 GiB)는 `install.sh`가 내려받아 `image.sha256`과 대조하고 Docker에 직접 로드한다. 네트워크 연결 없이 설치하려면 온라인 PC에서 `bash install.sh --download-only`를 실행한 다음 `image-parts/`를 포함한 폴더 전체를 옮겨 `bash install.sh --offline`을 실행한다. 설치 후 영상이 포함되며 발표 PDF는 별도 추가한다.

## 데모 영상과 실습실 PC 업데이트

[최종 데모 영상 다운로드](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/final_demo.mp4) · [랩별 기록 CSV](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/video-sessions.csv) · [영상과 설치 도구 묶음](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/pace-session-demo.tar.gz)

영상은 Berlin에서 자체 LiDAR 노이즈를 켜고 녹화한 5분 7초 분량이다. 장애물 1·3·5개를 요청한 세 주행 모두 한 세션에서 10랩씩 무충돌 완주했다. 최단 랩은 각각 7.931초, 9.019초, 9.159초다. 평가 주행은 자체 노이즈 없이 공식 스캔을 사용한다.

기존 Pace 이미지가 있다면 아래 명령으로 영상과 연속 10랩 종료 조건을 함께 적용한다. 파일을 새 폴더에 풀어 기존 폴더와 주행 로그를 보존한다. `bash install.sh`는 Pace 이미지가 없을 때만 약 9.4 GiB를 추가로 내려받는다. Docker BuildKit과 NVIDIA GPU 연동이 필요하다.

```bash
mkdir -p ~/GeoPilot-demo
cd ~/GeoPilot-demo
curl -fL --retry 3 https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/pace-session-demo.tar.gz -o pace-session-demo.tar.gz
tar -xzf pace-session-demo.tar.gz
cd pace
sha256sum -c SHA256SUMS
bash install.sh
bash run.sh 5 2026 --rviz-3d
```

같은 폴더에서 다음 주행은 `bash run.sh 5 2026 --rviz-3d`만 실행한다. 영상은 호스트의 `pace/payload/final_demo.mp4`와 컨테이너의 `/home/misys/final_demo.mp4`에 있다. 호스트에서 `pace` 폴더로 이동한 후 `xdg-open payload/final_demo.mp4`로 재생할 수 있다. 발표 PDF는 별도 추가 대상이다.

## GPU와 X11을 연결해 컨테이너 안에서 실행하기

Ubuntu 데스크톱 호스트에서 다음 명령을 실행한다. `shell.sh`는 GPU, 현재 화면의 X11 소켓과 인증 쿠키만 전달하고 네트워크를 끈다. 호스트에서 직접 `bash run.sh`로 주행 중이라면 종료한 뒤 진행한다.

```bash
cd ~/GeoPilot/pace
bash shell.sh geopilot:pace-834ec60bd
```

실제로 설치한 제출 이미지가 `misys:final_demo`이면 마지막 명령은 `bash shell.sh misys:final_demo`다. 새 셸 안에서는 아래 명령을 순서대로 실행한다. 두 번째 숫자 2026은 예시 시드다.

```bash
cd /home/misys
cat README.md
nvidia-smi -L
echo "$DISPLAY"
bash run_demo.sh --check
bash run_demo.sh 5 2026 --rviz-3d
```

`run_demo.sh`가 ROS 2와 레이스 스택 환경을 설정하고 시뮬레이터, 공식 채점기와 제어기를 시작한다. `--rviz`는 2D, 옵션을 생략하면 화면 없이 주행한다. 종료 후 `exit`를 입력하면 호스트의 `results/shell-*`에 로그를 저장한다. 이미지 외에 파일이 없는 환경을 위한 수동 Docker 명령은 [컨테이너 내부 안내서](https://github.com/pineapple3544/RouterTLN/blob/main/pace/payload/README.md)에 있다.

### 연속 10랩 종료 조건 적용

이 버전의 `pace` 폴더 전체를 사용한다. `payload/session.bundle`에 실행기 변경분이 들어 있어 설치된 Pace 이미지를 다시 다운로드할 필요가 없다. Docker BuildKit이 네트워크 없이 실행기와 내장 `install_final_demo.sh`를 함께 갱신한다. 이전 이미지는 `-before-session-`이 붙은 태그로 보존한다. 이미 열어 둔 컨테이너는 종료하고 새로 실행한다.

강의 원본 `race_manager`가 장애물을 배치하고 세션별 무충돌 랩을 집계한다. 실행기는 원본 채점 로그의 `sessions[].lap_count`를 읽어 한 세션에서 10랩을 달성하거나 첫 결승선 통과 후 180초가 지나면 RViz와 주행 프로세스를 종료한다. 충돌 전후의 랩은 합산하지 않는다. 예를 들어 첫 세션 1랩 후 충돌하고 재배치 직후 부분 랩을 한 번 기록했다면 누적 12번째 통과가 두 번째 세션의 10랩이다. 재배치로 평가 시간이 늘어나지 않는다.

```bash
cd ~/GeoPilot/pace
bash install.sh --offline
```

기존 `misys:final_demo`의 서류만 갱신할 때는 그 대신 `bash update_readme.sh misys:final_demo`를 사용한다. 이 명령은 구버전 제어기를 Pace로 교체하지 않는다. 실제 제출 전에는 사용하려는 이미지의 제어기와 영상 버전, 발표 PDF를 대조한다.

## 강의 이미지에서 직접 빌드하기

이 절차는 전체 이력이 있는 Git 저장소에서만 사용할 수 있다. Release의 실행 도구 묶음에는 전체 Git 이력이 없다. 얕은 복제본은 저장소 루트에서 `git fetch --unshallow origin`으로 이력을 먼저 받는다.

- `build.sh`는 SHA-256을 검증하고 이전 이미지를 유지한 채 `geopilot:pace-834ec60bd`를 준비한다.
- `assemble.py`는 전체 Git 복제본에서 실험 커밋의 이력과 `payload` 파일을 묶는다. 호스트의 브랜치와 커밋은 그대로 유지된다.
- `Dockerfile`은 원본 이미지 또는 호환되는 기존 제출 이미지를 기반으로 별도의 레이어에서 설치한다. 컨테이너 안에 `/home/misys/install_final_demo.sh`와 강의 기본 3D RViz가 포함된다.
- `run.sh`는 벤치마크와 같은 제어기를 쓰는지 확인한 뒤 시뮬레이터 한 개를 시작한다.

원본에서 재설치할 때는 `bash pace/build.sh misys:forza_full`, 기존 LiDAR 제출 이미지에서 설치할 때는 `bash pace/build.sh misys:final_demo`로 기반 이미지를 지정할 수 있다. 이미 같은 버전의 이미지가 있으면 재사용한다. 지원 목록에 없는 이전 이미지를 사용하면 설치가 중단된다. 이 경우 저장한 전체 Docker 이미지를 불러온다.
