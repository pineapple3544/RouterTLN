# GeoPilot Pace 설치와 실행

[전체 안내](https://github.com/pineapple3544/RouterTLN#readme) · [주행 이미지](https://github.com/pineapple3544/RouterTLN/releases/tag/geopilot-pace-834ec60bd)

Ubuntu x86-64에서 Docker와 NVIDIA GPU 연동을 준비하고 이 폴더에서 실행한다.

```bash
bash install.sh
bash run.sh 5 2026 --rviz-3d
```

기존에 `geopilot:pace-834ec60bd`가 있다면 `bash run.sh 5 2026 --rviz-3d`만 실행해도 된다. 2D는 `--rviz`, 화면 없이 실행할 때는 옵션을 생략한다. 첫 번째 숫자는 장애물 수(1, 3, 5), 두 번째는 시드다. X11 또는 XWayland 터미널에서 xauth를 사용할 수 있어야 RViz가 표시된다.

Release 파일 10개(약 9.4 GiB)는 `install.sh`가 내려받아 `image.sha256`과 대조하고 Docker에 직접 로드한다. 네트워크 연결 없이 설치하려면 온라인 PC에서 `bash install.sh --download-only`를 실행한 다음 `image-parts/`를 포함한 폴더 전체를 옮겨 `bash install.sh --offline`을 실행한다. 주행용 이미지에는 제출용 영상과 PDF가 포함되지 않는다.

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

### 이미 설치한 PC의 내부 README 갱신

최신 main의 `pace` 폴더 또는 [실행 도구 묶음](https://github.com/pineapple3544/RouterTLN/releases/download/geopilot-pace-834ec60bd/pace-guide.tar.gz)을 사용한다. 이미지 10개 조각을 다시 받을 필요가 없다. 컨테이너 내부의 `README.md`와 `install_final_demo.sh` 안에 있는 안내서를 함께 업데이트한다. 이전 이미지는 별도 태그로 보관하고 제어기, 강의 설정과 기존 영상은 유지한다. 갱신 후에는 새 컨테이너를 연다.

```bash
cd ~/GeoPilot/pace
bash install.sh --offline
```

기존 `misys:final_demo`의 서류만 갱신할 때는 그 대신 `bash update_readme.sh misys:final_demo`를 사용한다. 이 명령은 구버전 제어기를 Pace로 교체하지 않는다. 실제 제출 전에는 사용하려는 이미지의 제어기와 영상 버전, 발표 PDF를 대조한다.

## 강의 이미지에서 직접 빌드하기

이 절차는 전체 이력이 있는 Git 저장소에서만 사용할 수 있다. Release의 실행 도구 묶음은 빌드용 파일을 포함하지 않는다. 얕은 복제본은 저장소 루트에서 `git fetch --unshallow origin`으로 이력을 먼저 받는다.

- `build.sh`는 SHA-256을 검증하고 이전 이미지를 유지한 채 `geopilot:pace-834ec60bd`를 준비한다.
- `assemble.py`는 전체 Git 복제본에서 실험 커밋의 이력과 `payload` 파일을 묶는다. 호스트의 브랜치와 커밋은 그대로 유지된다.
- `Dockerfile`은 원본 이미지 또는 호환되는 기존 제출 이미지를 기반으로 별도의 레이어에서 설치한다. 컨테이너 안에 `/home/misys/install_final_demo.sh`와 강의 기본 3D RViz가 포함된다.
- `run.sh`는 벤치마크와 같은 제어기를 쓰는지 확인한 뒤 시뮬레이터 한 개를 시작한다.

원본에서 재설치할 때는 `bash pace/build.sh misys:forza_full`, 기존 LiDAR 제출 이미지에서 설치할 때는 `bash pace/build.sh misys:final_demo`로 기반 이미지를 지정할 수 있다. 이미 같은 버전의 이미지가 있으면 재사용한다. 지원 목록에 없는 이전 이미지를 사용하면 설치가 중단된다. 이 경우 저장한 전체 Docker 이미지를 불러온다.
