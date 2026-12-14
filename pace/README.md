# GeoPilot Pace 설치와 실행

[전체 안내](https://github.com/pineapple3544/RouterTLN#readme) · [주행 이미지](https://github.com/pineapple3544/RouterTLN/releases/tag/geopilot-pace-834ec60bd)

Ubuntu x86-64에서 Docker와 NVIDIA GPU 연동을 준비하고 이 폴더에서 실행한다.

```bash
bash install.sh
bash run.sh 5 2026 --rviz-3d
```

기존에 `geopilot:pace-834ec60bd`가 있다면 `bash run.sh 5 2026 --rviz-3d`만 실행해도 된다. 2D는 `--rviz`, 화면 없이 실행할 때는 옵션을 생략한다. 첫 번째 숫자는 장애물 수(1, 3, 5), 두 번째는 시드다. X11 또는 XWayland 터미널에서 xauth를 사용할 수 있어야 RViz가 표시된다.

Release 파일 10개(약 9.4 GiB)는 `install.sh`가 내려받아 `image.sha256`과 대조하고 Docker에 직접 로드한다. 네트워크 연결 없이 설치하려면 온라인 PC에서 `bash install.sh --download-only`를 실행한 다음 `image-parts/`를 포함한 폴더 전체를 옮겨 `bash install.sh --offline`을 실행한다. 주행용 이미지에는 제출용 영상과 PDF가 포함되지 않는다.

## 강의 이미지에서 직접 빌드하기

이 절차는 전체 이력이 있는 Git 저장소에서만 사용할 수 있다. Release의 실행 도구 묶음은 빌드용 파일을 포함하지 않는다. 얕은 복제본은 저장소 루트에서 `git fetch --unshallow origin`으로 이력을 먼저 받는다.

- `build.sh`는 SHA-256을 검증하고 이전 이미지를 유지한 채 `geopilot:pace-834ec60bd`를 준비한다.
- `assemble.py`는 전체 Git 복제본에서 실험 커밋의 이력과 `payload` 파일을 묶는다. 호스트의 브랜치와 커밋은 그대로 유지된다.
- `Dockerfile`은 원본 이미지 또는 호환되는 기존 제출 이미지를 기반으로 별도의 레이어에서 설치한다. 컨테이너 안에 `/home/misys/install_final_demo.sh`와 강의 기본 3D RViz가 포함된다.
- `run.sh`는 벤치마크와 같은 제어기를 쓰는지 확인한 뒤 시뮬레이터 한 개를 시작한다.

원본에서 재설치할 때는 `bash pace/build.sh misys:forza_full`, 기존 LiDAR 제출 이미지에서 설치할 때는 `bash pace/build.sh misys:final_demo`로 기반 이미지를 지정할 수 있다. 이미 같은 버전의 이미지가 있으면 재사용한다. 지원 목록에 없는 이전 이미지를 사용하면 설치가 중단된다. 이 경우 저장한 전체 Docker 이미지를 불러온다.
