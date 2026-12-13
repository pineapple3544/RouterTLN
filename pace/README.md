# GeoPilot Pace 설치 파일

[저장소의 실행 절차](../README.md)를 따른다. 이 경로는 834ec60bd 제어기의 설치 도구다.

- `build.sh`는 SHA-256을 검증하고 이전 이미지를 유지한 채 `geopilot:pace-834ec60bd`를 준비한다.
- `assemble.py`는 전체 Git 복제본에서 실험 커밋의 이력과 `payload` 파일을 묶는다. 호스트의 브랜치와 커밋은 그대로 유지된다.
- `Dockerfile`은 원본 이미지 또는 호환되는 기존 제출 이미지를 기반으로 별도의 레이어에서 설치한다. 컨테이너 안에 `/home/misys/install_final_demo.sh`와 강의 기본 3D RViz가 포함된다.
- `run.sh`는 벤치마크와 같은 제어기를 쓰는지 확인한 뒤 시뮬레이터 한 개를 시작한다.

원본에서 재설치할 때는 `bash pace/build.sh misys:forza_full`, 기존 LiDAR 제출 이미지에서 설치할 때는 `bash pace/build.sh misys:final_demo`로 기반 이미지를 지정할 수 있다. 이미 같은 버전의 이미지가 있으면 재사용한다. 지원 목록에 없는 이전 이미지를 사용하면 설치가 중단된다. 이 경우 저장한 전체 Docker 이미지를 불러온다.
