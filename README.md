# GeoPilot Pace

Berlin에서 LiDAR로 주행하는 F1TENTH 제어기다. 현재 main은 GeoPilot Pace이며, 기존 제출본은 [9e2c7e2](https://github.com/pineapple3544/RouterTLN/tree/9e2c7e2a7df3c416ccc8b791993a9976f1807a8a)에 남아 있다. 일반 주행 300랩의 평균은 기존 10.758초에서 9.608초로 **1.150초** 빨라졌다.

최종 일반 주행은 30회 모두 첫 시도에 10랩을 마쳤다. 고난도까지 포함한 세 단계의 첫 시도 완주율은 **96.30%로 99%에 미달**했다. 미완주 6회는 모두 장애물 5개 조건에서 나왔고, 같은 시드로 한 번씩 다시 달렸을 때는 모두 완주했다.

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

같은 폴더에서 다음 주행은 `bash run.sh 5 2026`만 실행한다. 영상은 호스트의 `pace/payload/final_demo.mp4`와 컨테이너의 `/home/misys/final_demo.mp4`에 있다. 호스트에서 `pace` 폴더로 이동한 후 `xdg-open payload/final_demo.mp4`로 재생할 수 있다. 발표 자료는 [강의노트 PDF](pace/presentation/final_presentation.pdf)와 [발표자 노트를 포함한 PPTX](pace/presentation/final_presentation.pptx)로 제공한다.

### 공식 PC의 발표 자료 갱신

기본 설치는 발표자를 팀원 1~4로 표시한 공개본을 사용한다. 채점용 실명본은 GitHub에 올리지 않는다. 기존 Pace 이미지가 있는 PC에는 별도로 전달받은 `GeoPilot-submission.zip`을 다운로드 폴더에 저장하고 최신 main의 `pace` 폴더에서 실행한다.

```bash
bash update_presentation.sh "$HOME/Downloads/GeoPilot-submission.zip"
docker run --rm --pull=never --network none misys:final_demo --check-submission
docker run --rm --pull=never --network none --entrypoint bash misys:final_demo -ec 'cd /home/misys && sha256sum -c presentation.sha256'
```

`Presentation: submission`과 `Ready misys:final_demo`를 확인한다. `--check-submission`은 영상과 PDF 무결성을 검사하므로 공개본도 통과한다. PPTX까지 확인하려면 마지막 명령을 쓴다. 재설치 스크립트에도 같은 두 파일이 들어간다. 업데이트는 네트워크가 없어도 가능하며 기존 컨테이너에는 적용되지 않는다. 새 컨테이너는 `bash shell.sh`로 연다. 최초 설치 시에는 `PACE_SUBMISSION_ZIP="$HOME/Downloads/GeoPilot-submission.zip" bash install.sh`로 한 번에 적용할 수 있다. 실명본이 설치된 후에는 일반 설치를 다시 실행해도 실명본을 유지한다.

## Docker 이미지로 처음 설치하기

[GeoPilot Pace Release](https://github.com/pineapple3544/RouterTLN/releases/tag/geopilot-pace-834ec60bd)는 Ubuntu x86-64용 주행 이미지와 실행 스크립트를 제공한다. 강의 원본 이미지나 별도 ROS 설치 없이 시작할 수 있다. 기존 이미지에 실행기 변경분을 적용할 때는 Docker BuildKit을 사용한다. 최신 설치 스크립트는 main과 업데이트 압축파일 `pace-session-terminal-136413b.tar.gz`에 포함된다.

- Docker Engine과 NVIDIA 드라이버, Docker에서 `--gpus all`을 사용할 수 있는 NVIDIA Container Toolkit을 먼저 준비한다. 설치 명령에는 Bash, Git, curl, sha256sum이 필요하다.
- 강의 3D RViz와 2D RViz는 X11 또는 XWayland가 연결된 Ubuntu 데스크톱 터미널에서 실행한다. 호스트에 `xauth`가 필요하다.
- 이미지 파일 10개는 합계 약 9.4 GiB이고, 설치 후 이미지의 표시 크기는 약 32 GB다. Docker 임시 공간을 포함해 여유 공간 50 GB 이상을 권장한다.
- 처음 설치할 때만 아래 명령으로 저장소를 복제한다. 기존 설치본은 위의 업데이트 절차를 따른다.

```bash
git clone --depth 1 https://github.com/pineapple3544/RouterTLN.git ~/GeoPilot-Pace
cd ~/GeoPilot-Pace/pace
bash install.sh
bash run.sh 5 2026 --rviz-3d
```

`install.sh`가 Release에서 `image-parts/`로 10개 조각을 받고, 각 파일의 SHA-256을 대조한 뒤 순서대로 Docker에 전달한다. 별도 합본을 저장하지 않는다. 중간에 끊기면 같은 명령을 다시 실행한다. 제어기와 강의 설정, GPU를 확인한 뒤 `Ready misys:final_demo`가 나오면 준비가 끝난다. 네트워크는 다운로드 때만 필요하다.

한 번에 한 주행만 실행한다. 실행기는 한 시뮬레이터에서 공식 채점기와 제어기를 함께 시작한다. ROS 환경을 직접 설정할 필요가 없다. 매 랩의 시간과 종료 후 최단 기록은 터미널에, 로그는 실행한 폴더의 `results/`에 남는다. 공식 스캔을 그대로 쓰며 자체 노이즈는 벤치마크 및 녹화에만 추가한다.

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

## 네트워크가 차단된 평가 PC로 옮기기

인터넷이 되는 PC에서 위 저장소나 실행 도구를 받은 뒤 `pace` 폴더 안에서 다음 명령을 실행한다. 다운로드 전용 모드는 Docker나 GPU가 없어도 된다.

```bash
bash install.sh --download-only
```

`image-parts/`를 포함한 **저장소 전체**를 사용할 PC의 `~/GeoPilot-Pace`로 복사한다. 파일을 직접 받았다면 Release의 `geopilot-pace-834ec60bd.tar.part01`부터 `part10`까지 모두 `pace/image-parts/`에 넣는다. 아래 명령은 네트워크에 접속하지 않는다.

```bash
cd ~/GeoPilot-Pace/pace
bash install.sh --offline
bash run.sh 5 2026 --rviz-3d
```

이전 이미지에서 `Missing submission media: final_presentation.pdf`가 표시되면 위의 발표 자료 갱신을 실행한다. 이전 버전의 `offline/`, `upgrade/` 스크립트는 기존 제출용 제어기를 사용한다.

강의 이미지에서 직접 빌드하는 방법은 [pace 빌드 설명](pace/README.md)을 참고한다. 이미지 설치와 달리 전체 Git 이력이 필요하다.

## 설치 검증

강의 원본, 기존 제출 이미지, 실습실 이전 이미지(`d0c8a8bf0d4f`)를 각각 기반으로 오프라인 설치 후 제어기와 강의 제공 파일 5개의 해시를 확인했다. 개발 PC의 3D RViz에서도 시드 2026, 장애물 5개로 10랩을 무충돌 완주했다. 추가 노이즈 없이 실행한 설치 확인용 주행은 아래 벤치마크에서 제외했다.

## 일반과 고난도 결과

같은 시드와 노이즈 설정에서 기존 제출본 기록과 비교했다. 기본 3회, 확장 5회 후 최종 10회 단계의 결과다. 한 행은 각 배치의 출발 랩까지 포함한 100랩이다. 랩타임 단위는 초, 제어 연산 단위는 ms다.

| 조건 | 장애물 | 제출본 평균 | 최단 | 평균 | 최장 | 단축 | 첫 시도 완주 | 제어 연산 |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|
| 일반 | 1 | 9.923 | 7.890 | **8.811** | 10.090 | 1.112 | 10/10 | 1.049 |
| 일반 | 3 | 10.860 | 8.540 | **9.651** | 11.130 | 1.209 | 10/10 | 1.142 |
| 일반 | 5 | 11.492 | 9.050 | **10.362** | 12.590 | 1.130 | 10/10 | 1.181 |
| 첫 랩 고난도 | 1 | 9.936 | 7.950 | **8.790** | 10.520 | 1.146 | 10/10 | 1.063 |
| 첫 랩 고난도 | 3 | 10.826 | 8.770 | **9.669** | 10.950 | 1.157 | 10/10 | 1.164 |
| 첫 랩 고난도 | 5 | 11.746 | 9.030 | **10.411** | 11.780 | 1.334 | 9/10 | 1.220 |
| 매 랩 고난도 | 1 | 10.469 | 8.780 | **9.474** | 11.190 | 0.995 | 10/10 | 1.095 |
| 매 랩 고난도 | 3 | 11.098 | 8.929 | **10.007** | 11.150 | 1.091 | 10/10 | 1.132 |
| 매 랩 고난도 | 5 | 12.017 | 9.870 | **10.825** | 12.199 | 1.192 | 9/10 | 1.201 |

첫 시도 완주는 최종 10회 단계에서 88/90회, 전체 단계에서 156/162회(96.30%)였다. 배치별 미완주 시 같은 조건의 재시도 한 번을 허용해 162/162개를 완주했다. 모든 시도를 분모로 쓰면 162/168회(96.43%)다. 실습실은 장애물 개수별로 한 번만 달리므로 첫 시도 수치를 함께 확인해야 한다. 전체 시도의 벽 충돌은 1건, 장애물 충돌은 0건이었다.

표는 요청한 장애물 수를 기준으로 묶었다. 일반 5개 조건에서 기존 시뮬레이터가 5개를 모두 배치한 랩은 양쪽 기록에 공통으로 92랩이었다. 이 92랩만 비교해도 평균 1.152초 단축됐다.

[상세 보고서](experiments/berlin-official/pace/README.md) · [한글 요약 CSV](experiments/berlin-official/pace/scorecard.csv) · [첫 시도 채점](experiments/berlin-official/pace/first-attempts.csv) · [재시도 포함 원자료](experiments/berlin-official/pace/attempts.csv) · [시드별 비교](experiments/berlin-official/pace/paired-runs.csv)

## 제어기 변경

1. [주기적 기준선 최적화](include/el/pace_reference.hpp)로 경로 길이와 곡률을 함께 고려한다. 급커브 앞에서는 속도를 두 단계로 낮추며 조향 보정량을 줄여 차체의 회전이 가라앉을 시간을 확보한다.
2. [조향과 속도 추종](src/scenario_driver.cpp)은 제동 중의 미끄러짐과 조향 지연을 예측한다. 장애물이 차 옆을 지나면 다음 장애물과 곡률, 실제 관측 거리를 다시 검사해 가속 시점을 앞당긴다.
3. [속도 제한](include/el/tracker_speed.hpp)과 [제동 검사](include/el/section_router.hpp)는 확인한 경로 구간에서 정지 가능성을 계산한다. 최고속도 명령은 기존 8.1m/s다.

일반 5개 조건에서 두 버전이 같은 장애물을 지나간 [296건의 기록](experiments/berlin-official/pace/paired-exit-speeds.csv)을 비교했다. 장애물이 차량 옆에서 진행축 기준 0.75m 뒤로 이동할 때까지 평균 속도 증가량은 0.155m/s에서 0.422m/s로 커졌다.

정적 Berlin 지도와 LiDAR로 차량 위치와 장애물 크기를 추정한다. 시뮬레이터 GT, TF, TLN을 주행 제어에 쓰지 않는다. 장애물 수와 시드에 따라 설정을 바꾸지 않았다. 검증에 사용한 제어기 커밋은 [`834ec60bd`](https://github.com/pineapple3544/RouterTLN/commit/834ec60bd4c068c9d05610473e848d55ec7b547e)이다. 이후 관전 화면 변경도 해당 제어기 바이너리를 그대로 사용한다.

[기존 제출본의 구성과 기여 기록](https://github.com/pineapple3544/RouterTLN/blob/9e2c7e2a7df3c416ccc8b791993a9976f1807a8a/README.md) · 담당 KN_Yeon
