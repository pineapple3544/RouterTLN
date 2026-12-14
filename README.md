# GeoPilot Pace

Berlin에서 LiDAR로 주행하는 F1TENTH 제어기다. 현재 main은 GeoPilot Pace이며, 기존 제출본은 [9e2c7e2](https://github.com/pineapple3544/RouterTLN/tree/9e2c7e2a7df3c416ccc8b791993a9976f1807a8a)에 남아 있다. 일반 주행 300랩의 평균은 기존 10.758초에서 9.608초로 **1.150초** 빨라졌다.

최종 일반 주행은 30회 모두 첫 시도에 10랩을 마쳤다. 고난도까지 포함한 세 단계의 첫 시도 완주율은 **96.30%로 99%에 미달**했다. 미완주 6회는 모두 장애물 5개 조건에서 나왔고, 같은 시드로 한 번씩 다시 달렸을 때는 모두 완주했다.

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

## Docker 이미지로 처음 설치하기

[GeoPilot Pace Release](https://github.com/pineapple3544/RouterTLN/releases/tag/geopilot-pace-834ec60bd)는 Ubuntu x86-64용 주행 이미지와 실행 스크립트를 제공한다. 강의 원본 이미지나 별도 ROS 설치 없이 시작할 수 있다. 기존 이미지에 실행기 변경분을 적용할 때는 Docker BuildKit을 사용한다. 기존 `misys:final_demo` 태그는 유지된다.

- Docker Engine과 NVIDIA 드라이버, Docker에서 `--gpus all`을 사용할 수 있는 NVIDIA Container Toolkit을 먼저 준비한다. 설치 명령에는 Bash, Git, curl, sha256sum이 필요하다.
- 강의 3D RViz와 2D RViz는 X11 또는 XWayland가 연결된 Ubuntu 데스크톱 터미널에서 실행한다. 호스트에 `xauth`가 필요하다.
- 이미지 파일 10개는 합계 약 9.4 GiB이고, 설치 후 이미지의 표시 크기는 약 32 GB다. Docker 임시 공간을 포함해 여유 공간 50 GB 이상을 권장한다.
- 다음 명령은 `~/GeoPilot`이 새 폴더인 경우다. 같은 버전의 저장소가 있으면 첫 줄을 건너뛴다.

```bash
git clone --depth 1 https://github.com/pineapple3544/RouterTLN.git ~/GeoPilot
cd ~/GeoPilot/pace
bash install.sh
bash run.sh 5 2026 --rviz-3d
```

`install.sh`가 Release에서 `image-parts/`로 10개 조각을 받고, 각 파일의 SHA-256을 대조한 뒤 순서대로 Docker에 전달한다. 별도 합본을 저장하지 않는다. 중간에 끊기면 같은 명령을 다시 실행한다. 제어기와 강의 설정, GPU를 확인한 뒤 `Ready geopilot:pace-834ec60bd`가 나오면 준비가 끝난다. 네트워크는 다운로드 때만 필요하다.

## 이미 Pace 이미지가 설치된 경우

기존 Pace 이미지에 연속 랩 종료 조건을 적용하려면 이 버전의 설치 도구로 한 번 갱신한다. `misys:final_demo`나 `gpu_docker:latest`만 보인다면 위 설치 절차를 따른다. 설치 스크립트는 해당 Pace 태그가 이미 있으면 다운로드 없이 검사한다. 제어기 해시가 다르면 실행을 중단한다.

```bash
cd ~/GeoPilot/pace
docker image inspect geopilot:pace-834ec60bd
bash install.sh --offline
bash run.sh 5 2026 --rviz-3d
```

이후에는 같은 디렉터리에서 `bash run.sh 5 2026 --rviz-3d`만 실행하면 된다.

| 화면 | 실행 예시 |
|---|---|
| 강의 기본 3D RViz | `bash run.sh 5 2026 --rviz-3d` |
| 2D RViz | `bash run.sh 3 2026 --rviz` |
| 화면 없이 주행 | `bash run.sh 1 2026` |

첫 번째 숫자는 장애물 수(1, 3, 5), 두 번째는 시드다. 한 번에 하나의 명령만 실행한다. 실행기는 한 시뮬레이터에서 공식 채점기와 제어기를 함께 시작한다. ROS 환경을 직접 설정할 필요가 없다. 매 랩의 시간과 종료 후 최단 기록은 터미널에, 로그는 실행한 폴더의 `results/`에 남는다. 공식 스캔을 그대로 쓰며 자체 노이즈는 벤치마크 및 녹화에만 추가한다.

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

## 네트워크가 차단된 평가 PC로 옮기기

인터넷이 되는 PC에서 위 저장소나 실행 도구를 받은 뒤 `pace` 폴더 안에서 다음 명령을 실행한다. 다운로드 전용 모드는 Docker나 GPU가 없어도 된다.

```bash
bash install.sh --download-only
```

`image-parts/`를 포함한 **pace 폴더 전체**를 평가 PC의 `~/GeoPilot/pace`로 복사한다. 파일을 직접 받았다면 Release의 `geopilot-pace-834ec60bd.tar.part01`부터 `part10`까지 모두 `pace/image-parts/`에 넣는다. 아래 명령은 네트워크에 접속하지 않는다.

```bash
cd ~/GeoPilot/pace
bash install.sh --offline
bash run.sh 5 2026 --rviz-3d
```

설치를 마친 뒤 `Missing submission media: final_presentation.pdf`는 발표 PDF만 남았다는 뜻이다. 이 버전은 데모 영상까지 포함한다. 이전 버전의 `offline/`, `upgrade/` 스크립트는 기존 제출용 제어기를 사용한다.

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

정적 Berlin 지도와 LiDAR로 차량 위치와 장애물 크기를 추정한다. 시뮬레이터 GT, TF, TLN을 주행 제어에 쓰지 않는다. 장애물 수와 시드에 따라 설정을 바꾸지 않았다. 검증에 사용한 제어기 커밋은 [`834ec60bd`](https://github.com/pineapple3544/RouterTLN/commit/834ec60bd4c068c9d05610473e848d55ec7b547e)이다. 이후 배포용 커밋은 설치 도구와 결과 문서만 추가한다.

[기존 제출본의 구성과 기여 기록](https://github.com/pineapple3544/RouterTLN/blob/9e2c7e2a7df3c416ccc8b791993a9976f1807a8a/README.md) · 담당 KN_Yeon
