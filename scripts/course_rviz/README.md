# Berlin 강의 RViz 실행기

강의 이미지의 `forza_rviz.rviz`와 `ego_racecar.xacro`를 읽어 Berlin에 맞춘 화면을 연다. 시뮬레이터의 정답 위치에 의존하는 표시 항목은 제거하고 차량과 장애물을 LiDAR 추정값으로 표시한다. 기존 평가 실행기와 Docker 이미지는 그대로 유지된다.

## 최신 제출 이미지

이미지에 플러그인이 내장된 경우 설치 폴더의 `bash run.sh 5 2026 --rviz-3d`를 사용한다. 이 폴더의 별도 실행기는 이전 이미지를 위한 선택 사항이다.

## 이전 이미지에서 별도 실행하기

RouterTLN의 LiDAR 버전 `misys:final_demo` 이미지, NVIDIA GPU 사용이 가능한 Docker, X11 또는 XWayland와 xauth가 필요하다. 강의 원본 이미지만 있는 경우에는 먼저 RouterTLN 평가 이미지를 설치한다.

[평가 이미지 업데이트 방법](https://github.com/pineapple3544/RouterTLN/tree/main/upgrade)을 참고한다. 공개 소스 `f158620`에서 공식 `/scan`을 사용하는 버전으로 확인할 수 있다. 이전 이미지에서는 기존 노이즈 설정이 유지된다.

처음에는 Ubuntu 데스크톱 터미널에서 아래 명령으로 실행기만 내려받아 주행한다.

```bash
git -c advice.detachedHead=false clone --depth 1 -b berlin-3d https://github.com/pineapple3544/RouterTLN.git ~/berlin-3d &&
cd ~/berlin-3d &&
bash run.sh 5 2026
```

이미 받았다면 `cd ~/berlin-3d && bash run.sh 5 2026`으로 다시 실행한다. 전체 저장소가 있다면 `scripts/course_rviz` 폴더에서도 같은 `run.sh`를 사용할 수 있다. `plugin/`을 실행기 옆에 유지한다. 화면이 기본으로 열리므로 `--rviz` 옵션은 생략한다.

첫 인자는 장애물 수(1, 3, 5), 둘째는 시드다. 인자를 모두 생략하면 5개와 시드 2026을 사용한다. 실행마다 컨테이너의 임시 디렉터리에서 플러그인을 오프라인으로 빌드하므로 창이 뜨기까지 시간이 걸린다. 주행이 끝날 때까지 창을 열어 둔다. 현재 폴더 아래 `results/`에서 실행에 사용한 `forza_berlin.rviz`, 로그, `observations.json`과 채점 결과를 확인할 수 있다.

## 화면 조작

- 왼쪽 아래 **Views**에서 **Current View** 왼쪽 삼각형을 접고 원하는 이름을 더블클릭한다. **Berlin 3D**는 기본 시점이고 **Berlin overview**와 **Overhead**는 전체 지도, **Start corner**와 **Hairpin**은 고정된 구간 확대 화면이다. 확대 화면에서는 차량이 해당 구간을 지날 때만 보인다.
- **Move Camera**를 선택하고 왼쪽 드래그로 회전, 휠로 확대·축소, 가운데 버튼 드래그로 이동한다.
- 왼쪽 **Ego Robot (LiDAR)**에서 **Ego Scan**은 흰색 반사점, **Obstacles**는 주황색 추정 상자다. 검출하지 못한 장애물은 표시되지 않는다. **Global Waypoints**와 **Track Bounds**는 Berlin 지도의 기준 경로와 경계를 표시한다. 주행 알고리즘에는 영향을 주지 않는다.
- 차체 위치와 방향은 추정값을 따라가며 바퀴 조향각은 중립으로 표시된다. 상단 **2D Pose Estimate**는 실제로 초기 위치를 재설정하는 도구다. 충돌 후 재출발 시 공식 지침에 따라 충돌 지점에서 경로를 따라 3m 이상 뒤로 이동해 방향을 지정한다.

두 RViz 화면의 주황색 상자는 이번 랩에서 LiDAR로 감지한 장애물이다. 관측이 끊기면 마지막 추정 위치에 남고, 다시 감지하면 갱신된다. **Obstacles**로 표시를 끄고 켤 수 있다. 정적 지도와 LiDAR로 추정한 차량 위치를 이용해 결승선 통과를 판단하고, 랩이 바뀌거나 차량 재배치로 추정 위치가 크게 바뀌면 표시를 초기화한다. 직전 랩과 위치가 겹치는 상자는 새 반사점으로 다시 확인한다. 표시 기록은 RViz 안에서만 사용하며 제어기와 채점기로 전달하지 않는다.

## 데이터 연결

RViz에서 지도와 `/el/lidar_view`를 사용한다. RViz의 TF 수신 경로는 기존 실행기가 발행자 없는 `/el/display_tf` 및 `/el/display_tf_static`으로 분리한다. **Global Status: Warn**의 **No tf data**는 이 상태에서 나타날 수 있다. **Ego Robot (LiDAR)** 상태와 지도가 정상인지 확인한다. 강의 원본 설정을 직접 불러오거나 시뮬레이터 TF를 다시 연결하면 이 구성이 달라진다.

제출용 이미지는 공식 `/scan`을 그대로 사용하며 시뮬레이터와 공식 채점기의 내부 동작은 그대로다. 발표에는 주행 노드 및 시각화의 GT 토픽과 시뮬레이터 TF 사용 여부를 명시한다.
