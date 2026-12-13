# Berlin LiDAR 버전으로 업데이트

실습실의 `misys:final_demo` 이미지 중 소스 버전이 `74b2b264`, `e6e56d464` 또는 `a131254b0`이고 발표 PDF가 없는 배포본을 갱신한다. Linux x86-64 호스트에서 이전 이미지가 보이는 사용자 계정과 Docker 환경을 그대로 사용한다. 별도 강의 이미지 `misys:forza_full`은 필요 없다.

## 설치

진행 중인 주행을 마치고 아래 명령을 실행한다. 첫 줄에서 업데이트 폴더만 GitHub에서 내려받는다. 설치와 주행은 오프라인에서도 가능하다.

```bash
git -c advice.detachedHead=false clone --depth 1 -b berlin-pose-c041c9d https://github.com/pineapple3544/RouterTLN.git ~/berlin-pose-c041c9d &&
cd ~/berlin-pose-c041c9d &&
bash upgrade.sh
```

이미 [업데이트 폴더](https://github.com/pineapple3544/RouterTLN/tree/main/upgrade)를 받았다면 그 안에서 `bash upgrade.sh`만 실행한다. [GitHub 압축 파일](https://github.com/pineapple3544/RouterTLN/archive/refs/tags/berlin-pose-c041c9d.tar.gz)을 다른 PC에서 받아 옮겨도 된다. 압축을 푼 폴더에서 `SHA256SUMS`와 `upgrade.sh`를 확인한다. 설치 상태는 다음 명령으로 확인할 수 있다.

```bash
docker run --rm --network none --pull=never misys:final_demo --check
```

업데이트 도구는 설치 파일과 기존 이미지의 패키지 정보 및 실행 파일을 SHA-256으로 확인한다. 구버전은 `misys:final_demo-backup-<기존 이미지 ID 앞 12자리>`로 보존한다. 별도의 빌드에서만 이전 프로그램을 교체한다. 새 이미지가 제어기, 소스와 Git 이력, 영상, 강의 원본 파일 5개 검증을 모두 통과하면 `misys:final_demo` 태그를 새 이미지로 옮긴다. 기존 컨테이너는 그대로 유지되며 다음 주행부터 새 컨테이너를 사용한다. 재실행하면 이미 설치한 버전을 확인한다.

- 성공하면 `Verified c041c9db8...`와 `Ready`가 출력된다. 이미 설치했다면 `already has this verified release`가 출력된다.
- `Missing submission media: final_presentation.pdf`는 나중에 넣을 발표 PDF 안내다. 주행에 필요한 파일은 설치되어 있다.
- 직접 빌드하므로 전체 이미지 파일을 불러온 경우와 Docker 이미지 ID가 달라진다. 제어기 SHA-256은 `d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6`이다.
- 지원하는 버전과 다르면 설치를 중단한다. 이전 전체 이미지 파일을 사용한다면 `bash load.sh`로 가져온 뒤 이 폴더에서 `bash upgrade.sh`를 실행한다. 강의 원본 이미지가 있다면 별도 배포한 `offline` 폴더에서 `bash build.sh`로 빌드할 수도 있다.
- 백업을 보관하려면 Docker 이미지 정리 시 백업 태그도 유지한다.

## 주행

설치를 진행한 폴더에서 한 줄씩 실행한다. 2026은 예시 시드다. 실행할 때마다 네트워크를 차단한 컨테이너에서 최대 180초 또는 10랩까지 주행하고 결과를 이 폴더의 `results` 아래에 저장한다. 화면 주행은 X11 또는 XWayland와 xauth가 있는 Ubuntu 데스크톱 터미널에서 실행한다. 화면이 필요 없으면 `--rviz`를 뺀다.

```bash
bash run.sh 1 2026 --rviz
bash run.sh 3 2026 --rviz
bash run.sh 5 2026 --rviz
```

## 랩타임 출력

각 랩이 끝나면 원본 race_manager의 해당 랩 시간과 충돌 수를 표시한다. `partial`은 재배치 이후 측정한 불완전한 랩이다. 주행 종료 후에는 연속 무충돌 랩 수가 가장 많은 세션의 최단 랩 번호와 시간을 표시한다. 연속 랩 수가 같으면 최단 기록이 더 빠른 세션을 선택한다. 유효한 랩이 없으면 `Best lap · N/A`로 표시한다.

```text
Lap 1 · 11.591 s · collisions 0 (obstacle 0, wall 0)
Lap 2 · 11.060 s · collisions 0 (obstacle 0, wall 0)
Lap 3 · 11.810 s · collisions 0 (obstacle 0, wall 0)
```

## 이전 버전으로 복구

업데이트 때 출력된 백업 태그가 아래 예시와 같은 경우 다음 명령을 쓴다. 출력된 백업 태그가 다르면 그 이름을 사용한다.

```bash
docker tag misys:final_demo-backup-d0c8a8bf0d4f misys:final_demo
docker run --rm --network none --pull=never misys:final_demo --check
```

### 충돌 후 RViz에서 다시 출발하기

1. `--rviz`로 실행한다. 충돌로 차가 멈추면 RViz 위쪽의 **2D Pose Estimate**를 누른다.
2. 레이스라인을 따라 충돌 지점보다 **3m를 넘게 뒤쪽**의 빈 차로를 누르고 진행 방향으로 드래그한 뒤 놓는다. 경계 오차를 감안해 3m보다 여유를 둔다. 충돌 지점 앞으로 옮기면 새 세션이 열리지 않는다.
3. 원본 Gym 브리지가 `/initialpose`를 적용한다. 별도 노드 `manual_relocalization`은 메시지 도착만 감지하고 `/el/reset_memory`에 빈 요청을 한 번 보낸다. 제어기는 직접 위치를 받지 않고 LiDAR로 다시 위치를 추정한다. 요청 결과는 주행 폴더의 `manual-reset.log`에서 확인한다. 주행 중에는 초기화가 거절될 수 있다.
4. 장애물 배치와 180초 제한은 유지된다. 재배치 직후의 부분 랩은 점수에서 제외한다. 최종 출력은 공식 채점기가 인정한 한 세션 안에서 완주 랩 수와 최고 랩을 함께 고른다.
