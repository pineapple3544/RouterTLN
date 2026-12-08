# RouterTLN Berlin 평가용 기준본

## [레이스 스택 사용법]

호스트에서 Docker와 NVIDIA GPU 연동을 준비하고 강의 원본 이미지 `misys:forza_full`을 로드한다. 제공한 배포 폴더에서 다음 명령을 실행한다. 빌드와 주행 모두 오프라인으로 실행할 수 있다.

```bash
docker build --network=none --pull=false -t misys:final_demo .
./run.sh 1 1001
./run.sh 3 1001
./run.sh 5 1001 --rviz
```

첫 번째 인자는 장애물 수, 두 번째는 평가자가 정한 시드다. 세 조건에서 차량 설정은 동일하다. 마지막 옵션은 X11 또는 WSLg 화면에 RViz2를 띄운다. ROS 환경 설정, 원본 race_manager, Gym 브리지, 제어기 및 선택한 뷰어를 실행기가 시작한다. 첫 10랩 또는 주행 시작 후 180초 중 먼저 도달한 시점에서 종료한다. 저속은 기록하며 계속 주행한다. 각 실행의 공식 `race_result*.json`과 제어 로그는 호스트 현재 폴더의 `results/` 아래에 저장된다. 소스 빌드나 호스트 ROS 설치는 필요하지 않다.

호스트 저장 공간이 부족하면 아래 명령으로 같은 기준본을 원본 이미지에서 직접 실행할 수 있다. 이 방식은 주행 시작 전에 오프라인 설치 파일을 읽고 런타임을 메모리 파일시스템(최대 7 GiB)에 준비한다. 주행 기록은 같은 위치에 남는다.

```bash
DEMO_FROM_INSTALLER=1 ./run.sh 5 1001 --rviz
```

이미 설치된 컨테이너 안에서는 `/home/misys/run_demo.sh 5 1001`을 실행한다. 원본 컨테이너에 재설치하려면 호스트에서 다음을 실행한다. 설치 파일 한 개에 기준 실행 파일, 런타임, 모델, 지도, 소스와 Git 이력이 모두 들어 있다.

```bash
docker create --name routertln-install --entrypoint sleep misys:forza_full infinity
docker start routertln-install
docker cp install_final_demo.sh routertln-install:/tmp/install_final_demo.sh
docker exec -u root routertln-install bash /tmp/install_final_demo.sh
docker exec -u root routertln-install rm /tmp/install_final_demo.sh
docker commit --change 'ENTRYPOINT ["/home/misys/run_demo.sh"]' --change 'CMD ["1","2026"]' routertln-install misys:final_demo
docker stop routertln-install
docker rm routertln-install
```

## [변경 사항들]

기준 커밋은 `b21818402831701f4427c1067ca11a85e1df8219`이다. `/home/misys/RouterTLN`에 Git 저장소와 모델·지도를, `/build/el_controller`에 평가한 Linux x86-64 CUDA 실행 파일을 설치한다. `/opt/libtorch/lib`는 LibTorch 2.9.1+cu128 런타임이다. 원본에 Berlin 지도가 없으면 제공된 Berlin 지도 디렉터리를 연결한다. F1TENTH Gym 및 race_manager 코드는 강의 이미지의 것을 사용한다. 제어는 LiDAR 입력을 사용하며 GT 위치·장애물 토픽은 외부 관측과 채점에만 사용한다. 주행 중 시드나 장애물 수에 따라 속도·가중치를 변경하지 않는다.

## [내부 조사가 요구되는 파일들]

`src/node.cpp`의 ROS 제어와 센서 보호, `src/scenario_driver.cpp`의 경로 재사용·속도 결정, `src/scenario_plan.cu`의 경로 후보 평가, `include/el/bend_passage.hpp`의 연속 장애물 출구 검사, `include/el/scan_localizer.hpp`의 위치 추정을 검토한다. 작성자별 실제 변경 기록은 `/home/misys/git_commit_history.txt` 및 `git -C /home/misys/RouterTLN log --stat`으로 확인한다.

## [자체 평가 결과]

기준본의 기존 180초 검증에서는 30회 중 28회가 무정지·무충돌 10랩 이상을 달성했다. 전체 평균 14.369초는 완주 28회의 첫 10랩씩, 총 280랩 기준이다. 10랩 평가 창 안에서 기록한 장애물 1·3·5개별 최고 랩은 각각 11.401초, 12.430초, 13.010초다. 이 수치는 저장된 주행 기록에서 집계했다. 과제 제출용 영상 기반 6개 수치는 팀이 최종 선택한 영상과 대조해 기입한다. 영상과 발표 PDF는 이 실행 패키지에 포함되지 않는다.
