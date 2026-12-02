# Berlin 잔차 없는 하이브리드 추종기

같은 9개 시드의 엄격 통과가 8/9에서 9/9로 바뀌었다. 양쪽 모두 통과한 8개 시드에서 최고 랩의 평균은 15.340초에서 14.836초, 첫 완주 랩을 포함한 시드별 평균 랩의 평균은 16.050초에서 15.675초로 바뀌었다. 총 랩은 87랩에서 100랩이었다.

## 제어 변경

RaceTLN과 기하 추종기의 조향이 일치하고 양쪽 속도 계획에 여유가 있을 때, 실제 속도를 기준으로 한 계획 주기만큼 가속할 수 있다. 장애물이 없는 구간에서만 LiDAR가 확인한 폭과 거리, 추종 오차와 슬립을 보고 코너 속도 여유를 사용한다. 조향 지연을 반영해 예측한 차축 위치에서 경로 위의 연속적인 목표점을 계산한다.

회피 시에는 장애물 양쪽의 지도 벽을 면적으로 검색한다. 추종 후보를 시간에 따라 전개하면서 두 미래 자세에서 제동할 공간도 검사한다. 낮은 속도로 다시 전개하는 경우에도 독립 제동 보호기가 최종 명령을 확인한다. 보통 속도 후보가 전부 거부되면 두 제동 검사와 추가 0.30초 유지 검사를 모두 통과한 저속 후보만 사용한다.

시드 1691928154의 실패 전 같은 라이다 스냅샷에서 장애물 왼쪽 여유가 기존 단면 측정으로는 1.73m, 벽 끝까지 검사하면 0.63m였다. 이 스냅샷을 쓴 경로 탐색에서 통과 방향이 왼쪽에서 오른쪽으로 바뀌었다. 저장한 외부 장애물 좌표는 주행 후 배치 대조에만 사용했다.

## 검증 조건

기준은 커밋 `5ca4229`의 tracker 설정이다. 기존 회귀 시드 3개, 이번에 뽑은 개발 배치 3개, 최종 확인용으로 별도 추첨한 배치 3개를 비교했다. 각각 장애물 1·3·5개를 한 번씩 포함한다. 회귀 시드의 기준 기록은 직전 비교에서 가져왔고 다른 6개는 기준 실행 파일로 새로 측정했다. 각 설정·시드의 첫 실행을 집계했다. 각 쌍이 공통으로 진입한 랩의 배치가 같았는지 외부 관측 기록으로 대조했다.

기본 race_manager와 원본 시뮬레이터가 매 랩 장애물을 재배치했다. 상한 4.6 m/s, 센서 보호 150ms, 연산 기준 25ms를 적용했다. 통과하려면 180초 동안 10랩 이상, 공식 충돌·텔레포트·제어 오류 0건, 출발 후 0.12 m/s 이하 구간과 위치 정지 구간이 모두 0초여야 한다. 정지로 조기 종료한 기준 주행은 실패로 집계했다.

|용도|장애물|시드|기존 판정 · 랩 · 최고 랩(초)|수정 후 판정 · 랩 · 최고 랩(초)|
|---|---:|---:|---|---|
|기존 회귀|5|178876957|통과 · 10랩 · 16.070|통과 · 10랩 · 16.070|
|기존 회귀|3|1796309020|통과 · 11랩 · 15.500|통과 · 11랩 · 15.130|
|기존 회귀|1|249728287|통과 · 11랩 · 14.760|통과 · 12랩 · 14.360|
|신규 개발|1|1629595354|통과 · 11랩 · 15.030|통과 · 12랩 · 13.960|
|신규 개발|3|1691928154|실패 · 2랩 · 16.319|통과 · 11랩 · 15.132|
|신규 개발|5|1914450196|통과 · 10랩 · 16.181|통과 · 11랩 · 15.399|
|별도 확인|1|291113460|통과 · 11랩 · 14.491|통과 · 12랩 · 14.060|
|별도 확인|3|1074726691|통과 · 11랩 · 15.150|통과 · 11랩 · 14.600|
|별도 확인|5|1009851648|통과 · 10랩 · 15.540|통과 · 10랩 · 15.110|

최종 설정의 충돌은 총 0건, 제어 연산 25ms 초과는 0회였다. 잔차 추론은 0회였다. CTest 20개가 통과했다. 중간 후보에서는 약 160ms의 실제 스캔 공백으로 보호 정지가 한 번 발생했으며 해당 실행은 실패로 보존했다.

공식 실행 스크립트에서는 `--control-profile tracker --max-speed 4.6`을 사용한다. ROS에서 직접 실행할 때는 `mode:=scenario`, `scenario_hybrid_control:=true`, `scenario_verify_track_join:=true`, `max_speed:=4.6`을 지정한다. 잔차 체크포인트는 비워 둔다. 저장소의 사전 등록 목록 밖에 있는 시드는 `pristine_panel.trial(1, seed, count, True, 4.6, "tracker")`로 동일 평가를 실행할 수 있다. 실행 전 해당 패널 디렉터리에 검사할 `el_controller`를 복사한다.

[시드별 판정·실행 파일 해시·중간 후보 결과](tracker-envelope-results.json)

## 9개 시드를 같은 순서로 실행하기

README의 빌드를 마친 뒤 호스트에서 다음을 실행한다. 평가 대상 제어기를 패널 폴더에 한 번 복사하고 각 시드마다 새 시뮬레이터를 띄운다. 아래 순서는 최종 후보의 주행 순서다.

```bash
python3 - <<'PY'
from pathlib import Path
import json
import subprocess
import sys

sys.path.insert(0, "experiments/berlin-official")
import pristine_panel as panel
from summarize_clock_repair import summarize

seeds = [178876957, 1691928154, 1796309020, 249728287, 1629595354,
         1914450196, 291113460, 1074726691, 1009851648]
report = json.loads(Path("experiments/berlin-official/tracker-envelope-results.json").read_text())
counts = {row["seed"]: row["obstacles"] for row in report["pairs"]}
panel.root = panel.root / "tracker-nine-repeat"
panel.root.mkdir(parents=True, exist_ok=False)
subprocess.run(["docker", "cp", "router-v3-official-1126:/build/el_controller",
                str(panel.root / "el_controller")], check=True)
for seed in seeds:
    count = counts[seed]
    panel.trial(1, seed, count, True, 4.6, "tracker")
    case = panel.root / f"r1-{seed}-{count}"
    verdict = summarize(case)
    (case / "verdict.json").write_text(json.dumps(verdict, indent=2) + "\n")
    print(seed, count, verdict["passed"], verdict["laps"], verdict["best_lap_s"], flush=True)
PY
```
