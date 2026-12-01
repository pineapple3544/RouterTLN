"""Summarize the preregistered unseen Berlin runs; require a verdict for every seed."""
import json
from pathlib import Path
from statistics import mean

from pristine_panel import root

here=Path(__file__).resolve().parent
manifest=json.loads((here/"registration-holdout-seeds.json").read_text())
rows=[]
for case in manifest["cases"]:
    folder=root/"registration-holdout-30"/f"r1-{case['seed']}-{case['obstacles']}"
    run=json.loads((folder/"verdict.json").read_text())
    if (run["seed"],run["obstacles"],run["binary"])!=(case["seed"],case["obstacles"],manifest["controller_sha256"]):
        raise ValueError(f"run differs from manifest: {folder}")
    rows.append(run)
if len({x["seed"] for x in rows})!=30:
    raise ValueError("expected 30 distinct seeds")

def metrics(group):
    passed=[x for x in group if x["passed"]]
    safe=[x for x in group if x["outcome"]=="duration" and x["elapsed_s"]>=180 and
          x["collisions"]==0 and not x["teleports"] and not x["faults"] and x["slow_s"]==0 and x["stationary_s"]==0]
    return {"runs":len(group),"passed":len(passed),"safe_180s":len(safe),"collisions":sum(x["collisions"] for x in group),
            "best_lap_s_mean_among_passes":mean(x["best_lap_s"] for x in passed) if passed else None,
            "passed_laps":[x["laps"] for x in passed]}
groups={str(n):metrics([x for x in rows if x["obstacles"]==n]) for n in (1,3,5)}
results={"overall":metrics(rows),"by_obstacle_count":groups,"runs":rows}
(here/"registration-holdout-results.json").write_text(json.dumps(results,indent=2)+"\n")
lines=["# Berlin 미사용 시드 30회 주행", "",
       "장애물 1·3·5개에서 각 10개 시드를 실행 전에 추첨했다. 원본 도커와 공식 race_manager로 매 랩 배치를 갱신했다. 각 실행은 새 컨테이너에서 시작했다. 출발 후 180초 동안 충돌·정지·텔레포트·제어 오류 없이 10랩 이상을 달성하면 통과다. 시드당 최초 주행 한 번을 집계했다. 외부 오도메트리에서 출발 후 속도 0.12 m/s 이하 구간이 연속 관측되면 엄격한 무정지 판정에서 제외했다.", "",
       "장애물 수는 공식 실행 설정값이다. 공식 생성기는 간격 조건에 따라 한 랩에 더 적게 배치할 수 있다. 시드 39738739에서 첫 배치가 4/5여서 최초 준비 단계가 만료됐다. 이때는 제어기를 시작하기 전이었다. 외부 평가기의 준비 조건을 수정하고 같은 시드로 출발했으며, 수정 전 준비 로그도 보관했다. 실제 주행을 시작한 시드는 재시도하지 않았다. 각 랩에서 관측한 장애물 수는 결과 JSON의 `actual_counts`에 있다.", "",
       "|장애물|실행|180초 무정지·무충돌|10랩 포함 통과|통과율|","|---:|---:|---:|---:|---:|"]
for label,m in [*groups.items(),("전체",results["overall"])]:
    lines.append(f"|{label}|{m['runs']}|{m['safe_180s']}|{m['passed']}|{100*m['passed']/m['runs']:.1f}%|")
lines+=["","## 실행별 기록","","최고 랩은 공식 채점기가 기록한 완주 랩 중 최솟값이다. 실패 주행도 끝까지 집계에 포함했다.","",
        "|시드|장애물|통과|완주 랩|경과 시간(초)|최고 랩(초)|충돌|종료 사유 / 마지막 제어 판정|","|---:|---:|---|---:|---:|---:|---:|---|"]
for x in rows:
    best=f"{x['best_lap_s']:.3f}" if x["best_lap_s"] is not None else "—"
    reason=x["outcome"] if x["passed"] else " / ".join(filter(None,[x["outcome"], *x["faults"], x["last_control_reason"]]))
    if x["outcome"] == "duration" and x["slow_s"] > 0:
        reason += f" (속도 0.12 m/s 이하 {x['slow_s']:.3f}초)"
    lines.append(f"|{x['seed']}|{x['obstacles']}|{'통과' if x['passed'] else '실패'}|{x['laps']}|{x['elapsed_s']:.2f}|{best}|{x['collisions']}|{reason}|")
lines+=["","[사전 추첨 시드](registration-holdout-seeds.json) · [실행별 판정](registration-holdout-results.json) · [평가 실행기](registration_holdout.py)"]
(here/"registration-holdout.md").write_text("\n".join(lines)+"\n")
print(results["overall"], groups)
