"""Align scorer, spawner and observer timestamps by lap in the Berlin experiments."""
import argparse
import json
import re
from pathlib import Path
from statistics import median

from summarize_path_residual import measure


def log_laps(path, node):
    pattern = re.compile(r"\[([\d.]+)\] \[" + node + r"\]: lap (\d+) ")
    return {int(m[2]): float(m[1]) for line in path.read_text().splitlines()
            if (m := pattern.search(line))}


def trial(folder):
    obs = json.loads((folder/"observations.json").read_text())
    score_t = log_laps(folder/"scorer.log", "scorer")
    spawn_t = log_laps(folder/"spawner.log", "obstacle_spawner")
    laps = {row["lap"]: row["t"] for row in obs["lap_events"]}
    trace = {}
    active, longest, blocks = {}, {}, []
    tf = folder/"spawner-trace.jsonl"
    if tf.exists():
        for line in tf.read_text().splitlines():
            event, edge, lap, wall, mono, cpu = json.loads(line)
            key = (event,lap)
            if edge == "start":
                active[key] = (wall,mono,cpu)
            elif key in active:
                a,b,c = active.pop(key)
                span = {"method":event, "lap":lap, "start":a, "end":wall,
                        "wall_ms":1000*(mono-b), "cpu_ms":1000*(cpu-c)}
                if span["wall_ms"] > longest.get(event,{}).get("wall_ms",-1):
                    longest[event] = span
                if span["wall_ms"] > 150:
                    blocks.append(span)
            if event != "republish":
                trace[event, edge, lap] = wall, mono, cpu
    data = []
    for i, layout in enumerate(obs["layouts"]):
        if i == 0:
            continue
        row = {"lap": i, "score_log_s": score_t[i], "spawn_log_s": spawn_t[i],
               "lap_observer_ms": 1000*(laps[i]-score_t[i]),
               "score_to_spawn_log_ms": 1000*(spawn_t[i]-score_t[i]),
               "score_to_layout_observer_ms": 1000*(layout["t"]-score_t[i])}
        if "source" in layout:
            row["score_to_layout_stamp_ms"] = 1000*(layout["source"]-score_t[i])
            row["layout_delivery_ms"] = 1000*(layout["t"]-layout["source"])
        if ("lap_callback","start",i) in trace:
            start = trace["lap_callback","start",i]
            row["score_to_callback_ms"] = 1000*(start[0]-score_t[i])
            row["callback_to_layout_stamp_ms"] = 1000*(layout["source"]-start[0])
            for event in ("pick", "place", "lap_callback"):
                a, b = trace[event,"start",i], trace[event,"end",i]
                row[event+"_wall_ms"] = 1000*(b[1]-a[1])
                row[event+"_cpu_ms"] = 1000*(b[2]-a[2])
        data.append(row)
    end = obs["poses"][-1][0] if obs["poses"] else max(laps.values(), default=0)
    seen = {r["lap"] for r in data}
    missing = {i:1000*(end-t) for i,t in score_t.items() if i>0 and i not in seen}
    score = measure(folder) if data else {}
    driving = {k: score[k] for k in ("consecutive", "best_s", "collisions", "teleports",
               "compute_over25", "longest_sampled_stationary_s", "fault") if k in score}
    return {"driving": driving, "trace_longest_calls":longest, "trace_blocks":blocks, "unobserved_laps_at_end_ms":missing, "window_s":obs.get("latency_window"), "outcome":obs["reason"], "seconds":obs["elapsed_s"],
            "laps_completed":max(laps, default=0), "timing":data}


def report(previous, current):
    cases = ["293540448-5","901628773-3"]
    results = {}
    for case in cases:
        for root, name in ((previous,"previous"),(current,"new")):
            for folder in sorted(root.glob("*/"+case)):
                if (folder/"observations.json").exists():
                    row = trial(folder)
                    reference = json.loads((previous/"baseline"/case/"observations.json").read_text())["layouts"]
                    actual = json.loads((folder/"observations.json").read_text())["layouts"]
                    if [r["boxes"] for r in actual] != [r["boxes"] for r in reference[:len(actual)]]:
                        raise ValueError(f"layout sequence mismatch in {folder}")
                    results[f"{name}/{folder.parent.name}/{case}"] = row
    summary = {}
    for case in cases:
        for phase in ("previous","new","new_180s","new_55s"):
            origin = "previous" if phase=="previous" else "new"
            batch = [v for key,v in results.items() if key.startswith(origin+"/") and key.endswith("/"+case)
                     and (phase!="new_180s" or v["window_s"] is None)
                     and (phase!="new_55s" or v["window_s"]==55)]
            all_laps = [row for run in batch for row in run["timing"]]
            if all_laps:
                summary[phase+"/"+case] = {"runs":len(batch), "runs_with_lap_change":sum(bool(v["timing"]) for v in batch),
                    "no_start":sum(v["outcome"]=="no_start" for v in batch), "lap_changes":len(all_laps),
                    "late_runs":sum(any(r["score_to_spawn_log_ms"]>150 for r in v["timing"]) or
                                    any(ms>150 for ms in v["unobserved_laps_at_end_ms"].values()) for v in batch),
                    "overdue_unobserved":sum(ms>150 for v in batch for ms in v["unobserved_laps_at_end_ms"].values()),
                    "late_laps":sum(r["score_to_spawn_log_ms"]>150 for r in all_laps),
                    "median_ms":median(r["score_to_spawn_log_ms"] for r in all_laps),
                    "max_ms":max(r["score_to_spawn_log_ms"] for r in all_laps)}
    clocks = current / "clock-start.jsonl"
    return {"summary": summary, "runs": results,
            "clock_measurements": [json.loads(line) for line in clocks.read_text().splitlines()] if clocks.exists() else []}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("previous", "current", "output"):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(report(args.previous, args.current), indent=2)+"\n")
