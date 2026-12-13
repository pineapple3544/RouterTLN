"""Summarize full-duration trials on the unmodified Berlin simulator image."""
import argparse
import csv
import json
import re
from pathlib import Path

from summarize_zero_holdout import distinct_source_stop

# measure 함수는 KN_Yeon 담당 (Git 이력 기준)
def measure(folder):
    drive = folder / "drive"
    obs = json.loads((drive/"observations.json").read_text())
    scores = list(folder.glob("race_result*.json"))
    if len(scores) != 1:
        raise ValueError(f"expected one official result in {folder}")
    score = json.loads(scores[0].read_text())
    log = (drive/"controller.log").read_text()
    faults = re.findall(r"control_fault=(\w+)", log)
    lap_times = [lap["time"] for lap in score["laps"] if not lap["partial"]]
    start = obs["first_drive_monotonic_s"]
    end = obs["end_monotonic_s"]
    sensor = json.loads((drive/"sensor-arrivals.json").read_text())
    windows = {}
    for topic in ("scan","odom"):
        samples = [x for x in sensor[topic] if start is not None and start <= x[0]*1e-9 <= end]
        gaps = [(y[0]-x[0])*1e-6 for x,y in zip(samples,samples[1:])]
        windows[topic] = {"largest_rx_gap_ms": max(gaps,default=None),
                          "rx_gaps_over_150ms": sum(gap>150 for gap in gaps)}
    lap_events = {l["lap"]:l["monotonic_s"] for l in obs["lap_events"]}
    delay_ms = [(l["monotonic_s"]-lap_events[i])*1000 for i,l in enumerate(obs["layouts"]) if i>0 and i in lap_events]
    longest,repeats = distinct_source_stop(obs)
    with (drive/"control.csv").open() as f:
        overruns = sum(float(r["compute_ms"])>25 for r in csv.DictReader(f))
    passed = (obs["reason"]=="duration" and obs["elapsed_s"]>=180 and score["laps_completed"]>=10
              and score["collisions"]["total"]==0 and not score["teleports"] and not faults
              and longest==0 and obs["longest_slow_s"]==0)
    return dict(run=folder.name,outcome=obs["reason"],elapsed_s=obs["elapsed_s"],passed=passed,
                laps=score["laps_completed"],best_s=score["best_lap"],mean_lap_s=sum(lap_times)/len(lap_times) if lap_times else None,
                collisions=score["collisions"]["total"],teleports=score["teleports"],faults=faults,hold_frames=log.count("holding for fresh scan"),
                slow_interval_s=obs["longest_slow_s"],stationary_s=longest,repeated_odom=repeats,compute_over_25ms=overruns,
                layout_changes=len(delay_ms),max_observed_layout_delay_ms=max(delay_ms,default=None),sensors=windows)

if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    args = parser.parse_args()
    print(json.dumps([measure(f.parent.parent) for f in sorted(args.folder.glob("r*-*/drive/observations.json"))],indent=2))
