"""Summarize all completed clock-repair trials, grouped by the actual controller hash."""
import csv
import hashlib
import json
import re
from pathlib import Path

from summarize_zero_holdout import distinct_source_stop


def summarize(case):
    drive = case / "drive"
    obs = json.loads((drive / "observations.json").read_text())
    scorefile, = case.glob("race_result*.json")
    score = json.loads(scorefile.read_text())
    artifacts = json.loads((drive / "artifacts.json").read_text())
    binary = artifacts["files"]["/build/el_controller"]
    log = (drive / "controller.log").read_text()
    stationary, duplicates = distinct_source_stop(obs)
    faults = re.findall(r"control_fault=(\w+)", log)
    start, end = obs["first_drive_monotonic_s"], obs["end_monotonic_s"]
    sensors = json.loads((drive / "sensor-arrivals.json").read_text())
    gaps = {}
    for topic in ("scan", "odom"):
        stamps = [row[0] for row in sensors[topic] if start is not None and start <= row[0]*1e-9 <= end]
        intervals = [(y-x)*1e-6 for x,y in zip(stamps, stamps[1:])]
        wall = [row[1] for row in sensors[topic] if start is not None and start <= row[0]*1e-9 <= end]
        gaps[topic] = {"max_ms": max(intervals, default=None), "over_150ms": sum(dt>150 for dt in intervals),
                       "wall_backsteps_over_100ms":sum(y<x-1e8 for x,y in zip(wall,wall[1:]))}
    with (drive / "control.csv").open() as stream:
        over25 = sum(float(row["compute_ms"])>25 for row in csv.DictReader(stream))
    laps = [lap["time"] for lap in score["laps"] if not lap["partial"]]
    passed = (obs["reason"]=="duration" and obs["elapsed_s"]>=180 and score["laps_completed"]>=10
              and score["collisions"]["total"]==0 and not score["teleports"] and not faults
              and stationary==0 and obs["longest_slow_s"]==0)
    return dict(case=str(case.parent.name+"/"+case.name), seed=score["seed"], binary=binary, passed=passed,
                outcome=obs["reason"], elapsed_s=obs["elapsed_s"], laps=score["laps_completed"],
                best_lap_s=score["best_lap"], mean_lap_s=sum(laps)/len(laps) if laps else None,
                collisions=score["collisions"]["total"], teleports=score["teleports"], faults=faults,
                rejected_frames=re.findall(r"scan localizer rejected frame: (\w+) dt=([\d.]+)",log),
                zero_command_holds=log.count("holding for fresh scan"),
                slow_s=obs["longest_slow_s"], stationary_s=stationary, repeated_odom=duplicates,
                sensor_rx=gaps, compute_over_25ms=over25)


def clocks(file):
    lines=file.read_text().splitlines()
    frequency=int(lines[0])
    readings=[list(map(int,line.split())) for line in lines[1:]]
    first,last=readings[0],readings[-1]
    return dict(samples=len(readings), host_s=(last[0]-first[0])/frequency,
                guest_mono_s=(last[2]-first[2])/1e9, guest_raw_s=(last[4]-first[4])/1e9,
                wall_backsteps_s=[(b[3]-a[3])/1e9 for a,b in zip(readings,readings[1:]) if b[3]<a[3]-1e8])


if __name__ == "__main__":
    dest = Path(__file__).resolve().parent
    root = dest.parents[1]/"runs/official-20261126/pristine-berlin"
    final_binary=hashlib.sha256((root/"final-restored-clock/el_controller").read_bytes()).hexdigest()
    groups={"before_clock_repair":[], "startup_only_after_clock_repair":[], "extra_retry_after_clock_repair":[]}
    for phase in ("armed-original-clock","armed-restored-clock","final-restored-clock","startup-only-restored-clock"):
        for f in sorted((root/phase).glob("r*/drive/observations.json")):
            row=summarize(f.parents[1])
            key="before_clock_repair" if phase=="armed-original-clock" else (
                "extra_retry_after_clock_repair" if row["binary"]==final_binary else "startup_only_after_clock_repair")
            groups[key].append(row)
    for seed in (293540448,901628773):
        for group in groups.values():
            assert sum(row["seed"]==seed for row in group)==3
    paired={name:clocks(root/"clock-check"/name) for name in ("paired.txt","paired-restored.txt","paired-single-source.txt")}
    (dest/"clock-repair-results.json").write_text(json.dumps({"windows_wsl":paired,"groups":groups},indent=2)+"\n")
