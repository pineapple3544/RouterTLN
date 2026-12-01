"""Compare path-only, no-residual and WSP official runs, retaining failed attempts."""
import argparse
import csv
import json
import math
from itertools import combinations
from pathlib import Path

from summarize import summarize
from summarize_wsp import one


def measure(folder):
    observation = json.loads((folder / "observations.json").read_text())
    start, end = observation["first_drive_monotonic_s"], observation["end_monotonic_s"]
    if start is None:
        result = summarize(folder)
        result["passed"] = False
        return result
    result, _ = one(folder)
    if result["stop"] != "duration":
        with (folder/"control.csv").open() as stream:
            last = None
            for last in csv.DictReader(stream):
                pass
        result["last_control_reason"] = last["reason"] if last else None
    result["passed"] = (result["stop"] == "duration" and result["consecutive"] >= 10
                        and result["collisions"]["total"] == 0 and result["teleports"] == 0
                        and result["fault"] is None)
    moving = False
    slow_s = longest_stationary_s = 0.
    for a,b in zip(observation["poses"],observation["poses"][1:]):
        dt = b[0]-a[0]
        if dt<=0:
            continue
        displacement_speed = math.hypot(b[1]-a[1],b[2]-a[2])/dt
        if not moving:
            moving = displacement_speed>.12
            continue
        slow_s = slow_s+dt if displacement_speed<.01 else 0.
        longest_stationary_s = max(slow_s,longest_stationary_s)
    result["longest_sampled_stationary_s"] = longest_stationary_s
    profile = folder / "gpu.csv.path.csv"
    if profile.exists():
        with profile.open() as stream:
            rows = [r for r in csv.DictReader(stream) if start <= float(r["monotonic_s"]) < end]
        with (folder / "gpu.csv").open() as stream:
            gpu_generations = {int(r["generation"]) for r in csv.DictReader(stream)}
        accepted = {int(r["generation"]) for r in rows if r["accepted"] == "1"}
        if accepted & gpu_generations:
            raise ValueError(f"Accepted path also launched GPU work in {folder}")
        with (folder / "control.csv.scenario.csv").open() as stream:
            tracking = sum(r["reason"] == "scenario_path_residual" for r in csv.DictReader(stream))
        result["path_model"] = dict(requests=len(rows), requests_with_inference=sum(int(r["inferences"])>0 for r in rows),
                                    inferences=sum(int(r["inferences"]) for r in rows),
                                    accepted=len(accepted), accepted_changed=sum(int(r["accepted_change"]) for r in rows),
                                    tracker_frames=tracking)
    return result


def collect(roots):
    cases, attempts, layouts = {}, {}, {}
    for root in roots:
        for folder in sorted(root.iterdir()):
            if not folder.is_dir():
                continue
            key = folder.name.split("-")
            if len(key)<3 or key[2] not in ("off","wsp","path"):
                continue
            name = "-".join(key[:3])
            source = f"{root.name}/{folder.name}"
            if not (folder / "observations.json").exists():
                attempts[source] = {"completed":False,"controller_started":(folder / "settings.json").exists()}
                continue
            result = measure(folder)
            artifacts = json.loads((folder / "artifacts.json").read_text())
            result["artifacts"] = artifacts
            result["run"] = source
            attempts[source] = result
            group = "-".join(key[:2])
            mode = key[2]
            # Use the first full-duration run for time comparisons; keep every failure in attempts.
            if mode in cases.get(group,{}) and cases[group][mode].get("stop")=="duration":
                continue
            cases.setdefault(group,{})[mode] = result
            obs = json.loads((folder / "observations.json").read_text())
            layouts[name] = [row["boxes"] for row in obs["layouts"]]
    equality = {}
    for group, modes in cases.items():
        for a,b in combinations(modes,2):
            x,y = layouts[f"{group}-{a}"],layouts[f"{group}-{b}"]
            n=min(len(x),len(y))
            equality[f"{group}-{a}-{b}"] = {"common_layouts":n,"prefix_equal":x[:n]==y[:n],"same_length":len(x)==len(y)}
    return dict(cases=cases, attempts=attempts, layout_comparisons=equality)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("roots",nargs="+",type=Path)
    args=parser.parse_args()
    args.output.write_text(json.dumps(collect(args.roots),indent=2)+"\n")
