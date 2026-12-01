"""Compare zero/on lateral knots and replay accepted nonzero proposals on frozen state."""
import argparse
import csv
import json
from pathlib import Path
import subprocess

from summarize_path_residual import measure


def historical(root, results):
    events = {}
    for key, arms in json.loads(results.read_text())["cases"].items():
        folder = root/arms["path"]["run"]
        count = arms["path"]["path_model"]["accepted_changed"]
        if not (folder/"gpu.csv.path.csv").is_file() or not (folder/"observations.json").is_file():
            events[key] = {"run":arms["path"]["run"],"count":count,"generations":None}
            continue
        obs = json.loads((folder/"observations.json").read_text())
        with (folder/"gpu.csv.path.csv").open() as stream:
            generations = [int(r["generation"]) for r in csv.DictReader(stream)
                           if r["accepted_change"]=="1" and obs["first_drive_monotonic_s"]
                           <=float(r["monotonic_s"])<obs["end_monotonic_s"]]
        if len(generations)!=arms["path"]["path_model"]["accepted_changed"]:
            raise ValueError(f"historical count mismatch for {key}")
        events[key] = {"run":arms["path"]["run"],"count":count,"generations":generations}
    return events


def trial(folder, arm, exe, weights):
    obs = json.loads((folder/"observations.json").read_text())
    settings = json.loads((folder/"settings.json").read_text())
    if settings["apply_path_delta"]!=(arm=="on") or settings["residual_checkpoint"] or not settings["path_residual_checkpoint"]:
        raise ValueError(f"incorrect arm in {folder}")
    result = measure(folder)
    artifacts = json.loads((folder/"artifacts.json").read_text())
    result["files"] = artifacts["files"]
    result["passed"] = (result["passed"] and result["longest_sampled_stationary_s"]==0)
    start, end = obs["first_drive_monotonic_s"], obs["end_monotonic_s"]
    replayed = []
    files = sorted(folder.glob("decision-*.cbor"))
    if files:
        proc = subprocess.run([str(exe),str(weights),*map(str,files)],check=True,capture_output=True,text=True)
        for event in map(json.loads,proc.stdout.splitlines()):
            if event["applied"] != (arm=="on"):
                raise ValueError("capture arm mismatch")
            if start is not None and start<=event["stamp"]<end:
                replayed.append(event)
    if start is not None:
        with (folder/"gpu.csv.path.csv").open() as stream:
            rows=[r for r in csv.DictReader(stream) if start<=float(r["monotonic_s"])<end]
        changed={int(r["generation"]) for r in rows if r["accepted_change"]=="1"}
        accepted={int(r["generation"]) for r in rows if r["accepted"]=="1"}
        events={r["generation"] for r in replayed}
        if len(events)!=len(replayed) or not events<=accepted or (arm=="on" and changed!=events) or (arm=="zero" and changed):
            raise ValueError(f"capture coverage mismatch for {folder}")
    result["replay"] = sorted(replayed,key=lambda e:e["generation"])
    if arm=="on":
        result["corrected_accepts"] = len(replayed)
        result["selected_original_rejected"] = sum(not e["selected_original_pass"] for e in replayed)
        result["no_zero_candidate_passed"] = sum(e["first_zero"]<0 for e in replayed)
    else:
        result["unchanged_accepts_with_nonzero_proposal"] = len(replayed)
        result["no_corrected_candidate_passed"] = sum(e["first_corrected"]<0 for e in replayed)
    return result, [row["boxes"] for row in obs["layouts"]]


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output",type=Path)
    ap.add_argument("roots",nargs="+",type=Path)
    ap.add_argument("--replay",type=Path,default=Path("/build/el_replay_path_reuse"))
    ap.add_argument("--model",type=Path,default=Path("models/v3/berlin-path-residual.pt"))
    ap.add_argument("--historical-runs",type=Path,default=Path("/runs"))
    args=ap.parse_args()
    old=historical(args.historical_runs,Path(__file__).with_name("path-residual-results.json"))
    runs, layouts, suites = {}, {}, {}
    for root in args.roots:
        for folder in sorted(root.iterdir()):
            if not folder.is_dir():
                continue
            parts=folder.name.split("-")
            if len(parts)<4 or parts[2] not in ("on","zero"):
                continue
            key="-".join(parts[:2])
            arm=parts[2]
            name=f"{root.name}/{folder.name}"
            if not (folder/"observations.json").exists():
                runs[name]={"completed":False,"controller_started":(folder/"settings.json").exists()}
                continue
            runs[name],layouts[name]=trial(folder,arm,args.replay,args.model)
            suites.setdefault(root.name,{}).setdefault(key,{})[arm]=name
    pairs={}
    for suite, groups in suites.items():
        for group, arms in groups.items():
            if set(arms)!={"on","zero"}:
                raise ValueError(f"incomplete {suite}/{group}")
            a,b=(layouts[arms[mode]] for mode in ("on","zero"))
            n=min(len(a),len(b))
            if a[:n]!=b[:n] or runs[arms["on"]]["files"]!=runs[arms["zero"]]["files"]:
                raise ValueError(f"layout prefix or binary/weight mismatch in {suite}/{group}")
            if group not in pairs:
                pairs[group]={"arms":arms,"matched_layouts":n,"same_length":len(a)==len(b)}
    args.output.write_text(json.dumps({"historical_changed_accepts":old,"pairs":pairs,"suites":suites,"runs":runs},indent=2)+"\n")


if __name__=="__main__":
    main()
