"""Replay recorded reuse decisions and summarize paired official ROS trials."""
import argparse
import csv
import json
import subprocess
from pathlib import Path

from summarize_path_residual import measure


def replay(root, binary, model):
    historical = json.loads(Path(__file__).with_name("path-delta-results.json").read_text())
    rows = []
    for name, run in historical["runs"].items():
        events = run.get("replay", [])
        if not events:
            continue
        files = [root / name / f"decision-{event['generation']}.cbor" for event in events]
        proc = subprocess.run([str(binary), str(model), *map(str, files)], check=True,
                              capture_output=True, text=True)
        for expected, line in zip(events, proc.stdout.splitlines(), strict=True):
            row = json.loads(line)
            for key in ("generation", "first_zero", "first_corrected"):
                if row[key] != expected[key]:
                    raise ValueError(f"recorded decision mismatch in {name}: {key}")
            if row["first_zero"] >= 0:
                assert row["original_first_rank"] == row["first_zero"] and row["original_first_inferences"] == 0
                assert row["geometry_rank"] == row["first_zero"]
            elif row["first_corrected"] >= 0:
                if row["original_first_rank"] != row["first_corrected"] or not row["original_first_repaired"]:
                    raise ValueError(f"lost a previously verified repair in {name}")
            rows.append(dict(run=name, **row))
    return rows


def trials(root):
    runs, layouts, hashes = {}, {}, {}
    for folder in sorted(root.iterdir()):
        if not (folder / "observations.json").exists():
            continue
        settings = json.loads((folder / "settings.json").read_text())
        obs = json.loads((folder / "observations.json").read_text())
        hashes[folder.name] = json.loads((folder / "artifacts.json").read_text())["files"]
        layouts[folder.name] = [r["boxes"] for r in obs["layouts"]]
        result = measure(folder)
        result["passed"] = (result["passed"] and result.get("longest_sampled_stationary_s") == 0
                            and result["compute_over25"] == 0)
        t0, t1 = obs["first_drive_monotonic_s"], obs["end_monotonic_s"]
        if settings["max_speed"] != 3.5 or settings["deadline_ms"] != 25 or settings["residual_checkpoint"]:
            raise ValueError(f"unexpected controller settings in {folder}")
        result["mode"] = settings["path_reuse_mode"] if settings["apply_path_delta"] else "zero"
        if t0 is not None:
            with (folder / "gpu.csv.path.csv").open() as stream:
                rows = [r for r in csv.DictReader(stream) if t0 <= float(r["monotonic_s"]) < t1]
            result["reuse"] = dict(
                raw=sum(int(r["accepted"]) - int(r["accepted_change"]) for r in rows),
                repaired=sum(int(r["accepted_change"]) for r in rows),
                repairs_tested=sum(int(r["repair_checks"]) for r in rows),
                eligible_requests=sum(int(r["raw_checks"]) > 0 for r in rows),
                empty_cache_requests=sum(int(r["cache_size"]) == 0 for r in rows),
                unmatched_cache_requests=sum(int(r["cache_size"]) > 0 and int(r["raw_checks"]) == 0 for r in rows)
                                       if result["mode"] != "zero" else None,
                all_failed_requests=sum(int(r["raw_checks"]) > 0 and r["accepted"] == "0" for r in rows)
                                    if result["mode"] != "zero" else None,
                budget_expired=sum(int(r["budget_expired"]) for r in rows),
            )
            with (folder / "gpu.csv").open() as stream:
                gpu = [r for r in csv.DictReader(stream) if t0 <= float(r["monotonic_s"]) < t1]
            result["optional_kernel_ms_per_s"] = sum(float(r["kernel_ms"]) for r in gpu
                                                      if r["optional"] == "1") / (t1-t0)
        result["settings"] = settings
        runs[folder.name] = result
    if len({tuple(sorted(v.items())) for v in hashes.values()}) > 1:
        raise ValueError("controller or checkpoint differs between trials")
    matched = {}
    groups = {}
    for name in runs:
        group = "-".join(name.split("-")[:2])
        groups.setdefault(group, []).append(name)
    for group, names in groups.items():
        pairs = {}
        for i, name in enumerate(names):
            for other in names[i+1:]:
                n = min(len(layouts[name]), len(layouts[other]))
                if layouts[name][:n] != layouts[other][:n]:
                    raise ValueError(f"layout prefix differs in {name} and {other}")
                pairs[f"{name}/{other}"] = n
        matched[group] = pairs
    return {"runs": runs, "matched_layout_prefix": matched, "artifacts": hashes}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("replay", "trials"))
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--model", type=Path, default=Path("models/v3/berlin-path-residual.pt"))
    parser.add_argument("--binary", type=Path, default=Path("/build/el_replay_path_reuse"))
    args = parser.parse_args()
    data = replay(args.root, args.binary, args.model) if args.kind == "replay" else trials(args.root)
    args.output.write_text(json.dumps(data, indent=2) + "\n")
