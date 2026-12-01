"""Evaluate a fixed controller on the preregistered unseen Berlin layouts."""
import hashlib
import json
import os
import sys
from pathlib import Path

import pristine_panel as panel
from summarize_clock_repair import summarize

base = Path(__file__).resolve().parent
manifest = json.loads((base / "registration-holdout-seeds.json").read_text())
source = panel.root / "registration-v4" / "el_controller"
panel.root = panel.root / "registration-holdout-30"
panel.root.mkdir(exist_ok=True)
binary = panel.root / "el_controller"
if not binary.exists():
    os.link(source,binary)
if hashlib.sha256(binary.read_bytes()).hexdigest() != manifest["controller_sha256"]:
    raise ValueError("controller hash differs from preregistration")
for order,case in enumerate(manifest["cases"],1):
    seed,count = case["seed"],case["obstacles"]
    dest = panel.root / f"r1-{seed}-{count}"
    if not dest.exists():
        panel.trial(1,seed,count,True)
    row=summarize(dest)
    if row["binary"]!=manifest["controller_sha256"] or row["seed"]!=seed:
        raise ValueError(f"unexpected artifacts for {seed}")
    obs=json.loads((dest/"drive/observations.json").read_text())
    row["obstacles"]=count
    row["actual_counts"]=[len(x["boxes"]) for x in obs["layouts"]]
    row["last_control_reason"]=None
    if not row["passed"]:
        import csv
        with (dest/"drive/control.csv").open() as f:
            for tick in csv.DictReader(f):
                row["last_control_reason"]=tick["reason"]
    result=dest/"verdict.json"
    result.write_text(json.dumps(row,indent=2)+"\n")
    print(order,count,seed,row["passed"],row["laps"],row["outcome"],row["faults"],row["last_control_reason"],flush=True)
