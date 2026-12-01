"""Collect official scores and replay identical scans with both localization modes."""
import argparse
import csv
from collections import Counter
import json
from pathlib import Path
import subprocess
import re

from summarize_clock_repair import summarize


def replay(folder, verified, container):
    project=Path(__file__).resolve().parents[2]
    trace=folder/"control.csv.registration.bin"
    label="verified" if verified else "original"
    output=folder/f"replay-{label}.csv"
    command=["docker","exec","-w","/workspace",container,"/build/el_replay_registration",
             "maps/berlin/berlin.yaml","maps/berlin/global_waypoints.json",str(trace.resolve().relative_to(project))]
    if verified:
        command.append("--verify-motion")
    with output.open("w") as stream:
        subprocess.run(command,check=True,stdout=stream)
    with output.open() as stream:
        return list(csv.DictReader(stream))


def compare(folder, container):
    result=summarize(folder)
    drive=folder/"drive"
    a,b=(replay(drive,verified,container) for verified in (False,True))
    if len(a)!=len(b) or any(x["stamp"]!=y["stamp"] for x,y in zip(a,b)):
        raise ValueError(f"replay timestamps differ in {folder}")
    result["replay_frames"]=len(a)
    result["replay_rejections"]={tag:dict(Counter(x["reason"] for x in rows if x["reason"] not in ("ok","skipped_stamp")))
                                 for tag,rows in (("original",a),("verified",b))}
    fault=re.search(r"fault_stamp=([\d.]+)",(drive/"controller.log").read_text())
    if fault and a:
        rejected=[i for i,x in enumerate(a) if x["reason"]!="ok"]
        if rejected:
            i=min(rejected,key=lambda j:abs(float(a[j]["stamp"])-float(fault[1])))
            result["original_rejection_nearest_fault"]={"original":a[i],"verified":b[i],
                        "seconds_before_fault_log":float(fault[1])-float(a[i]["stamp"])}
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline",type=Path)
    parser.add_argument("candidate",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--container",default="router-v3-official-1126")
    args=parser.parse_args()
    groups={tag:[compare(f.parents[1],args.container) for f in sorted(root.glob("r*/drive/observations.json"))]
            for tag,root in (("instrumented_baseline",args.baseline),("candidate",args.candidate))}
    if len(groups["candidate"])!=6 or len({r["binary"] for r in groups["candidate"]})!=1:
        raise ValueError("expected six runs using the same candidate binary")
    args.output.write_text(json.dumps(groups,indent=2)+"\n")
