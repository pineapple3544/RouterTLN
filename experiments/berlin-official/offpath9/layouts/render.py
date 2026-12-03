"""Render the failed lap from archived observer traces, or redraw the committed extracts."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import numpy as np
from PIL import Image
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
CASES = [(804599659, 5, "baseline"), (1685762365, 9, "lidar_noise"), (228855975, 6, "lidar_noise")]
GROUPS = {"baseline": "repair-final-clean", "lidar_noise": "repair-verified-noise"}


def extract(seed, lap, condition, runs):
    paths = {}
    layouts = []
    for role, mode in (("failed", condition), ("completed", next(k for k in GROUPS if k != condition))):
        file, = (runs / GROUPS[mode]).glob(f"r*-{seed}-5/drive/observations.json")
        obs = json.loads(file.read_text())
        times = {e["lap"]: e["t"] for e in obs["lap_events"]}
        start = times[lap-1]
        end = times.get(lap, obs["poses"][-1][0])
        layout = max((r for r in obs["layouts"] if r["t"] <= end-.15), key=lambda r:r["t"])
        layouts.append(layout["boxes"])
        points = [(x,y) for t,x,y in obs["poses"] if start<=t<end]
        track = [points[0]]
        for pt in points[1:]:
            if math.dist(pt,track[-1]) >= .035:
                track.append(pt)
        track.append(points[-1])
        paths[role] = [[round(x,4),round(y,4)] for x,y in track]
    assert layouts[0] == layouts[1]
    return dict(seed=seed,lap=lap,condition=condition,requested_obstacles=5,
                boxes_xy_qz_qw=layouts[0],paths=paths)


def render(data):
    m = ROOT/"maps/berlin"
    cfg = yaml.safe_load((m/"berlin.yaml").read_text())
    img = np.asarray(Image.open(m/cfg["image"]).convert("L"))
    ox,oy,_ = cfg["origin"]
    res = cfg["resolution"]
    extent = (ox,ox+img.shape[1]*res,oy,oy+img.shape[0]*res)
    ypix,xpix=np.where(img>220)
    bounds=(ox+min(xpix)*res-.35,ox+max(xpix)*res+.35,
            oy+(img.shape[0]-max(ypix))*res-.35,oy+(img.shape[0]-min(ypix))*res+.35)
    failed=np.asarray(data["paths"]["failed"])
    other=np.asarray(data["paths"]["completed"])
    stop=failed[-1]
    # Both views share the same map frame. The overview displays the entire failed lap up to the stop.
    window=(stop[0]-2.5,stop[0]+2.5,stop[1]-2.7,stop[1]+2.3)
    fig,axes=plt.subplots(1,2,figsize=(9.4,5.2),gridspec_kw={"width_ratios":[.95,1.25]})
    fig.subplots_adjust(bottom=.15,top=.84,left=.04,right=.985,wspace=.12)
    name="Base scan" if data["condition"]=="baseline" else "Perturbed scan"
    fig.suptitle(f"{name}  |  Seed {data['seed']}  |  Lap {data['lap']}",x=.50,y=.97,fontsize=15)
    for i,(ax,view) in enumerate(zip(axes,(bounds,window))):
        ax.imshow(np.where(img>220,1,.82),extent=extent,origin="upper",cmap="gray",
                  vmin=0,vmax=1,interpolation="nearest")
        if i:
            clean,=ax.plot(*other.T,color="#007b69",lw=2.4,ls="--",label="Completed run, same lap")
        fail,=ax.plot(*failed.T,color="#305cb1",lw=2.1,label="Failed run")
        for x,y,qz,qw in data["boxes_xy_qz_qw"]:
            a=2*math.atan2(qz,qw)
            rot=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
            corners=np.array([[-.15,-.15],[-.15,.15],[.15,.15],[.15,-.15]])@rot.T+[x,y]
            patch=Polygon(corners,facecolor="#f09e34",edgecolor="#91550b",lw=.8,zorder=4,label="Obstacle")
            ax.add_patch(patch)
        marker=ax.scatter(*stop,marker="X",color="#ad2345",edgecolor="white",linewidth=.85,s=105 if i else 65,zorder=5,label="Final position")
        ax.set(xlim=view[:2],ylim=view[2:],aspect="equal")
        ax.set_xticks([]);ax.set_yticks([])
        for sp in ax.spines.values():sp.set_color("#d2d2d2")
        ax.set_title(f"Berlin  ·  {len(data['boxes_xy_qz_qw'])} obstacles placed" if not i else "Corner detail",fontsize=11)
    axes[0].add_patch(Rectangle((window[0],window[2]),5,5,fill=False,lw=.85,color="#565656",ls=":"))
    fig.legend(handles=[fail,clean,patch,marker],loc="lower center",ncol=4,
               frameon=False,fontsize=9,bbox_to_anchor=(.5,.035))
    fig.savefig(HERE/f"{data['seed']}.png",dpi=145)
    plt.close(fig)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--runs",type=Path,help="re-extract coordinates from archived ROS observer logs")
    args=parser.parse_args()
    for seed,lap,condition in CASES:
        f=HERE/f"{seed}.json"
        if args.runs:
            f.write_text(json.dumps(extract(seed,lap,condition,args.runs),separators=(",",":"))+"\n")
        render(json.loads(f.read_text()))
