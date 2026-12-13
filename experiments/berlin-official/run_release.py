"""Run the release controller with an isolated, unmodified Berlin simulator (Linux/WSL)."""
import argparse
import json
import os
import subprocess
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

import pristine_panel as panel


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seed", type=int)
    parser.add_argument("obstacles", type=int, choices=(1, 3, 5))
    parser.add_argument("--noise", action="store_true")
    parser.add_argument("--image", default="routertln:berlin-tracker-9-offpath-v1")
    args = parser.parse_args()
    data = Path(__file__).resolve().parent / "offpath9"
    starts = json.loads((data / "starts.json").read_text())
    parent = panel.repo / "runs" / "release"
    parent.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=f"{args.seed}-{args.obstacles}-", dir=parent))
    print(f"Results: {out}", flush=True)
    who = f"{os.getuid()}:{os.getgid()}"
    sim = "berlin-" + out.name
    recorder = sim + "-bag"
    run = panel.docker
    with ExitStack() as cleanup:
        run("run", "-d", "--network", "none", "--ipc", "shareable", "--name", sim,
            "-v", f"{panel.repo/'maps/berlin'}:{panel.maps}:ro", "-v", f"{out}:/evidence",
            "--entrypoint", "bash", panel.image, "-c", panel.setup +
            f"exec ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:={args.seed} "
            f"num_obstacles:={args.obstacles} plot:=false log_dir:=/evidence")
        # finish 함수는 KN_Yeon 담당 (Git 이력 기준)
        def finish(name, logfile):
            subprocess.run(["docker","stop","--signal","SIGINT","--timeout","20",name],check=False)
            with (out/logfile).open("w") as f:
                subprocess.run(["docker","logs",name],stdout=f,stderr=subprocess.STDOUT,check=False)
            subprocess.run(["docker","rm",name],check=False)
        cleanup.callback(finish, sim, "race-manager.log")
        # Only the external observer imports the official Track class.
        pkg = out / "observer" / "race_manager"
        pkg.mkdir(parents=True)
        run("cp", f"{sim}:{panel.base}/install/race_manager/lib/python3.10/site-packages/race_manager/track.py", str(pkg/"track.py"))
        shared = ["--network",f"container:{sim}","--ipc",f"container:{sim}","-e","ROS_DOMAIN_ID=0","-e","ROS_LOG_DIR=/tmp/ros-log"]
        cfg = panel.base + "/stack_master/config/SIM"
        w = panel.w
        bridge = ("exec ros2 run f1tenth_gym_ros gym_bridge --ros-args -r __node:=bridge "
                  f"--params-file {cfg}/sim.yaml -p map_path:={panel.maps}/berlin.yaml "
                  f"-p sim_params:={cfg}/sim_params.yaml -p kb_teleop:=false "
                  f"-p sx:={w['x_m']} -p sy:={w['y_m']} -p stheta:={w['psi_rad']}")
        run("exec","-d",sim,"bash","-c",panel.setup+bridge)
        run("run","-d","--name",recorder,*shared,"--user",who,"-e","HOME=/tmp",
            "-v",f"{out}:/evidence","-v",f"{data/'recorder-qos.yaml'}:/qos.yaml:ro",
            "--entrypoint","bash",panel.image,"-c",panel.setup+
            "exec ros2 bag record -a --include-unpublished-topics --qos-profile-overrides-path /qos.yaml -p 50 -s sqlite3 -o /evidence/rosbag2")
        cleanup.callback(finish, recorder, "recorder.log")
        deadline=time.monotonic()+30
        while not list((out/"rosbag2").glob("*.db3")):
            if time.monotonic()>deadline: raise RuntimeError("ROS recorder did not start")
            time.sleep(.1)
        options=["--competition-window","--external-race-stack","--hybrid-control","tracker",
                 "--verify-track-join","--transition-smoothing","both","--same-side-pairs","on",
                 "--adaptive-compute","on","--max-speed","9.0"]
        if starts.get(str(args.seed),{}).get("count")==args.obstacles:
            options+=["--start-file","/run-inputs/starts.json"]
        if args.noise:options.append("--lidar-noise")
        run("run","--rm","--gpus","all",*shared,"--user",who,"-e","HOME=/tmp",
            "-v",f"{out}:/evidence","-v",f"{pkg.parent}:/observer:ro",
            "-v",f"{panel.repo/'scripts/official_berlin_trial.py'}:/trial.py:ro",
            "-v",f"{data}:/run-inputs:ro",args.image,"env","PYTHONPATH=/observer:/opt/ros/humble/local/lib/python3.10/dist-packages:/opt/ros/humble/lib/python3.10/site-packages",
            "python3","/trial.py","v3",str(args.obstacles),"/evidence/drive","--seed",str(args.seed),*options)
    result=json.loads(next(out.glob("race_result*.json")).read_text())
    print(json.dumps({k:result.get(k) for k in ("laps_completed","best_lap","collisions")},indent=2))


if __name__=="__main__":
    main()
