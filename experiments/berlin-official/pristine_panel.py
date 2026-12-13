"""Run Berlin trials on fresh instances of the original simulator image."""
import json
import subprocess
from pathlib import Path

repo = Path(__file__).resolve().parents[2]
root = repo / "runs/official-20261126/pristine-berlin"
image = "sha256:55cf4c0cda11d7050827e0cde6e1f25423e67d9b6ff1ec82d63c3d9e8b090bb1"
dev = "el-migration:el-native-dev"
base = "/home/misys/forza_ws/race_stack"
maps = base + "/stack_master/maps/berlin"
setup = f"source /opt/ros/humble/setup.bash && source {base}/install/setup.bash && "
w = json.loads((repo/"maps/berlin/global_waypoints.json").read_text())["global_traj_wpnts_iqp"]["wpnts"][0]

# docker 함수는 KN_Yeon 담당 (Git 이력 기준)
def docker(*args, **kwargs):
    return subprocess.run(["docker",*args], check=True, **kwargs)

# trial 함수는 KN_Yeon 담당 (Git 이력 기준)
def trial(rep, seed, count, trace_registration=False,max_speed=None,control_profile="v17",transition_smoothing=None,same_side_pairs=None,adaptive_compute=None):
    if max_speed is None:
        max_speed=9.0 if control_profile=="tracker" else 3.5
    if control_profile=="tracker" and not 0 < max_speed <= 9:
        raise ValueError("tracker max-speed must be in (0, 9]")
    if same_side_pairs is not None and (same_side_pairs not in ("on","off") or control_profile!="tracker"):
        raise ValueError("same-side-pairs requires the tracker profile and on/off")
    if adaptive_compute not in (None,"on","off"):
        raise ValueError("unknown adaptive compute setting")
    if transition_smoothing not in (None,"off","entry","exit","both"):
        raise ValueError("unknown transition smoothing setting")
    case = f"r{rep}-{seed}-{count}"
    folder = root / case
    folder.mkdir()
    folder.chmod(0o777)
    sim = "pristine-berlin-" + case
    common = ["-v", f"{repo/'maps/berlin'}:{maps}:ro", "-v",f"{folder}:/evidence"]
    launch = (f"exec ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:={seed} "
              f"num_obstacles:={count} plot:=false log_dir:=/evidence")
    docker("run","--detach","--network","none","--ipc","shareable","--name",sim,*common,
           "--entrypoint","bash", image, "-c",setup+launch,stdout=subprocess.DEVNULL)
    try:
        cfg = f"{base}/stack_master/config/SIM"
        bridge = (f"exec ros2 run f1tenth_gym_ros gym_bridge --ros-args -r __node:=bridge "
                  f"--params-file {cfg}/sim.yaml -p map_path:={maps}/berlin.yaml "
                  f"-p sim_params:={cfg}/sim_params.yaml -p kb_teleop:=false "
                  f"-p sx:={w['x_m']} -p sy:={w['y_m']} -p stheta:={w['psi_rad']}")
        with (folder/"bridge.log").open("w") as log:
            b = subprocess.Popen(["docker","exec",sim,"bash","-c",setup+bridge],stdout=log,stderr=subprocess.STDOUT)
            try:
                cmd = ("cd /workspace && exec python3 scripts/official_berlin_trial.py "
                       f"v3 {count} /evidence/drive --seed {seed} --full-duration "
                       "--verify-track-join --external-race-stack")
                if control_profile == "v17":
                    cmd += " --path-residual-checkpoint models/v3/berlin-path-residual.pt --zero-path-delta"
                elif control_profile in ("tracker", "residual"):
                    cmd += f" --hybrid-control {control_profile}"
                else:
                    raise ValueError(f"unknown control profile: {control_profile}")
                if adaptive_compute is not None:
                    cmd += f" --adaptive-compute {adaptive_compute}"
                if same_side_pairs is not None:
                    cmd += f" --same-side-pairs {same_side_pairs}"
                if transition_smoothing is not None:
                    cmd += f" --transition-smoothing {transition_smoothing}"
                if trace_registration:
                    cmd += " --trace-registration"
                cmd += f" --max-speed {float(max_speed)}"
                with (folder/"observer.log").open("w") as obs:
                    docker("run","--rm","--gpus","all","--network",f"container:{sim}",
                           "--ipc",f"container:{sim}","--user","1000:1000","-e","ROS_DOMAIN_ID=0","-e","ROS_LOG_DIR=/tmp/ros-log","-e","OMP_NUM_THREADS=1","-e","OPENBLAS_NUM_THREADS=1",
                           "-v",f"{repo}:/workspace:ro","-v",f"{folder}:/evidence",
                           "-v",f"{root/'el_controller'}:/build/el_controller:ro",
                           "--entrypoint","bash",dev,"-c",setup+cmd,stdout=obs,stderr=subprocess.STDOUT,timeout=390)
            finally:
                docker("stop","--signal","SIGINT","--timeout","15",sim,stdout=subprocess.DEVNULL)
                b.wait(timeout=20)
    finally:
        with (folder/"race-manager.log").open("w") as log:
            docker("logs",sim,stdout=log,stderr=subprocess.STDOUT)
        docker("rm",sim,stdout=subprocess.DEVNULL)
    obs = json.loads((folder/"drive/observations.json").read_text())
    print(case,obs["reason"],round(obs["elapsed_s"],1),flush=True)

if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="new panel directory containing the controller binary el_controller")
    parser.add_argument("--trace-registration", action="store_true", help="save scans and previous controls for offline replay")
    args = parser.parse_args()
    if args.output:
        root = args.output.resolve()
    if not (root / "el_controller").is_file():
        parser.error("el_controller missing from the panel directory")
    for rep in range(1,4):
        for seed,count in ((293540448,5),(901628773,3)):
            trial(rep,seed,count,args.trace_registration)
