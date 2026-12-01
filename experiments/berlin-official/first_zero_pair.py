"""Compare the first zero command before and after restarting only the stock bridge."""
import json
import subprocess
import sys
from pristine_panel import base, docker, image, maps, repo, root, setup, w

seed,count = map(int,sys.argv[1:])
case = root/f"first-zero-{seed}"
case.mkdir()
case.chmod(0o777)
sim = f"pristine-zero-{seed}"
cfg = base + "/stack_master/config/SIM"
cache = base+"/base_system/f110_simulator/f1tenth_gym/gym/f110_gym/envs/__pycache__"
def manifest():
    return docker("exec",sim,"find",cache.rsplit("/",1)[0],"-name","*.nbc","-printf","%f %T@\\n",capture_output=True,text=True).stdout
launch = f"exec ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:={seed} num_obstacles:={count} plot:=false log_dir:=/evidence"
docker("run","-d","--name",sim,"--network","none","--ipc","shareable","-v",f"{repo/'maps/berlin'}:{maps}:ro","-v",f"{case}:/evidence","--entrypoint","bash",image,"-c",setup+launch,stdout=subprocess.DEVNULL)
try:
    (case/"initial-cache.txt").write_text(manifest())
    for phase in ("cold","restart"):
        bridge = (f"echo $$ >/tmp/probe-bridge.pid && exec {base}/install/f1tenth_gym_ros/lib/f1tenth_gym_ros/gym_bridge "
                  f"--ros-args -r __node:=bridge --params-file {cfg}/sim.yaml -p map_path:={maps}/berlin.yaml "
                  f"-p sim_params:={cfg}/sim_params.yaml -p kb_teleop:=false "
                  f"-p sx:={w['x_m']} -p sy:={w['y_m']} -p stheta:={w['psi_rad']}")
        with (case/f"{phase}-bridge.log").open("w") as log:
            proc = subprocess.Popen(["docker","exec",sim,"bash","-c",setup+bridge],stdout=log,stderr=subprocess.STDOUT)
            try:
                docker("run","--rm","--network",f"container:{sim}","--ipc",f"container:{sim}",
                       "-v",f"{repo/'experiments/berlin-official/first_zero_observer.py'}:/probe.py:ro",
                       "-v",f"{case}:/evidence","--entrypoint","bash",image,"-c",
                       setup+f"exec python3 /probe.py /evidence/{phase}.json",timeout=180)
                (case/f"{phase}-cache.txt").write_text(manifest())
            finally:
                subprocess.run(["docker","exec",sim,"bash","-c",'kill -INT "$(cat /tmp/probe-bridge.pid)"'])
                proc.wait(timeout=25)
finally:
    docker("stop","--signal","SIGINT","--timeout","10",sim,stdout=subprocess.DEVNULL)
    docker("rm",sim,stdout=subprocess.DEVNULL)
