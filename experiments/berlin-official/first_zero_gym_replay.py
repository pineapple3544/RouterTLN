"""Time stock Gym steps with the initial Berlin layout and observe Numba compile events."""
import json
import math
import sys
import time
from pathlib import Path

import gymnasium as gym
import numpy as np
import yaml
from f110_gym.envs.base_classes import RaceCar
from numba.core import event

class Compiles(event.Listener):
    def __init__(self):
        self.stack = []
        self.completed = []
    def on_start(self, ev):
        name = ev.data["dispatcher"].py_func.__qualname__
        self.stack.append((name,time.monotonic(),time.thread_time()))
    def on_end(self, ev):
        name,start,cpu = self.stack.pop()
        self.completed.append(dict(name=name,depth=len(self.stack),seconds=time.monotonic()-start,
                                   cpu_s=time.thread_time()-cpu))

settings = yaml.safe_load(Path("/home/misys/forza_ws/race_stack/stack_master/config/SIM/sim_params.yaml").read_text())
wp = json.loads(Path("/berlin/global_waypoints.json").read_text())["global_traj_wpnts_iqp"]["wpnts"][0]
boxes = json.loads(Path(sys.argv[1]).read_text())["layouts"][0]["boxes"]
env = gym.make("f110_gym:f110-v1",map="/berlin/berlin",map_ext=".png",num_agents=1,
               params={k:float(v) for k,v in settings.items()},disable_env_checker=True)
env.reset(poses=np.array([[wp["x_m"],wp["y_m"],wp["psi_rad"]]]))
result = {}
action = np.zeros((1,2))
for label in ("no_obstacles","first_with_obstacles","second_with_obstacles"):
    if label=="first_with_obstacles":
        RaceCar.static_obstacles=[(x,y,2*math.atan2(z,w),.3,.3) for x,y,z,w in boxes]
    listener = Compiles()
    with event.install_listener("numba:compile", listener):
        start,cpu = time.monotonic(),time.thread_time()
        env.step(action)
        result[label] = dict(seconds=time.monotonic()-start,cpu_s=time.thread_time()-cpu,
                             compiles=listener.completed)
print(json.dumps(result))
