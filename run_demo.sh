#!/usr/bin/env bash
# RouterTLN v3 demo: official race_manager + shipped F1TENTH Gym bridge + RouterTLN controller (+ RViz).
#
#   ~/run_demo.sh                 # 1 obstacle per lap, race_manager seed 2026
#   ~/run_demo.sh 3               # 3 obstacles
#   ~/run_demo.sh 5 3105          # 5 obstacles, seed 3105
#
# Same setup as the team's evaluation runner (experiments/berlin-official/pristine_panel.py), in one
# container: `race_manager_launch.xml map_name:=berlin` places the obstacles (re-drawn every lap) and
# scores laps/collisions; scripts/official_berlin_trial.py starts the controller with the final
# settings and ends the run after 10 laps or 180 s of driving (official competition window).
# Ctrl-C ends it early. DEMO_HEADLESS=1 runs without windows. DEMO_NOISE=1 feeds the controller the
# team's evaluation-only lidar noise channel (experiments/berlin-official/noisy_scan.py), for testing.
#
# The controller subscribes to /scan only. Ground truth (/car_state/odom_GT) is read by the
# race_manager scorer and the trial observer for judging, never by the controller.
set -eo pipefail

obstacles=${1:-1}
seed=${2:-2026}
case $obstacles in 1|3|5) ;; *) echo "usage: $0 [1|3|5] [seed]" >&2; exit 2;; esac
[[ $seed =~ ^-?[0-9]+$ ]] || { echo "seed must be an integer" >&2; exit 2; }

ROOT=/workspace
RACE_STACK=/home/misys/forza_ws/race_stack
CFG=$RACE_STACK/stack_master/config/SIM
if [[ ! -x /build/el_controller || ! -f $RACE_STACK/stack_master/maps/berlin/global_waypoints.json ]]; then
  echo "RouterTLN is not installed: run install_final_demo.sh first." >&2
  exit 1
fi
if ! nvidia-smi -L >/dev/null 2>&1; then
  echo "No GPU visible. Start the container with: docker run --gpus all ..." >&2
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "$RACE_STACK/install/setup.bash"
set -u

tag=demo-$(date +%Y%m%d-%H%M%S)-obs$obstacles-seed$seed
out=$ROOT/runs/$tag
mkdir -p "$out"
headless=${DEMO_HEADLESS:-0}
[[ -z ${DISPLAY:-} ]] && headless=1
plot=false; [[ $headless != 1 ]] && plot=true

pids=()
start() {  # start <log name> <command...> in its own process group
  local log=$1; shift
  setsid "$@" > "$out/$log.log" 2>&1 &
  pids+=($!)
}
finished=0
finish() {  # SIGINT first so the scorer writes its final race_result JSON
  (( finished )) && return
  finished=1
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 3
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
  echo
  result=$(ls -t "$out"/race_result*.json 2>/dev/null | head -1 || true)
  if [[ -n $result ]]; then
    python3 - "$result" <<'PY' || true
import json, sys
r = json.load(open(sys.argv[1]))
c = r.get('collisions', {})
print(f"---- race_manager: seed {r.get('seed')}, {r.get('laps_completed')} laps ----")
print(f"  best lap    {r.get('best_lap')} s")
print(f"  collisions  {c.get('total', 0)}  (obstacle {c.get('obstacle', 0)}, wall {c.get('wall', 0)})")
for lap in r.get('laps', []):
    print(f"  lap {lap['lap']:>2}  {lap['time']:7.2f} s  hits {lap['total']}" + ('  partial' if lap.get('partial') else ''))
PY
    echo "race_manager result: $result"
  fi
  [[ -f $out/drive/observations.json ]] && python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print("run ended:", d["reason"], "after %.1f s" % d["elapsed_s"])' "$out/drive/observations.json" || true
  echo "logs: $out"
}
trap finish EXIT
trap 'echo; echo "stopping..."; exit 130' INT TERM

echo "RouterTLN demo: $obstacles obstacle(s) per lap, race_manager seed $seed"
echo "results: $out"

# 1. official obstacle spawner + scorer (unmodified race_manager)
start race_manager ros2 launch race_manager race_manager_launch.xml map_name:=berlin \
  seed:="$seed" num_obstacles:="$obstacles" plot:="$plot" log_dir:="$out"

# 2. shipped simulator bridge, starting on the first waypoint (same as pristine_panel.py)
read -r sx sy sth < <(python3 -c 'import json,sys
w=json.load(open(sys.argv[1]))["global_traj_wpnts_iqp"]["wpnts"][0]
print(w["x_m"],w["y_m"],w["psi_rad"])' "$ROOT/maps/berlin/global_waypoints.json")
start bridge ros2 run f1tenth_gym_ros gym_bridge --ros-args -r __node:=bridge \
  --params-file "$CFG/sim.yaml" -p map_path:="$RACE_STACK/stack_master/maps/berlin/berlin.yaml" \
  -p sim_params:="$CFG/sim_params.yaml" -p kb_teleop:=false -p sx:="$sx" -p sy:="$sy" -p stheta:="$sth"

# 3. optional viewer
if [[ $headless != 1 ]]; then
  start map_server ros2 run nav2_map_server map_server --ros-args \
    -p yaml_filename:="$ROOT/maps/berlin/berlin.yaml" -p topic:=map -p frame_id:=map
  start lifecycle ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
    -r __node:=lifecycle_manager_demo -p autostart:=true -p "node_names:=[map_server]"
  xacro_file=$(ros2 pkg prefix --share f1tenth_gym_ros)/config/ego_racecar.xacro
  if [[ -f $xacro_file ]]; then
    start robot_state ros2 run robot_state_publisher robot_state_publisher --ros-args \
      -r __node:=ego_robot_state_publisher -r /robot_description:=ego_robot_description \
      -p robot_description:="$(xacro "$xacro_file")"
  fi
  rviz_cfg=$RACE_STACK/forza_rviz.rviz
  if [[ -f $rviz_cfg ]]; then start rviz rviz2 -d "$rviz_cfg"; else start rviz rviz2; fi
fi

# 4. controller with the final settings, run to completion. Same options as the team's release
#    runner (experiments/berlin-official/run_release.py): v3 hybrid tracker, residual off, 9.0 m/s,
#    adaptive compute, same-side obstacle pairs, smoothed Avoid entry/exit, competition window
#    (180 s or 10 laps).
cd "$ROOT"
python3 scripts/official_berlin_trial.py v3 "$obstacles" "$out/drive" --seed "$seed" \
  --competition-window --external-race-stack --hybrid-control tracker --verify-track-join \
  --transition-smoothing both --same-side-pairs on --adaptive-compute on --max-speed 9.0 \
  ${DEMO_NOISE:+--lidar-noise} \
  2>&1 | tee "$out/trial.log" || true
