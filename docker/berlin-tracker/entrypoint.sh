#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
case "${1:-drive}" in
  drive)
    if [ "$#" -gt 0 ]; then shift; fi
    exec /build/el_controller --ros-args -p mode:=scenario -p inference_device:=cpu \
      -p max_speed:=9.0 -p deadline_ms:=25.0 -p map_dir:=/workspace/maps/berlin \
      -p race_checkpoint:=/workspace/models/v1.5/race.pt -p "residual_checkpoint:=''" \
      -p scenario_hybrid_control:=true -p scenario_adaptive_compute:=true \
      -p scenario_same_side_pairs:=true -p scenario_verify_track_join:=true \
      -p scenario_smooth_entry:=true -p scenario_smooth_exit:=true "$@" ;;
  noise)
    shift
    exec python3 /workspace/experiments/berlin-official/noisy_scan.py "${1:?noise requires a seed}" ;;
  *) exec "$@" ;;
esac
