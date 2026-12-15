#!/usr/bin/env bash
# Executed in the temporary viewer directory inside a Pace container.
set -eo pipefail
if [[ ${1:-} == --check || ${1:-} == --check-submission ]]; then
    exec bash /home/misys/run_demo.sh "$@"
fi
viewer=$(dirname "$(realpath "$0")")/..
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
cd /workspace
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
exec python3 -u "$viewer/docker/final-demo/demo.py" "$@"
