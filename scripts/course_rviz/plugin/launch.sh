#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export BERLIN_DISPLAY_DIR
BERLIN_DISPLAY_DIR=$(mktemp -d /tmp/berlin-course-XXXXXXXX)
root=$BERLIN_DISPLAY_DIR
python3 -B /course/course.py "$root"
echo 'Preparing the course RViz plugin offline…' >&2
{
    cmake -S /course -B "$root/build" -DCMAKE_INSTALL_PREFIX="$root/view" &&
    cmake --build "$root/build" --target install
} >"$root/build.log" 2>&1 || { tail -40 "$root/build.log" >&2; exit 1; }
export AMENT_PREFIX_PATH="$root/view:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$root/view/lib:$LD_LIBRARY_PATH"
exec /home/misys/run_demo.sh "$1" "$2" --rviz
