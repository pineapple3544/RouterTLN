#!/usr/bin/env bash
# Build once during offline installation. Nothing is compiled during a race.
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
src=/workspace/scripts/course_rviz/plugin
dest=/opt/routertln/course
build=$1
umask 022
mkdir -p "$dest"
python3 -B "$src/course.py" "$dest"
python3 -B "$src/course.py" > "$dest/berlin.rviz"
cmake -S "$src" -B "$build" -DCMAKE_INSTALL_PREFIX="$dest" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target install
cd "$dest"
sha256sum berlin.rviz ego.urdf bounds.txt route.txt finish.txt lib/libberlin_course_view.so \
  share/berlin_course_view/display.xml \
  share/ament_index/resource_index/rviz_common__pluginlib__plugin/berlin_course_view > SHA256SUMS
