#!/usr/bin/env bash
# Compile on a stock misys:forza_full, without downloading packages.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
set -u
cd /workspace
cmake -S . -B /build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DROUTERTLN_TRACKER_ONLY=ON \
    -DCMAKE_CUDA_ARCHITECTURES=89 -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc \
    -DROUTERTLN_JSON_HEADER=/usr/local/lib/python3.10/dist-packages/tensorflow/include/external/cudnn_frontend_archive/include/contrib/nlohmann/json/json.hpp
cmake --build /build -j"${BUILD_JOBS:-2}"
ctest --test-dir /build --output-on-failure
bash docker/final-demo/verify-binary.sh /build/el_controller
