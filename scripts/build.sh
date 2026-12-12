#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
set -u
# LibTorch overrides CMake's CUDA architecture setting with autodetection.
# Pass the same explicit list to both toolchains for portable full builds.
arches=${EL_CUDA_ARCHITECTURES:-86;89;120}
if [[ -z ${TORCH_CUDA_ARCH_LIST:-} && $arches =~ ^[1-9][0-9]+(\;[1-9][0-9]+)*$ ]]; then
  IFS=';' read -ra values <<<"$arches"
  for arch in "${values[@]}"; do
    TORCH_CUDA_ARCH_LIST="${TORCH_CUDA_ARCH_LIST:+$TORCH_CUDA_ARCH_LIST;}$((arch / 10)).$((arch % 10))"
  done
  export TORCH_CUDA_ARCH_LIST
fi
cmake -S /workspace -B /build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/usr/bin/g++-11 \
  -DCMAKE_CUDA_COMPILER=/usr/local/cuda-12.8/bin/nvcc \
  -DCMAKE_CUDA_HOST_COMPILER=/usr/bin/g++-11 \
  -DROUTERTLN_INFERENCE_ONLY=OFF -DCMAKE_CUDA_ARCHITECTURES="$arches" -DCMAKE_PREFIX_PATH=/opt/libtorch
cmake --build /build -j2
ctest --test-dir /build --output-on-failure
