#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
set -u
cd /workspace
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
if [[ ${1:-} == --check || ${1:-} == --check-submission ]]; then
    # sudo drops the CUDA path during installation in the original course image.
    PATH="/usr/local/cuda/bin:$PATH" bash docker/final-demo/verify-binary.sh /build/el_controller
    (cd /opt/routertln/course && sha256sum --quiet -c SHA256SUMS)
    echo "Verified built-in Berlin 3D RViz (--rviz-3d)"
    exec python3 docker/final-demo/course.py "$1"
fi
# X11 credentials belong to the host session, never to an image layer.
if [[ -n ${DISPLAY:-} ]]; then
    export QT_X11_NO_MITSHM=1 QT_QPA_PLATFORM=${QT_QPA_PLATFORM:-xcb}
    export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1} LP_NUM_THREADS=${LP_NUM_THREADS:-2}
fi
exec python3 -u docker/final-demo/demo.py "$@"
