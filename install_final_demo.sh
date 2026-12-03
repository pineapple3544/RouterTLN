#!/usr/bin/env bash
# RouterTLN v3 installer for a clean misys:forza_full container (GPU required at run time).
#
#   docker run -it --gpus all --name final_demo misys:forza_full bash     # on the host
#   sudo bash install_final_demo.sh                                       # inside the container
#   docker commit final_demo misys:final_demo                             # on the host, after "[install] OK"
#   ~/run_demo.sh 1                                                       # then run the demo
#
# What it does (safe to run again; finished steps are skipped):
#   1. apt packages: CUDA 12.8 toolkit, gcc/g++ 11, ninja, yaml-cpp, libpng, nlohmann-json, Eigen, scipy
#   2. LibTorch 2.9.1+cu128 -> /opt/libtorch
#   3. RouterTLN code, models and maps/berlin -> /home/misys/RouterTLN
#      (git clone of ROUTERTLN_REPO at ROUTERTLN_REF, or a copy of ROUTERTLN_SRC / the checkout
#      this script sits in)
#   4. links: /workspace -> /home/misys/RouterTLN, /build -> .../build,
#      stack_master/maps/berlin -> /workspace/maps/berlin only on images without the official Berlin map
#   5. CUDA build (same flags as scripts/build.sh) + CTest
#   6. compiles the F1TENTH Gym numba kernels once (scripts/warm_berlin_sim.py); without it the
#      first drive after install can stop on a sensor timeout while they compile
#   7. /home/misys: README.md, install_final_demo.sh, git_commit_history.txt (git log --stat),
#      final_demo.mp4 (if in the repo) and run_demo.sh
# Nothing in F1TENTH Gym, race_manager or the rest of forza_ws is modified (step 4 adds a map link only on old images).
set -Eeuo pipefail

ROUTERTLN_REPO=${ROUTERTLN_REPO:-https://github.com/pineapple3544/RouterTLN.git}
ROUTERTLN_REF=${ROUTERTLN_REF:-main}          # pin to the submission commit/tag before handing in
ROUTERTLN_SRC=${ROUTERTLN_SRC:-}              # optional: copy from this local checkout instead
LIBTORCH_URL=${LIBTORCH_URL:-https://download.pytorch.org/libtorch/cu128/libtorch-shared-with-deps-2.9.1%2Bcu128.zip}
LIBTORCH_DIR=/opt/libtorch
CUDA_DIR=/usr/local/cuda-12.8
CUDA_ARCHS=${EL_CUDA_ARCHITECTURES:-86;120}   # 86 = RTX 30xx (evaluation PC), 120 = RTX 50xx; the local GPU is added below
BUILD_JOBS=${BUILD_JOBS:-2}                   # linking LibTorch needs memory; raise only with >= 16 GB RAM
USER_NAME=misys
USER_HOME=/home/$USER_NAME
DEST=$USER_HOME/RouterTLN
BUILD=$DEST/build
LOG=$USER_HOME/routertln-install.log
RACE_STACK=/home/misys/forza_ws/race_stack
SIM_CFG=$RACE_STACK/stack_master/config/SIM

step="starting"
fail() {
  local code=$?
  echo >&2
  echo "[install] FAILED during: $step (exit $code, line ${BASH_LINENO[0]})" >&2
  echo "[install] full log: $LOG" >&2
  exit "$code"
}
trap fail ERR
say() { step=$1; echo; echo "[install] == $1"; }
die() { echo "[install] ERROR: $*" >&2; exit 1; }

# ---- 0. preconditions ----------------------------------------------------------------------
if [[ $EUID -ne 0 ]]; then
  command -v sudo >/dev/null || die "run as root (sudo not available)"
  exec sudo -E bash "$0" "$@"
fi
id "$USER_NAME" >/dev/null 2>&1 || die "user $USER_NAME not found: is this misys:forza_full?"
[[ -f /opt/ros/humble/setup.bash ]] || die "ROS 2 Humble not found: is this misys:forza_full?"
[[ -f $RACE_STACK/install/setup.bash ]] || die "$RACE_STACK not built: is this misys:forza_full?"
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -z $ROUTERTLN_SRC && -f $SCRIPT_DIR/CMakeLists.txt && -f $SCRIPT_DIR/src/node.cpp ]]; then
  ROUTERTLN_SRC=$SCRIPT_DIR
fi
touch "$LOG" && chown "$USER_NAME:$USER_NAME" "$LOG"
exec > >(tee -a "$LOG") 2>&1
echo "[install] $(date -Is) RouterTLN install, log $LOG"

as_user() { sudo -u "$USER_NAME" -H bash -c "$1"; }

# The controller's path planner runs on CUDA. The build works without a GPU, the demo does not.
gpu_cap=""
if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
  nvidia-smi -L
  gpu_cap=$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader 2>/dev/null | head -1 | tr -d ' .' || true)
  driver=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader | head -1)
  echo "driver $driver (CUDA 12.8 needs >= 570)"
  [[ ${driver%%.*} -ge 570 ]] || echo "[install] WARNING: driver older than 570; the controller may fail to start"
else
  echo "[install] WARNING: no GPU visible. Start the container with --gpus all; the demo needs it."
fi
if [[ -n $gpu_cap && ";$CUDA_ARCHS;" != *";$gpu_cap;"* ]]; then
  CUDA_ARCHS="$CUDA_ARCHS;$gpu_cap"
fi
echo "CUDA architectures: $CUDA_ARCHS"

# ---- 1. apt --------------------------------------------------------------------------------
say "apt packages"
pkgs=(git curl unzip ca-certificates rsync cmake ninja-build gcc-11 g++-11 libyaml-cpp-dev
      libpng-dev nlohmann-json3-dev libeigen3-dev python3.10-dev python3-scipy cuda-toolkit-12-8)
missing=()
for p in "${pkgs[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p"); done
if ((${#missing[@]})); then
  echo "installing: ${missing[*]}"
  export DEBIAN_FRONTEND=noninteractive
  apt-get update
  if ! apt-cache show cuda-toolkit-12-8 >/dev/null 2>&1; then
    echo "adding the NVIDIA CUDA apt repository (ubuntu2204)"
    tmp=$(mktemp -d)
    curl --fail --location --retry 3 -o "$tmp/keyring.deb" \
      https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb
    dpkg -i "$tmp/keyring.deb" && rm -rf "$tmp"
    apt-get update
  fi
  apt-get install -y --no-install-recommends "${missing[@]}"
else
  echo "all present"
fi
[[ -x $CUDA_DIR/bin/nvcc ]] || die "nvcc not found at $CUDA_DIR/bin/nvcc"

# ---- 2. LibTorch ---------------------------------------------------------------------------
say "LibTorch 2.9.1+cu128"
if [[ -f $LIBTORCH_DIR/build-version ]] && grep -q '^2\.9\.1+cu128' "$LIBTORCH_DIR/build-version"; then
  echo "present: $(cat "$LIBTORCH_DIR/build-version")"
else
  tmp=$(mktemp -d)
  curl --fail --location --retry 3 --progress-bar "$LIBTORCH_URL" -o "$tmp/libtorch.zip"
  sha256sum "$tmp/libtorch.zip"
  unzip -q "$tmp/libtorch.zip" -d "$tmp"
  grep -q '^2\.9\.1+cu128' "$tmp/libtorch/build-version" || die "unexpected LibTorch build: $(cat "$tmp/libtorch/build-version")"
  rm -rf "$LIBTORCH_DIR"
  mv "$tmp/libtorch" "$LIBTORCH_DIR"
  rm -rf "$tmp"
  echo "installed: $(cat "$LIBTORCH_DIR/build-version")"
fi
# Runtime library paths survive `docker commit` (ENV set here would not).
printf '%s\n' "$LIBTORCH_DIR/lib" "$CUDA_DIR/lib64" > /etc/ld.so.conf.d/routertln.conf
ldconfig

# ---- 3. code, models, map ------------------------------------------------------------------
say "RouterTLN source"
if [[ -n $ROUTERTLN_SRC ]]; then
  [[ -f $ROUTERTLN_SRC/CMakeLists.txt ]] || die "ROUTERTLN_SRC=$ROUTERTLN_SRC is not a RouterTLN checkout"
  if [[ $(realpath "$ROUTERTLN_SRC") != $(realpath -m "$DEST") ]]; then
    echo "copying $ROUTERTLN_SRC -> $DEST"
    mkdir -p "$DEST"
    rsync -a --delete --exclude /runs/ --exclude /build/ --exclude /data/ \
      --exclude '.venv*' --exclude __pycache__ "$ROUTERTLN_SRC/" "$DEST/"
  fi
elif [[ -d $DEST/.git ]]; then
  echo "updating $DEST to $ROUTERTLN_REF"
  as_user "cd '$DEST' && git fetch --tags origin && git checkout --quiet '$ROUTERTLN_REF' && \
           { git symbolic-ref -q HEAD >/dev/null && git pull --ff-only --quiet || true; }"
else
  [[ -e $DEST ]] && die "$DEST exists but is not a git checkout; move it away or set ROUTERTLN_SRC"
  as_user "git clone --quiet '$ROUTERTLN_REPO' '$DEST' && cd '$DEST' && git checkout --quiet '$ROUTERTLN_REF'"
fi
chown -R "$USER_NAME:$USER_NAME" "$DEST"
mkdir -p "$DEST/runs" && chown "$USER_NAME:$USER_NAME" "$DEST/runs"
for f in maps/berlin/berlin.yaml maps/berlin/berlin.png maps/berlin/global_waypoints.json \
         models/v1.5/race.pt scripts/official_berlin_trial.py scripts/warm_berlin_sim.py \
         run_demo.sh SUBMISSION_README.md install_final_demo.sh; do
  [[ -f $DEST/$f ]] || die "missing $DEST/$f"
done
[[ -d $DEST/.git ]] && echo "commit: $(as_user "git -C '$DEST' rev-parse HEAD")"

# ---- 4. paths ------------------------------------------------------------------------------
say "links"
link() {  # link <path> <target>: create or confirm a symlink, never replace a real directory
  if [[ -L $1 ]]; then
    [[ $(readlink "$1") == "$2" ]] || ln -sfn "$2" "$1"
  elif [[ -e $1 ]]; then
    die "$1 exists and is not a symlink; move it away (RouterTLN needs $1 -> $2)"
  else
    ln -s "$2" "$1"
  fi
  echo "$1 -> $(readlink "$1")"
}
mkdir -p "$BUILD" && chown "$USER_NAME:$USER_NAME" "$BUILD"
link /workspace "$DEST"
link /build "$BUILD"
# Newer misys:forza_full builds ship the official Berlin map (race_stack a30af44, 2026-11-10).
# Keep it when it matches ours; only add a link on older images that have no berlin folder.
OFFICIAL_MAP=$RACE_STACK/stack_master/maps/berlin
if [[ -d $OFFICIAL_MAP && ! -L $OFFICIAL_MAP ]]; then
  for f in berlin.yaml berlin.png global_waypoints.json; do
    cmp -s "$OFFICIAL_MAP/$f" "$DEST/maps/berlin/$f" \
      || die "official $OFFICIAL_MAP/$f differs from RouterTLN maps/berlin/$f; the controller and race_manager would use different maps"
  done
  echo "$OFFICIAL_MAP: official map present and identical to RouterTLN maps/berlin (kept)"
else
  link "$OFFICIAL_MAP" /workspace/maps/berlin
fi

# ---- 5. build ------------------------------------------------------------------------------
say "CUDA build (architectures $CUDA_ARCHS)"
ctest_args=(--output-on-failure)
[[ -z $gpu_cap ]] && ctest_args+=(-E scenario_cuda_parity) && echo "no GPU: skipping the CUDA parity test"
as_user "set -eo pipefail; source /opt/ros/humble/setup.bash; source '$RACE_STACK/install/setup.bash'
  cmake -S '$DEST' -B '$BUILD' -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_COMPILER=/usr/bin/g++-11 -DCMAKE_CUDA_COMPILER='$CUDA_DIR/bin/nvcc' \
    -DCMAKE_CUDA_HOST_COMPILER=/usr/bin/g++-11 -DROUTERTLN_INFERENCE_ONLY=OFF \
    -DCMAKE_CUDA_ARCHITECTURES='$CUDA_ARCHS' -DCMAKE_PREFIX_PATH='$LIBTORCH_DIR'
  cmake --build '$BUILD' -j$BUILD_JOBS
  ctest --test-dir '$BUILD' ${ctest_args[*]}"
[[ -x $BUILD/el_controller ]] || die "build did not produce $BUILD/el_controller"
# ROS libraries resolve only in a sourced ROS environment, which is how run_demo.sh starts it.
missing_libs=$(as_user "source /opt/ros/humble/setup.bash; source '$RACE_STACK/install/setup.bash'; ldd '$BUILD/el_controller'" | grep 'not found' || true)
[[ -z $missing_libs ]] || { echo "$missing_libs"; die "unresolved libraries"; }
echo "el_controller sha256 $(sha256sum "$BUILD/el_controller" | cut -d' ' -f1)"

# ---- 6. simulator warm-up ------------------------------------------------------------------
say "simulator warm-up (compiles the Gym numba kernels once)"
as_user "set -eo pipefail; source /opt/ros/humble/setup.bash; source '$RACE_STACK/install/setup.bash'
  cd /workspace/scripts && python3 -c 'from pathlib import Path; from warm_berlin_sim import warm; warm(Path(\"/workspace/maps/berlin\"), \"$SIM_CFG\")'"
echo "done"

# ---- 7. demo launcher ----------------------------------------------------------------------
say "submission files in $USER_HOME"
# The notice requires README.md, install_final_demo.sh, git_commit_history.txt and final_demo.mp4
# under /home/misys, and the .git directory of every folder listed in the README.
install -m 0755 -o "$USER_NAME" -g "$USER_NAME" "$DEST/run_demo.sh" "$USER_HOME/run_demo.sh"
install -m 0644 -o "$USER_NAME" -g "$USER_NAME" "$DEST/SUBMISSION_README.md" "$USER_HOME/README.md"
install -m 0755 -o "$USER_NAME" -g "$USER_NAME" "$DEST/install_final_demo.sh" "$USER_HOME/install_final_demo.sh"
if [[ -d $DEST/.git ]]; then
  as_user "git -C '$DEST' log --stat > '$USER_HOME/git_commit_history.txt'"
else
  echo "[install] WARNING: $DEST has no .git; git_commit_history.txt not created (the notice requires .git)"
fi
if [[ -f $DEST/final_demo.mp4 ]]; then
  install -m 0644 -o "$USER_NAME" -g "$USER_NAME" "$DEST/final_demo.mp4" "$USER_HOME/final_demo.mp4"
else
  echo "[install] note: final_demo.mp4 not in the repo; copy it to $USER_HOME before docker commit"
fi
ls -l "$USER_HOME"/{README.md,install_final_demo.sh,git_commit_history.txt,final_demo.mp4,run_demo.sh} 2>&1 || true

step="done"
echo
echo "[install] OK. Start the demo as $USER_NAME:"
echo "    ~/run_demo.sh 1      # 1 obstacle per lap (also: 3, 5)"
