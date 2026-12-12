#!/usr/bin/env bash
# Host side. No bind mount for source code, settings, or results.
set -euo pipefail
if (( $# < 2 || $# > 3 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ || ${3:---rviz} != --rviz ]]; then
    echo "Usage: $0 {1|3|5} SEED [--rviz]" >&2
    exit 2
fi
image=${DEMO_IMAGE:-misys:final_demo}
args=(--pull=never --network none --gpus all --init)
if [[ ${3:-} == --rviz ]]; then
    : "${DISPLAY:?Start X11 or WSLg for --rviz}"
    [[ -d /tmp/.X11-unix ]] || { echo 'Missing X11 socket' >&2; exit 1; }
    args+=(-e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -S /mnt/wslg/.X11-unix/X0 ]]; then args+=(-e LIBGL_ALWAYS_SOFTWARE=1); fi
    auth=${XAUTHORITY:-$HOME/.Xauthority}
    if [[ -r $auth ]]; then
        args+=(--hostname "$(hostname)" -v "$auth:/tmp/demo-xauth:ro" -e XAUTHORITY=/tmp/demo-xauth)
    fi
fi
root=${RESULTS_DIR:-$PWD/results}
mkdir -p "$root"
out=$(mktemp -d "$root/obs$1-seed$2-XXXXXXXX")
id=$(docker create "${args[@]}" "$image" "$@")
finish() {
    code=$?
    trap - EXIT INT TERM
    docker stop -t 22 "$id" >/dev/null || true
    if docker cp "$id:/home/misys/results/." "$out"; then
        docker rm "$id" >/dev/null
    else
        echo "Log copy failed. Container retained: $id" >&2
        exit 1
    fi
    echo "Logs: $out"
    exit "$code"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
docker start -a "$id"
exit "$(docker inspect -f '{{.State.ExitCode}}' "$id")"
