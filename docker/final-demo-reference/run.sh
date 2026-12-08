#!/usr/bin/env bash
# Host launcher. Copy a fresh result directory out even on user interruption.
set -euo pipefail
usage() { echo "Usage: ./run.sh {1|3|5} SEED [--rviz]"; }
if [[ ${1:-} == --help ]]; then usage; exit 0; fi
if (( $# < 2 || $# > 3 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ || ${3:---rviz} != --rviz ]]; then usage >&2; exit 2; fi
args=(--init --network none --gpus all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display)
if [[ ${3:-} == --rviz ]]; then
    : "${DISPLAY:?Start an X11 or WSLg session for --rviz}"
    [[ -d /tmp/.X11-unix ]] || { echo "Missing X11 socket" >&2; exit 1; }
    args+=(-e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -S /mnt/wslg/.X11-unix/X0 ]]; then args+=(-e LIBGL_ALWAYS_SOFTWARE=1); fi
    auth=${XAUTHORITY:-${HOME}/.Xauthority}
    if [[ -r $auth ]]; then
        args+=(--hostname "$(hostname)" -v "$auth:/tmp/demo-xauth:ro" -e XAUTHORITY=/tmp/demo-xauth)
    fi
else
    args+=(-e DEMO_HEADLESS=1)
fi
root=${RESULTS_DIR:-$PWD/results}
mkdir -p "$root"
out=$(mktemp -d "$root/obs$1-seed$2-XXXXXX")
if [[ ${DEMO_FROM_INSTALLER:-0} != 1 ]] && docker image inspect misys:final_demo >/dev/null 2>&1; then
    id=$(docker create --pull=never "${args[@]}" misys:final_demo "$1" "$2")
else
    installer=$(dirname "$(realpath "$0")")/install_final_demo.sh
    [[ -s $installer ]] || { echo "Missing $installer" >&2; exit 1; }
    echo "Preparing the official image from the offline installer (7 GiB tmpfs limit)."
    id=$(docker create --pull=never "${args[@]}" --user root --tmpfs /opt/libtorch:exec,size=7g \
        -v "$installer:/home/misys/install_final_demo.sh:ro" --entrypoint bash misys:forza_full \
        -c 'bash /home/misys/install_final_demo.sh && exec setpriv --reuid=misys --regid=misys --init-groups env HOME=/home/misys USER=misys LOGNAME=misys /home/misys/run_demo.sh "$@"' demo "$1" "$2")
fi
finish() {
    code=$?
    trap - EXIT INT TERM
    docker stop -t 15 "$id" >/dev/null || true
    if docker cp "$id:/home/misys/results/." "$out"; then
        docker rm "$id" >/dev/null
    else
        echo "Result copy failed. Container retained: $id" >&2
        exit 1
    fi
    echo "Results: $out"
    exit "$code"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
docker start -a "$id"
exit "$(docker inspect -f '{{.State.ExitCode}}' "$id")"
