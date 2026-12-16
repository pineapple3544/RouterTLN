#!/usr/bin/env bash
# Ubuntu/WSLg host. Keep the original image and its checkout intact.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
image=misys:final_demo
name=${GEOPILOT_CONTAINER:-final_demo}
fresh=${GEOPILOT_FRESH:-0}
fail() { echo "$*" >&2; exit 1; }
usage() {
    echo "Usage: bash run_demo.sh {1|3|5} SEED [--rviz-3d|--rviz] [--lidar-only] | --headless | --shell" >&2
    exit 2
}
interactive=false
if [[ $# == 1 && $1 == --shell ]]; then
    interactive=true
    label=shell
else
    (( $# >= 2 && $# <= 4 )) || usage
    [[ $1 =~ ^(1|3|5)$ && $2 =~ ^[0-9]+$ ]] || usage
    if [[ ${3:-} == --headless ]]; then
        (( $# == 3 )) || usage
        exec bash "$here/run.sh" "$@"
    fi
    case "${*:3}" in
        ''|--rviz|--rviz-3d|--lidar-only|'--rviz --lidar-only'|'--rviz-3d --lidar-only') ;;
        *) usage ;;
    esac
    label="obs$1-seed$2-rviz"
fi
[[ $name =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]+$ ]] || fail "Invalid container name"
command -v docker >/dev/null || fail "Run this launcher on the Ubuntu host, outside Docker."
: "${DISPLAY:?Open a desktop terminal or use --headless.}"
[[ $DISPLAY =~ ^(unix)?:([0-9]+)(\.[0-9]+)?$ ]] || fail "A local X11 or XWayland display is required."
socket=/tmp/.X11-unix/X${BASH_REMATCH[2]}
[[ -S $socket ]] || fail "Missing $socket for $DISPLAY"
umask 077
cookie=$(mktemp)
viewer=
id=
cleanup() {
    local status=$?
    trap - EXIT INT TERM
    rm -f -- "$cookie" "$cookie"-c "$cookie"-l "$cookie"-n
    if [[ $viewer =~ ^/dev/shm/geopilot-view-[a-zA-Z0-9]{8}$ ]]; then
        docker exec "$id" rm -rf -- "$viewer" >/dev/null || echo "View folder retained in $name" >&2
    fi
    if [[ -n $id && $fresh == 1 ]]; then
        if docker exec "$id" tar -C /home/misys/results -cf - . | tar --no-same-owner -C "$out" -xf -; then
            docker stop -t 5 "$id" >/dev/null && docker rm "$id" >/dev/null
            echo "Logs: $out"
            find "$out" -type f \( -name 'race_result*.json' -o -name 'race_result*.png' \) -print
        else
            docker stop -t 5 "$id" >/dev/null || true
            echo "Log copy failed. Retained container $id" >&2
            status=1
        fi
    fi
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if command -v xauth >/dev/null && [[ -r ${XAUTHORITY:-$HOME/.Xauthority} ]]; then
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
fi
[[ -s $cookie || -S /mnt/wslg/.X11-unix/X0 ]] || fail "No X11 cookie. Check xauth, DISPLAY and XAUTHORITY on the Ubuntu desktop."
expected=$(docker image inspect -f '{{.Id}}' "$image")
create=(--network none --pull=never --gpus all --init -e DISPLAY -e QT_X11_NO_MITSHM=1
        -e QT_QPA_PLATFORM=xcb -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2
        -v /tmp/.X11-unix:/tmp/.X11-unix:ro --entrypoint sleep "$image" infinity)
if [[ $fresh == 1 ]]; then
    root=${RESULTS_DIR:-$PWD/results}
    mkdir -p "$root"
    out=$(mktemp -d "$root/$label-XXXXXXXX")
    id=$(docker run -d "${create[@]}")
    name=${id:0:12}
elif ! id=$(docker container inspect -f '{{.Id}}' "$name" 2>/dev/null); then
    id=$(docker run -d --name "$name" "${create[@]}")
fi
[[ $(docker inspect -f '{{.Image}} {{.HostConfig.NetworkMode}}' "$id") == "$expected none" ]] ||
    fail "$name must use the current $image with --network none. Keep it and set GEOPILOT_CONTAINER to a new name."
if [[ $(docker inspect -f '{{.State.Running}}' "$id") != true ]]; then
    [[ $(docker inspect -f '{{.Path}}' "$id") =~ ^(.*/)?(bash|sleep)$ ]] ||
        fail "Start $name manually or set GEOPILOT_CONTAINER to a new name."
    docker start "$id" >/dev/null
fi
docker exec "$id" test -S "$socket" || fail "$name lacks the X11 socket. Use bash run.sh for a fresh container."
docker exec "$id" nvidia-smi -L >/dev/null || fail "$name lacks GPU access. Use bash run.sh for a fresh container."
# Only the selected display credential, held in private tmpfs for this invocation.
viewer=$(docker exec "$id" mktemp -d /dev/shm/geopilot-view-XXXXXXXX)
[[ $viewer =~ ^/dev/shm/geopilot-view-[a-zA-Z0-9]{8}$ ]] || fail "Invalid view directory"
docker exec -i "$id" bash -ec 'umask 077; cat > "$1/authority"' bash "$viewer" < "$cookie"
rm -f -- "$cookie"
opts=(-w "$viewer" -e DISPLAY -e XAUTHORITY="$viewer/authority" -e QT_QPA_PLATFORM=xcb
      -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2)
docker exec "${opts[@]}" "$id" python3 -c '
import ctypes as c
x = c.CDLL("libX11.so.6")
x.XOpenDisplay.restype = c.c_void_p
d = x.XOpenDisplay(None)
if not d:
    raise SystemExit("Cannot open X11 display. Check the desktop login and XAUTHORITY.")
x.XCloseDisplay(c.c_void_p(d))
'
echo "X11 ready ($DISPLAY) · $name"
# Prefer the image entrypoint. Older images may still need the host viewer.
if docker exec "$id" bash -ec '
    test -f /workspace/docker/final-demo/manager_view.py
    grep -q "def print_scorer_summary(" /workspace/docker/final-demo/demo.py
    test "$(realpath /home/misys/run_demo.sh)" = /home/misys/RouterTLN/docker/final-demo/run_demo.sh
'; then
    opts[1]=/home/misys
    echo "Using the built-in GeoPilot viewer"
else
    files=(docker/final-demo/{demo,manager_view}.py scripts/official_berlin_trial.py experiments/berlin-official/final_panel.py)
    for file in "${files[@]}"; do
        [[ -f "$here/../$file" ]] || fail "Missing $file. Use the complete checkout or the viewer ZIP."
    done
    # The original installation, simulator, scorer and controller are never replaced.
    tar -C "$here/.." -cf - "${files[@]}" pace/viewer.sh | docker exec -i "${opts[@]}" "$id" tar --no-same-owner -xf -
    docker exec "${opts[@]}" "$id" bash -ec '
        cp /workspace/docker/final-demo/{demo_evidence.py,berlin.rviz,manual_reset.py} docker/final-demo/
        ln -s /workspace/experiments/berlin-official/pristine_panel.py experiments/berlin-official/
        ln -s pace/viewer.sh run_demo.sh
    '
fi
if $interactive; then
    echo "Viewer shell · bash run_demo.sh 5 2026 · exit to finish."
    docker exec -it "${opts[@]}" "$id" bash --noprofile --norc
else
    tty=()
    if [[ -t 0 && -t 1 ]]; then tty=(-it); fi
    docker exec "${tty[@]}" "${opts[@]}" "$id" bash run_demo.sh "$@"
fi
