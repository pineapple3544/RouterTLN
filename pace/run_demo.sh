#!/usr/bin/env bash
# Host launcher for the persistent GeoPilot container. The image stays unchanged.
set -euo pipefail
image=misys:final_demo
name=${GEOPILOT_CONTAINER:-final_demo}
fail() { echo "$*" >&2; exit 1; }
[[ $name =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]+$ ]] || fail "Invalid GeoPilot container name"
interactive=false
if [[ $# == 1 && $1 == --shell ]]; then
    interactive=true
elif (( $# != 3 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ || ! $3 =~ ^--rviz(-3d)?$ ]]; then
    echo "Ubuntu host: bash run_demo.sh {1|3|5} SEED --rviz-3d  |  bash run_demo.sh --shell" >&2
    exit 2
fi
command -v docker >/dev/null || fail "Run this launcher on the Ubuntu desktop host, outside Docker."
: "${DISPLAY:?Run this in the Ubuntu desktop session.}"
[[ $DISPLAY =~ ^(unix)?:([0-9]+)(\.[0-9]+)?$ ]] || fail "A local X11 or XWayland display is required."
socket=/tmp/.X11-unix/X${BASH_REMATCH[2]}
[[ -S $socket ]] || fail "Missing $socket for $DISPLAY"
command -v xauth >/dev/null || fail "xauth is required on the desktop host."
umask 077
cookie=$(mktemp)
auth=
id=
cleanup() {
    local status=$?
    rm -f -- "$cookie" "$cookie"-c "$cookie"-l "$cookie"-n
    if [[ -n $auth ]]; then
        docker exec "$id" rm -f -- "$auth" >/dev/null || echo "Check temporary X11 file in $name" >&2
    fi
    exit "$status"
}
trap cleanup EXIT
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
[[ -s $cookie || -S /mnt/wslg/.X11-unix/X0 ]] || fail "No display cookie. Check DISPLAY and XAUTHORITY on the Ubuntu desktop."
expected=$(docker image inspect -f '{{.Id}}' "$image")
if ! id=$(docker container inspect -f '{{.Id}}' "$name" 2>/dev/null); then
    id=$(docker run -d --name "$name" --network none --pull=never --gpus all --init \
        -e DISPLAY -e QT_X11_NO_MITSHM=1 -e QT_QPA_PLATFORM=xcb -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 \
        -v /tmp/.X11-unix:/tmp/.X11-unix:ro --entrypoint sleep "$image" infinity)
fi
[[ $(docker inspect -f '{{.Image}} {{.HostConfig.NetworkMode}}' "$id") == "$expected none" ]] ||
    fail "$name must use the current $image with --network none. Keep it and set GEOPILOT_CONTAINER to a new name."
if [[ $(docker inspect -f '{{.State.Running}}' "$id") != true ]]; then
    [[ $(docker inspect -f '{{.Path}}' "$id") =~ ^(.*/)?(bash|sleep)$ ]] ||
        fail "Start $name manually or set GEOPILOT_CONTAINER to a new name."
    docker start "$id" >/dev/null
fi
docker exec "$id" test -S "$socket" ||
    fail "$name lacks the X11 socket. Set GEOPILOT_CONTAINER to a new name."
docker exec "$id" nvidia-smi -L >/dev/null ||
    fail "$name lacks GPU access. Set GEOPILOT_CONTAINER to a new name."
# Only the selected display, only for this invocation. Never write the cookie into the image.
auth=$(docker exec "$id" mktemp /dev/shm/geopilot-X11.XXXXXXXX)
[[ $auth =~ ^/dev/shm/geopilot-X11\.[a-zA-Z0-9]{8}$ ]] || { auth=; fail "Invalid X11 temp file"; }
docker exec -i "$id" bash -ec 'cat > "$1"' bash "$auth" < "$cookie"
rm -f -- "$cookie"
opts=(-w /home/misys -e DISPLAY -e XAUTHORITY="$auth" -e QT_QPA_PLATFORM=xcb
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
if $interactive; then
    docker exec -it "${opts[@]}" "$id" bash --noprofile --norc
else
    tty=()
    if [[ -t 0 && -t 1 ]]; then tty=(-it); fi
    docker exec "${tty[@]}" "${opts[@]}" "$id" bash run_demo.sh "$@"
fi
