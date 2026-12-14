#!/usr/bin/env bash
# Open a shell in a single GPU/X11 container. Do not grant global xhost access.
set -euo pipefail
image=misys:final_demo
[[ $# -le 1 && ${1:-$image} == "$image" ]] || { echo 'Usage: bash shell.sh [misys:final_demo]' >&2; exit 2; }
: "${DISPLAY:?Open a local Ubuntu desktop terminal.}"
[[ $DISPLAY =~ ^(unix)?:([0-9]+)(\.[0-9]+)?$ && -S /tmp/.X11-unix/X${BASH_REMATCH[2]} ]] ||
    { echo "Local X11 socket unavailable for $DISPLAY" >&2; exit 1; }
command -v xauth >/dev/null || { echo 'Install xauth on the host before going offline.' >&2; exit 1; }
root=${RESULTS_DIR:-"$PWD/results"}
mkdir -p "$root"
out=$(mktemp -d "$root/shell-XXXXXXXX")
id=
cookie=$(mktemp)
finish() {
    local status=$?
    trap - EXIT
    rm -f -- "$cookie" "$cookie"-c "$cookie"-l "$cookie"-n
    if [[ -n $id ]]; then
        docker exec "$id" rm -f /dev/shm/geo.auth || true
        if docker exec "$id" tar -C /home/misys/results -cf - . | tar --no-same-owner -C "$out" -xf -; then
            docker stop -t 5 "$id" >/dev/null
            docker rm "$id" >/dev/null
            echo "Logs: $out"
        else
            docker stop -t 5 "$id" >/dev/null || true
            echo "Copy failed. Retained container $id" >&2
            status=1
        fi
    fi
    exit "$status"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
if [[ ! -s $cookie && ! -S /mnt/wslg/.X11-unix/X0 ]]; then
    echo 'No X11 cookie. Check DISPLAY and XAUTHORITY on the desktop.' >&2
    exit 1
fi
id=$(docker run -d --pull=never --network none --gpus all --init \
  -e DISPLAY -e XAUTHORITY=/dev/shm/geo.auth -e QT_X11_NO_MITSHM=1 \
  -e QT_QPA_PLATFORM=xcb -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro --entrypoint sleep "$image" infinity)
docker exec -i "$id" bash -c 'umask 077; cat > "$XAUTHORITY"' < "$cookie"
rm -f -- "$cookie"
echo 'Inside the container: cd /home/misys && bash run_demo.sh 5 2026 --rviz-3d'
echo 'Type exit after driving to save the logs.'
docker exec -it -w /home/misys "$id" bash --noprofile --norc
