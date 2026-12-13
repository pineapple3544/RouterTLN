#!/usr/bin/env bash
# Run an installed Berlin image on a local X11 / XWayland display.
set -euo pipefail
view=${3:---rviz}
if (( $# < 2 || $# > 3 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ || ! $view =~ ^--rviz(-3d)?$ ]]; then
    echo "Usage: bash $0 {1|3|5} SEED [--rviz|--rviz-3d]" >&2
    exit 2
fi
: "${DISPLAY:?Start this from a terminal in the Ubuntu desktop session.}"
[[ $DISPLAY =~ ^(unix)?:([0-9]+)(\.[0-9]+)?$ ]] || { echo "Local X11 display required: $DISPLAY" >&2; exit 1; }
number=${BASH_REMATCH[2]}
[[ -S /tmp/.X11-unix/X$number ]] || { echo "Missing X11 socket for $DISPLAY" >&2; exit 1; }
root=${RESULTS_DIR:-$PWD/results}
mkdir -p "$root"
out=$(mktemp -d "$root/obs$1-seed$2-rviz-XXXXXXXX")
echo "Logs: $out" >&2

# Transfer only the selected display cookie over stdin. In rootless Docker
# the misys UID cannot normally read a bind mount of the host's private file.
cookie=$(mktemp)
trap 'rm -f -- "$cookie" "$cookie"-c "$cookie"-l "$cookie"-n' EXIT
if command -v xauth >/dev/null; then
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
elif [[ -n ${XAUTHORITY:-} || -f $HOME/.Xauthority ]]; then
    echo 'The host needs xauth to select the desktop display cookie.' >&2
    exit 1
fi
if [[ ! -s $cookie && ! -S /mnt/wslg/.X11-unix/X0 ]]; then
    echo "No X11 cookie found for $DISPLAY. Check DISPLAY and XAUTHORITY in this desktop session." >&2
    exit 1
fi

# Reserve stdout for the result archive. No docker cp of a stopped container
# is needed, even when a read-only bind cannot be remounted by the daemon.
docker run --rm -i --pull=never --network none --gpus all --init \
    -e DISPLAY -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    --entrypoint /bin/bash "${DEMO_IMAGE:-misys:final_demo}" -c '
        set -eu
        umask 077
        auth=$(mktemp /dev/shm/berlin-Xauth-XXXXXXXX)
        cat > "$auth"
        if [[ -s $auth ]]; then export XAUTHORITY=$auth; fi
        rc=0
        /home/misys/run_demo.sh "$1" "$2" "$3" >&2 || rc=$?
        rm -f "$auth"
        cd /home/misys/results
        if (( rc != 0 )); then
            for f in */rviz.log */trial.log */bridge.log; do
                if [[ -f $f ]]; then echo "--- $f" >&2; tail -n 25 "$f" >&2; fi
            done
        fi
        tar -cf - .
        exit "$rc"
    ' berlin "$1" "$2" "$view" < "$cookie" | tar --no-same-owner -xf - -C "$out"
