#!/usr/bin/env bash
# Run an installed Berlin image on a local X11 / XWayland display.
set -euo pipefail
if (( $# == 0 )); then set -- 5 2026; fi
here=$(dirname "$(realpath "$0")")
[[ -r "$here/plugin/course.py" ]] || { echo "Keep the plugin folder beside run.sh." >&2; exit 1; }
image=${DEMO_IMAGE:-misys:final_demo}
if (( $# != 2 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ ]]; then
    echo "Usage: bash $0 {1|3|5} SEED" >&2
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
view=$(mktemp --suffix=.rviz)
trap 'rm -f -- "$view" "$cookie" "$cookie"-c "$cookie"-l "$cookie"-n' EXIT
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

docker run --rm --read-only --pull=never --network none -v "$here/plugin:/course:ro" \
    --entrypoint python3 "$image" -B /course/course.py > "$view"
test -s "$view"
chmod 644 "$view"
cp "$view" "$out/forza_berlin.rviz"
# Reserve stdout for the result archive. No docker cp of a stopped container
# is needed, even when a read-only bind cannot be remounted by the daemon.
docker run --rm -i --pull=never --network none --gpus all --init \
    -v "$here/plugin:/course:ro" \
    -v "$view:/home/misys/RouterTLN/docker/final-demo/berlin.rviz:ro" \
    -e DISPLAY -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    --entrypoint /bin/bash "$image" -c '
        set -eu
        umask 077
        auth=$(mktemp /dev/shm/berlin-Xauth-XXXXXXXX)
        cat > "$auth"
        if [[ -s $auth ]]; then export XAUTHORITY=$auth; fi
        rc=0
        bash /course/launch.sh "$1" "$2" >&2 || rc=$?
        rm -f "$auth"
        cd /home/misys/results
        if (( rc == 0 )) && ! grep -q "Berlin course model loaded" */rviz.log; then
            echo "RViz failed to load the course vehicle" >&2
            rc=1
        fi
        if (( rc != 0 )); then
            for f in */rviz.log */trial.log */bridge.log; do
                if [[ -f $f ]]; then echo "--- $f" >&2; tail -n 25 "$f" >&2; fi
            done
        fi
        tar -cf - .
        exit "$rc"
    ' berlin "$1" "$2" < "$cookie" | tar --no-same-owner -xf - -C "$out"
