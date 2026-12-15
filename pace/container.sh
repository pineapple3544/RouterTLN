#!/usr/bin/env bash
# Opt in on one existing container. No image writes, restarts or global X11 grants.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
die() { echo "$*" >&2; exit 1; }
op=${1:-}
name=${2:-final_demo}
[[ $# -le 2 && $op =~ ^(install|restore)$ && $name =~ ^[[:alnum:]][[:alnum:]_.-]*$ ]] ||
    die 'Usage: bash pace/container.sh install|restore [final_demo]'
sha256sum --quiet -c pace/container/SHA256SUMS
id=$(docker container inspect -f '{{.Id}}' "$name")
[[ $(docker inspect -f '{{.State.Running}}' "$id") == true ]] || die "First run: docker start $name"
[[ $(docker exec "$id" id -un) == misys ]] || die 'Expected the Pace user misys.'
while read -r dest; do
    case "$dest" in /|/home|/home/misys|/home/misys/*) die "External home mount: $dest. Use bash run.sh instead." ;; esac
done < <(docker inspect -f '{{range .Mounts}}{{println .Destination}}{{end}}' "$id")
manage() { docker exec -i "$id" python3 - "$@" < pace/container/link.py; }
if [[ $op == restore ]]; then
    manage restore
    exit 0
fi
[[ $(docker inspect -f '{{.HostConfig.NetworkMode}}' "$id") == none ]] || die 'Use the offline Pace container.'
[[ $(docker exec "$id" sha256sum /build/el_controller | cut -d' ' -f1) == 2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e ]] ||
    die 'Expected the GeoPilot Pace controller.'
[[ ${DISPLAY:-} =~ ^(unix)?:([0-9]+)(\.[0-9]+)?$ ]] || die 'Run from a local Ubuntu desktop or WSLg terminal.'
socket=/tmp/.X11-unix/X${BASH_REMATCH[2]}
docker exec "$id" test -S "$socket" || die "Missing $socket in $name. Use the standalone bash run.sh instead."
docker exec "$id" nvidia-smi -L >/dev/null || die 'GPU unavailable.'
manage check
umask 077
cookie=$(mktemp)
stage=
finish() {
    rm -f -- "$cookie" "$cookie"-c "$cookie"-l "$cookie"-n
    if [[ -n $stage ]]; then manage discard "$stage" || true; fi
}
trap finish EXIT
if command -v xauth >/dev/null && [[ -r ${XAUTHORITY:-$HOME/.Xauthority} ]]; then
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
fi
[[ -s $cookie || -S /mnt/wslg/.X11-unix/X0 ]] || die 'Missing X11 authorization. Check xauth and XAUTHORITY.'
stage=$(docker exec "$id" mktemp -d /home/misys/.geopilot-view-XXXXXXXX)
[[ $stage =~ ^/home/misys/\.geopilot-view-[a-zA-Z0-9]{8}$ ]] || die 'Unexpected staging path.'
auth=/dev/shm/${stage##*/}
docker exec -i "$id" bash -ec '
    umask 077
    mkdir "$1"
    printf "%s\n" "$2" > "$1/display"
    cat > "$1/authority"
' bash "$auth" "$DISPLAY" < "$cookie"
tar -cf - -C pace container/run_demo.sh -C .. pace/viewer.sh docker/final-demo/{demo,manager_view}.py \
    scripts/official_berlin_trial.py experiments/berlin-official/final_panel.py |
    docker exec -i -w "$stage" "$id" tar --no-same-owner -xf -
docker exec -w "$stage" "$id" bash -ec '
    cp /workspace/docker/final-demo/{demo_evidence.py,berlin.rviz,manual_reset.py} docker/final-demo/
    ln -s /workspace/experiments/berlin-official/pristine_panel.py experiments/berlin-official/
    chmod 700 container/run_demo.sh
    bash container/run_demo.sh --check-view
'
manage install "$stage"
stage=
printf 'Ready · %s\n  docker exec -it %s bash\n  cd /home/misys\n  bash run_demo.sh 5 2026\n' "$name" "$name"
