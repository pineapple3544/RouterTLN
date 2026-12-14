#!/usr/bin/env bash
# Build an isolated development tag, never replace the submission.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
sha256sum -c SHA256SUMS
image=geopilot:pace-834ec60bd
base=${1:-auto}
[[ $# -le 1 && ( $base == auto || $base == misys:forza_full || $base == misys:final_demo ) ]] || {
    echo 'Usage: bash pace/build.sh [misys:forza_full|misys:final_demo]' >&2
    exit 2
}
if ! docker image inspect "$image" >/dev/null 2>&1; then
    if [[ $base == auto ]]; then
        if docker image inspect misys:forza_full >/dev/null 2>&1; then
            base=misys:forza_full
        else
            base=misys:final_demo
        fi
    fi
    docker image inspect "$base" >/dev/null || { echo 'Load the saved Pace archive or an original course image first.' >&2; exit 1; }
    work=$(mktemp -d)
    trap 'rm -rf -- "$work"' EXIT
    python3 -B assemble.py "$work/context"
    docker build --network=none --pull=false --build-arg "BASE=$base" -t "$image" "$work/context"
fi
bash ./update_session.sh
bash ./update_readme.sh "$image"
docker run --rm --network none --pull=never "$image" --check
actual=$(docker run --rm --network none --pull=never --entrypoint sha256sum "$image" /build/el_controller)
[[ ${actual%% *} == 2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e ]] || { echo 'Wrong controller image.' >&2; exit 1; }
echo "Ready $image"
