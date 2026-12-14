#!/usr/bin/env bash
# Build and validate the submission locally without a GPU requirement.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
sha256sum -c SHA256SUMS
source ./image.sh
build_base=${1:-auto}
[[ $# -le 1 && ( $build_base == auto || $build_base == misys:forza_full || $build_base == misys:final_demo ) ]] || {
    echo 'Usage: bash pace/build.sh [misys:forza_full|misys:final_demo]' >&2
    exit 2
}
select_pace
if [[ -n $base ]]; then
    prepare_pace
else
    if [[ $build_base == auto ]]; then
        if docker image inspect misys:forza_full >/dev/null 2>&1; then
            build_base=misys:forza_full
        else
            build_base=misys:final_demo
        fi
    fi
    docker image inspect "$build_base" >/dev/null || { echo 'Load the saved Pace archive or an original course image first.' >&2; exit 1; }
    work=$(mktemp -d)
    trap 'rm -rf -- "$work"' EXIT
    python3 -B assemble.py "$work/context"
    source_id=
    candidate=$(docker build --network=none --pull=false --build-arg "BASE=$build_base" -q "$work/context")
fi
publish_image build
