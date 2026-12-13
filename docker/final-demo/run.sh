#!/usr/bin/env bash
# Host side. No bind mount for source code, settings, or results.
set -euo pipefail
if (( $# < 2 || $# > 3 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ || ( $# == 3 && ! ${3:-} =~ ^--rviz(-3d)?$ ) ]]; then
    echo "Usage: $0 {1|3|5} SEED [--rviz|--rviz-3d]" >&2
    exit 2
fi
image=${DEMO_IMAGE:-misys:final_demo}
args=(--pull=never --network none --gpus all --init)
if (( $# == 3 )); then
    here=$(dirname "$(realpath "$0")")
    runner="$here/run_berlin_rviz.sh"
    if [[ ! -f $runner ]]; then runner="$here/../../scripts/run_berlin_rviz.sh"; fi
    [[ -f $runner ]] || { echo 'Missing run_berlin_rviz.sh next to run.sh' >&2; exit 1; }
    exec bash "$runner" "$@"
fi
root=${RESULTS_DIR:-$PWD/results}
mkdir -p "$root"
out=$(mktemp -d "$root/obs$1-seed$2-XXXXXXXX")
id=$(docker create "${args[@]}" "$image" "$@")
# finish 함수는 KN_Yeon 담당 (Git 이력 기준)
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
