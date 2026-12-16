#!/usr/bin/env bash
# Start a fresh run and export results. Use --headless to skip both displays.
set -euo pipefail
if (( $# < 2 || $# > 4 )) || [[ ! $1 =~ ^(1|3|5)$ || ! $2 =~ ^[0-9]+$ ]]; then
    echo "Usage: $0 {1|3|5} SEED [--rviz-3d|--rviz] [--lidar-only] or $0 {1|3|5} SEED --headless" >&2
    exit 2
fi
image=misys:final_demo
found=$(docker run --rm --network none --pull=never --entrypoint sha256sum "$image" /build/el_controller)
[[ ${found%% *} == "2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e" ]] || { echo "Pace controller hash mismatch" >&2; exit 1; }
if [[ ${3:-} != --headless ]]; then
    exec bash "$(dirname "$(realpath "$0")")/run_berlin_rviz.sh" "$@"
fi
(( $# == 3 )) || { echo "--headless cannot be combined with RViz options" >&2; exit 2; }
args=(--pull=never --network none --gpus all --init)
set -- "$1" "$2"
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
    find "$out" -type f \( -name 'race_result*.json' -o -name 'race_result*.png' \) -print
    exit "$code"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
docker start -a "$id"
exit "$(docker inspect -f '{{.State.ExitCode}}' "$id")"
