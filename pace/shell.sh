#!/usr/bin/env bash
set -euo pipefail
[[ $# -le 1 && ${1:-misys:final_demo} == misys:final_demo ]] || { echo 'Usage: bash shell.sh [misys:final_demo]' >&2; exit 2; }
export GEOPILOT_FRESH=1
exec bash "$(dirname "$(realpath "$0")")/run_demo.sh" --shell
