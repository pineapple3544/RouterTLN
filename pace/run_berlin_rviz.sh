#!/usr/bin/env bash
# Keep one implementation of display authentication and the temporary viewer.
set -euo pipefail
export GEOPILOT_FRESH=1
exec bash "$(dirname "$(realpath "$0")")/run_demo.sh" "$@"
