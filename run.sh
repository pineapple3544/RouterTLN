#!/usr/bin/env bash
# Standalone mode needs only this branch and the installed Pace image.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
sha256sum --quiet -c SHA256SUMS
cd pace
exec bash ./run.sh "$@"
