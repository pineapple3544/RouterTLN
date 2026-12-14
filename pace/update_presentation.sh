#!/usr/bin/env bash
# Build from a verified local Pace image only. Never download the Release here.
set -euo pipefail
[[ $# -le 1 ]] || { echo 'Usage: bash update_presentation.sh [GeoPilot-submission.zip]' >&2; exit 2; }
if (( $# )); then
    export PACE_SUBMISSION_ZIP
    PACE_SUBMISSION_ZIP=$(realpath -e -- "$1")
fi
cd "$(dirname "$(realpath "$0")")"
sha256sum -c --quiet SHA256SUMS
source ./image.sh
select_pace
[[ -n $base ]] || { echo 'Install Pace first with bash install.sh' >&2; exit 1; }
prepare_pace
publish_image build
