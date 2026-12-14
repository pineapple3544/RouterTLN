#!/usr/bin/env bash
# Only add the branch stat report to a local Pace image and its offline installer.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
source ./image.sh
sha256sum -c --quiet SHA256SUMS
base=$image
previous=$(image_id "$image")
[[ -n $previous && $(image_hash "$previous" /build/el_controller) == "$controller" ]] ||
    { echo "Expected an installed Pace image ($image)" >&2; exit 1; }
source_id=$previous
candidate=$previous
matches_package "$candidate"
publish_image history
