#!/usr/bin/env bash
# Update only the guide, including the copy in the course installer.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
source ./image.sh
[[ $# -le 1 && ${1:-$image} == "$image" ]] || { echo "Usage: bash update_readme.sh [$image]" >&2; exit 2; }
sha256sum -c --quiet SHA256SUMS
base=$image
previous=$(image_id "$image")
[[ -n $previous ]] || { echo "Missing $image" >&2; exit 1; }
source_id=$previous
candidate=$previous
if [[ $(image_hash "$previous" /home/misys/README.md) != "$(sha256sum payload/README.md | cut -d' ' -f1)" ]]; then
    build_delta guide
fi
publish_image guide
