#!/usr/bin/env bash
# Apply the verified source delta once, without re-downloading the base image.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
image=geopilot:pace-834ec60bd
old=$(docker image inspect -f '{{.Id}}' "$image")
manifest=$(docker run --rm --network none --pull=never --entrypoint sha256sum "$old" /home/misys/.routertln-package)
if [[ ${manifest%% *} == "$(sha256sum payload/package.json | cut -d' ' -f1)" ]]; then
    echo "Session-aware runner and demo already installed in $image"
    exit 0
fi
# Accept both the original Release and the session-only update.
if [[ ${manifest%% *} != 9d9c85047f5ffd56f1088c6ebb083807af61b7996095e47b0b0b1a7330e690ce &&
      ${manifest%% *} != 34b35fc217cc75c5f1819d8a581816574a652e236bf92f7cb5faf956597d8ff8 ]]; then
    echo "Unrecognized Pace package. Leaving the image unchanged." >&2
    exit 1
fi
files=(Session.Dockerfile repack_readme.py payload/README.md payload/package.json payload/session.bundle payload/final_demo.mp4)
for file in "${files[@]}"; do
    awk -v f="$file" '$2==f {print}' SHA256SUMS | sha256sum -c -
done
docker run --rm --network none --pull=never "$old" --check
new=$(tar -cf - "${files[@]}" | docker build --network none --pull=false -q -f Session.Dockerfile -)
docker run --rm --network none --pull=never "$new" --check
backup="${image}-before-session-${old:7:12}"
if docker image inspect "$backup" >/dev/null 2>&1; then
    [[ $(docker image inspect -f '{{.Id}}' "$backup") == "$old" ]] || exit 1
else
    docker tag "$old" "$backup"
fi
[[ $(docker image inspect -f '{{.Id}}' "$image") == "$old" ]] || exit 1
docker tag "$new" "$image"
echo "Updated $image, previous image saved as $backup"
