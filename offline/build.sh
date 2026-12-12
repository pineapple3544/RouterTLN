#!/usr/bin/env bash
# Run from the portable package, after the course image has been loaded.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
sha256sum -c SHA256SUMS
docker image inspect misys:forza_full >/dev/null
tag="routertln:demo-$(sha256sum install_final_demo.sh | cut -c1-16)"
docker build --network=none --pull=false -t "$tag" .
docker run --rm --network none --pull=never "$tag" --check
if old=$(docker image inspect -f '{{.Id}}' misys:final_demo 2>/dev/null); then
    if [[ $old != "$(docker image inspect -f '{{.Id}}' "$tag")" ]]; then
        backup="misys:final_demo-backup-${old:7:12}"
        docker tag "$old" "$backup"
        echo "Previous local image retained as $backup"
    fi
fi
docker tag "$tag" misys:final_demo
docker image inspect -f 'misys:final_demo {{.Id}}' misys:final_demo
