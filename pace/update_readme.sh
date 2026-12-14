#!/usr/bin/env bash
# Apply the offline guide to the runtime and the embedded course installer together.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
image=${1:-geopilot:pace-834ec60bd}
case "$image" in
    geopilot:pace-834ec60bd|misys:final_demo|geopilot:pace-public-834ec60bd) ;;
    *) echo "Usage: bash update_readme.sh [geopilot:pace-834ec60bd|misys:final_demo]" >&2; exit 2 ;;
esac
old=$(docker image inspect -f '{{.Id}}' "$image")
file=payload/README.md
want=$(sha256sum "$file" | cut -d' ' -f1)
label=org.geopilot.guide
if [[ $(docker inspect --type image --format "{{index .Config.Labels \"$label\"}}" "$old") == "$want" ]]; then
    echo "Guide already installed in $image"
    exit 0
fi
if [[ $(docker run --rm --network none --pull=never --entrypoint sha256sum "$old" /home/misys/README.md | cut -d' ' -f1) == "$want" ]]; then
    echo "Guide bundled with $image"
    exit 0
fi
box=$(docker create --pull=never "$old")
trap 'docker rm "$box" >/dev/null' EXIT
docker run -i --rm --network none --pull=never --user root --entrypoint python3 "$old" \
    -c "$(cat repack_readme.py)" < "$file" | docker cp - "$box:/home/misys/"
new=$(docker commit --change "LABEL $label=$want" "$box")
docker run --rm --network none --pull=never "$new" --check
docker run --rm --network none --pull=never --entrypoint bash "$new" -ec '
    cd /home/misys
    grep -q "bash run_demo.sh 5 2026 --rviz-3d" README.md
    test -x install_final_demo.sh && test -d RouterTLN/.git
    line=$(LC_ALL=C awk "/^__ROUTERTLN_ARCHIVE__$/ {print NR+1; exit}" install_final_demo.sh)
    tail -n +"$line" install_final_demo.sh | tar -xOf - README.md | cmp README.md -
'
backup="${image}-before-guide-${old:7:12}"
if docker image inspect "$backup" >/dev/null 2>&1; then
    [[ $(docker image inspect -f '{{.Id}}' "$backup") == "$old" ]] || exit 1
else
    docker tag "$old" "$backup"
fi
[[ $(docker image inspect -f '{{.Id}}' "$image") == "$old" ]] || exit 1
docker tag "$new" "$image"
echo "Updated $image, previous image saved as $backup"
