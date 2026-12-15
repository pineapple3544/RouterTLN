#!/usr/bin/env bash
# Apply an offline fast-forward to a known GeoPilot Pace checkout. Never rebuild Docker.
set -euo pipefail
kit=$(dirname "$(realpath "$0")")
target=cbca57d2eede82da47f58f973a4638262a52c187
usage() {
    echo 'Usage: bash install.sh [PATH_TO_GEOPILOT_PACE | --check]' >&2
    exit 2
}
standalone() {
    echo "$1" >&2
    printf 'Use the standalone viewer instead:\n  bash %q 5 2026\n' "$kit/run.sh" >&2
    exit 1
}
(( $# <= 1 )) || usage
(cd "$kit" && sha256sum --quiet -c SHA256SUMS)
if [[ ${1:-} == --check ]]; then
    echo 'Patch checksums OK'
    docker run --rm --pull=never --network none misys:final_demo --check
    echo 'Image checks OK. No simulation started.'
    exit 0
fi
if (( $# )); then
    [[ -n $1 && $1 != -* ]] || usage
    dir=$1
else
    candidates=()
    for dir in "$HOME/GeoPilot-Pace" "$HOME/GeoPilot" "$HOME/autodrive/GeoPilot-Pace"; do
        if [[ -e "$dir/.git" && -f "$dir/pace/run.sh" ]]; then candidates+=("$dir"); fi
    done
    (( ${#candidates[@]} == 1 )) || standalone 'Specify one installed checkout, e.g. bash install.sh ~/GeoPilot-Pace'
    dir=${candidates[0]}
fi
root=$(git -C "$dir" rev-parse --show-toplevel 2>/dev/null) || standalone 'No Git checkout found.'
[[ -f "$root/pace/run.sh" ]] || standalone 'Missing pace/run.sh.'
cd "$root"
current=$(git rev-parse --verify HEAD)
case "$current" in
    "$target") echo 'GeoPilot viewer cbca57d is already installed.' ;;
    61a8b24dd2e3cfdf7f44b340dd4b99d4f790b5ce|7cc8adadde9851cf817b63d6b3157333f497e6c7)
        [[ $(git symbolic-ref --quiet --short HEAD || true) == main ]] ||
            standalone 'For an in-place update, use the main branch.'
        git diff --quiet HEAD -- && git diff --cached --quiet HEAD -- ||
            standalone 'Tracked changes found. Your files were left in place.'
        bundle="$kit/patches/from-${current:0:7}.bundle"
        git bundle verify "$bundle" >/dev/null
        [[ $(git bundle list-heads "$bundle" HEAD) == "$target HEAD" ]] ||
            standalone 'Unexpected patch revision.'
        git bundle unbundle "$bundle" >/dev/null
        git merge-base --is-ancestor "$current" "$target"
        git merge --ff-only --no-overwrite-ignore --no-stat "$target"
        ;;
    *) standalone "Unsupported revision ${current:0:7}. No files were replaced." ;;
esac
[[ $(git rev-parse HEAD) == "$target" ]]
sha256sum --quiet -c "$kit/viewer.sha256" || standalone 'Installed launcher differs from the verified version.'
printf 'Ready · GeoPilot cbca57d · original Docker image retained\n  cd %q && bash run.sh 5 2026\n' "$root/pace"
