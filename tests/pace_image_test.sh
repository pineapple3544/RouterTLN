#!/usr/bin/env bash
# Exercise installation decisions without Docker or access to the host image store.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/../pace"
source ./image.sh
work=$(mktemp -d)
trap 'rm -f "$work/changes"; rmdir "$work"' EXIT

image_id() {
    case "$1" in
        "$image") echo "$current" ;;
        "$legacy") echo "$alias_id" ;;
        *) return 1 ;;
    esac
}
image_hash() {
    case "$1:$2" in
        berlin:/build/el_controller) echo d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6 ;;
        other:*) echo unknown ;;
        pace:/build/el_controller) echo "$controller" ;;
        pace:/home/misys/.routertln-package) sha256sum payload/package.json | cut -d' ' -f1 ;;
        pace:/home/misys/presentation.sha256) (cd presentation && sha256sum final_presentation.{pdf,pptx} | sha256sum | cut -d' ' -f1) ;;
        pace:/home/misys/README.md) sha256sum payload/README.md | cut -d' ' -f1 ;;
        *) return 1 ;;
    esac
}
docker() {
    case "$*" in
        run*'nvidia-smi'*) [[ $gpu == ok ]] ;;
        run*'cat git_commit_history_branches.txt'*) cat payload/git_commit_history_branches.txt ;;
        run*) return 0 ;;
        "tag pace $image") current=pace; echo tag >> "$work/changes" ;;
        "image rm --no-prune $legacy") alias_id=; echo untag >> "$work/changes" ;;
        'image inspect '*) echo 1 ;;
        *) echo "Unexpected Docker operation: $*" >&2; exit 1 ;;
    esac
}
install_once() {
    select_pace
    prepare_pace
    publish_image install
}

current=berlin
alias_id=pace
gpu=fail
: > "$work/changes"
set +e
(set -e; install_once) >/dev/null 2>&1
status=$?
set -e
if [[ $status == 0 ]]; then
    echo "Unexpected success with no GPU" >&2
    exit 1
fi
[[ ! -s $work/changes ]]
gpu=ok
install_once
[[ $current == pace && -z $alias_id ]]
install_once
[[ $(cat "$work/changes") == $'tag\nuntag' ]]
current=other
alias_id=pace
if select_pace 2>/dev/null; then exit 1; fi
[[ $(cat "$work/changes") == $'tag\nuntag' ]]
echo 'Pace migration, repeat install and failed checks passed.'

# The pre-viewer session image has the same controller but needs a new source bundle.
(
    current=pace
    alias_id=
    base=$image
    image_hash() {
        case "$2" in
            /build/el_controller) echo "$controller" ;;
            /home/misys/.routertln-package) echo pre_viewer ;;
            *) return 1 ;;
        esac
    }
    matches_package() { [[ ${2:-} == "$known" ]]; }
    build_delta() { selected=$1; }
    for known in ea597c1dd95503a5fc5eb9d9fe3f3a6d9c4c9ea0 17db270e72d63d4aa73905f700fd1626897e98af; do
        selected=
        prepare_pace
        [[ $selected == session ]]
    done
    matches_package() { return 1; }
    if prepare_pace 2>/dev/null; then exit 1; fi
)
expected=$(python3 -c 'import json; print(json.load(open("payload/package.json"))["commit"])')
[[ $(git bundle list-heads payload/session.bundle HEAD) == "$expected HEAD" ]]
echo 'Previous session upgrade, unknown image rejection and offline revision checks passed.'
