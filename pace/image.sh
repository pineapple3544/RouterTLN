# Shared by install.sh, build.sh and the guide updater. Run from the pace folder.
source "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/presentation.sh"
image=misys:final_demo
legacy=geopilot:pace-834ec60bd  # Name stored in the original ten-part Release.
controller=2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e

image_id() {
    docker image inspect -f '{{.Id}}' "$1" 2>/dev/null || true
}

image_hash() {
    docker run --rm --network none --pull=never --entrypoint sha256sum "$1" "$2" | cut -d' ' -f1
}

# Prefer an already migrated installation. Never replace an unrelated submission.
select_pace() {
    local hash
    previous=$(image_id "$image")
    base=
    if [[ -n $previous ]]; then
        hash=$(image_hash "$previous" /build/el_controller)
        case "$hash" in
            "$controller") base=$image ;;
            d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6|ebc67d0326ccea4e0fb426e93f1d36c83a1177a6adaeb1b6585632fcbe26323f)
                docker run --rm --network none --pull=never --entrypoint test "$previous" ! -e /home/misys/final_presentation.pdf ||
                    { echo "Save the existing presentation before replacing $image." >&2; return 1; } ;;
            *) echo "Unknown controller. Leaving $image unchanged." >&2; return 1 ;;
        esac
    fi
    if [[ -z $base && -n $(image_id "$legacy") ]]; then
        base=$legacy
    fi
}

# Build without a tag. The installed image stays usable if any check fails.
prepare_pace() {
    local manifest target
    source_id=$(image_id "$base")
    candidate=$source_id
    [[ -n $candidate && $(image_hash "$candidate" /build/el_controller) == "$controller" ]] ||
        { echo "Unexpected controller in $base" >&2; return 1; }
    manifest=$(image_hash "$candidate" /home/misys/.routertln-package)
    if [[ $manifest == "$(sha256sum payload/package.json | cut -d' ' -f1)" ]] || matches_package "$candidate"; then
        if [[ $(image_hash "$candidate" /home/misys/README.md) == "$(sha256sum payload/README.md | cut -d' ' -f1)" ]]; then
            return 0
        fi
        target=guide
    elif matches_package "$candidate" ea597c1dd95503a5fc5eb9d9fe3f3a6d9c4c9ea0 ||
         matches_package "$candidate" 17db270e72d63d4aa73905f700fd1626897e98af; then
        # Previous session runner, with either the public or the private slides.
        target=session
    elif [[ $manifest == 9d9c85047f5ffd56f1088c6ebb083807af61b7996095e47b0b0b1a7330e690ce ||
            $manifest == 34b35fc217cc75c5f1819d8a581816574a652e236bf92f7cb5faf956597d8ff8 ]]; then
        target=session
    else
        echo "Unrecognized Pace package. Leaving $image unchanged." >&2
        return 1
    fi
    build_delta "$target"
}

build_delta() {
    local files=(Session.Dockerfile repack_readme.py payload/README.md)
    if [[ $1 == session ]]; then
        files+=(payload/package.json payload/session.bundle payload/final_demo.mp4)
    fi
    docker run --rm --network none --pull=never "$candidate" --check
    candidate=$(tar -cf - "${files[@]}" | docker build --network none --pull=false -q \
        --build-arg "BASE=$base" --target "$1" -f Session.Dockerfile -)
}

# Only retire a superseded, untagged project image. Never force removal or prune
# other images, containers or build caches.
retire_image() {
    local id=$1
    [[ -n $id && $id != "$candidate" ]] || return 0
    if [[ $(docker image inspect -f '{{len .RepoTags}}' "$id" 2>/dev/null) == 0 ]]; then
        docker image rm --no-prune "$id" || echo "Retained in-use image $id" >&2
    fi
}

# Add only the supplemental log. The main log must match git log --stat exactly.
with_branch_history() (
    set -euo pipefail
    local stage
    if docker run --rm --network none --pull=never --entrypoint cmp -i "$candidate" \
            /home/misys/git_commit_history_branches.txt - <payload/git_commit_history_branches.txt 2>/dev/null >/dev/null; then
        echo "$candidate"
        exit 0
    fi
    stage="geopilot-staging:history-$(cat /proc/sys/kernel/random/uuid)"
    docker tag "$candidate" "$stage"
    trap 'docker image rm --no-prune "$stage" >/dev/null || true' EXIT
    tar -cf - History.Dockerfile repack_readme.py payload/git_commit_history_branches.txt |
        docker build --network none --pull=false -q --build-arg "BASE=$stage" -f History.Dockerfile -
)

publish_image() {
    local old_alias
    if [[ $1 != guide && $1 != history ]]; then
        matches_package "$candidate"
        candidate=$(with_presentation)
        check_presentation
        docker run --rm --network none --pull=never --entrypoint bash "$candidate" -euc '
            cd /home/misys
            test -r RouterTLN/docker/final-demo/manager_view.py
            test "$(realpath run_demo.sh)" = /home/misys/RouterTLN/docker/final-demo/run_demo.sh
            bash run_demo.sh --help | grep -q -- "--lidar-only"
            grep -q -- "--check-view" RouterTLN/docker/final-demo/demo.py
            grep -q "def print_scorer_summary(" RouterTLN/docker/final-demo/demo.py
        '
        echo "Verified built-in race_manager viewer and LiDAR-only mode"
    fi
    if [[ $1 != guide ]]; then
        candidate=$(with_branch_history)
        docker run --rm --network none --pull=never --entrypoint bash "$candidate" -euo pipefail -c '
            cd /home/misys
            line=$(LC_ALL=C awk "/^__ROUTERTLN_ARCHIVE__$/ {print NR+1; exit}" install_final_demo.sh)
            tail -n +"$line" install_final_demo.sh | tar -xOf - git_commit_history_branches.txt | cmp git_commit_history_branches.txt -
            cat git_commit_history_branches.txt
        ' | cmp payload/git_commit_history_branches.txt -
        echo "Verified git_commit_history_branches.txt in image and installer"
    fi
    docker run --rm --network none --pull=never "$candidate" --check
    docker run --rm --network none --pull=never --entrypoint bash "$candidate" -ec '
        cd /home/misys
        test -x install_final_demo.sh
        test -d RouterTLN/.git
        line=$(LC_ALL=C awk "/^__ROUTERTLN_ARCHIVE__$/ {print NR+1; exit}" install_final_demo.sh)
        tail -n +"$line" install_final_demo.sh | tar -xOf - README.md | cmp README.md -
    '
    if [[ $1 != guide && $1 != history ]]; then
        [[ $(image_hash "$candidate" /build/el_controller) == "$controller" ]]
        matches_package "$candidate"
        [[ $(image_hash "$candidate" /home/misys/README.md) == "$(sha256sum payload/README.md | cut -d' ' -f1)" ]]
    fi
    if [[ $1 == install ]]; then
        docker run --rm --network none --pull=never --gpus all --entrypoint nvidia-smi "$candidate" -L
    fi
    [[ $(image_id "$image") == "$previous" ]] || { echo "$image changed during installation." >&2; return 1; }
    if [[ -n $source_id && $(image_id "$base") != "$source_id" ]]; then
        echo "$base changed during installation." >&2
        return 1
    fi
    if [[ $previous != "$candidate" ]]; then
        docker tag "$candidate" "$image"
    fi
    [[ $(image_id "$image") == "$candidate" ]]
    old_alias=$(image_id "$legacy")
    if [[ -n $old_alias && ( $old_alias == "$source_id" || $old_alias == "$candidate" ) ]]; then
        docker image rm --no-prune "$legacy" || echo "Retained in-use tag $legacy" >&2
    fi
    retire_image "$previous"
    echo "Ready $image"
}
