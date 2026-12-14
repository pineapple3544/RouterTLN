#!/usr/bin/env bash
# Install the complete Linux/amd64 image and apply the offline runner delta.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
mode=${1:---install}
case "$mode" in
    --install|--download-only|--offline) ;;
    *) echo "Usage: bash install.sh [--download-only|--offline]" >&2; exit 2 ;;
esac
(( $# <= 1 )) || exit 2
tag=geopilot-pace-834ec60bd
image=geopilot:pace-834ec60bd
url=https://github.com/pineapple3544/RouterTLN/releases/download/$tag
controller=2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e
cache=${PACE_CACHE:-"$here/image-parts"}

check_runtime() {
    local result
    result=$(docker run --rm --network none --pull=never --entrypoint sha256sum "$image" /build/el_controller)
    [[ ${result%% *} == "$controller" ]] || { echo "Unexpected controller in $image" >&2; return 1; }
    bash "$here/update_session.sh"
    bash "$here/update_readme.sh" "$image"
    docker run --rm --network none --pull=never "$image" --check
    docker run --rm --network none --pull=never --gpus all --entrypoint nvidia-smi "$image" -L
    echo "Ready $image"
}

if [[ $mode != --download-only ]]; then
    docker info >/dev/null
    if docker image inspect "$image" >/dev/null 2>&1; then
        echo "Found $image, verifying without a download."
        check_runtime
        exit 0
    fi
fi
mkdir -p "$cache"
cd "$cache"
parts=()
while read -r hash file; do
    printf -v expected '%s.tar.part%02d' "$tag" "$((${#parts[@]} + 1))"
    [[ $file == "$expected" && $hash =~ ^[a-f0-9]{64}$ ]] || { echo "Invalid image.sha256" >&2; exit 1; }
    parts+=("$file")
    if [[ -f $file ]] && printf '%s  %s\n' "$hash" "$file" | sha256sum -c --status; then
        echo "$file: OK"
        continue
    fi
    if [[ $mode == --offline ]]; then echo "Missing or damaged: $file" >&2; exit 1; fi
    echo "Downloading $file"
    curl_args=(-fL --retry 5 --retry-delay 3 --connect-timeout 30 -o "$file.partial" "$url/$file")
    if ! curl -C - "${curl_args[@]}"; then
        curl "${curl_args[@]}"
    fi
    if ! printf '%s  %s\n' "$hash" "$file.partial" | sha256sum -c -; then
        echo "Checksum failed. Check your network and remove $cache/$file.partial before retrying." >&2
        exit 1
    fi
    mv -- "$file.partial" "$file"
done < "$here/image.sha256"
(( ${#parts[@]} == 10 )) || { echo "Incomplete image.sha256" >&2; exit 1; }
if [[ $mode == --download-only ]]; then echo "Copy the entire $here directory, including $cache"; exit 0; fi
cat -- "${parts[@]}" | docker image load
check_runtime
