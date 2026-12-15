#!/usr/bin/env bash
# Install the complete Linux/amd64 image and apply the offline runner delta.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
mode=${1:---install}
case "$mode" in
    --container) exec bash "$here/update_session.sh" "$@" ;;
    --install|--download-only|--offline) ;;
    *) echo "Usage: bash install.sh [--download-only|--offline|--container [final_demo]]" >&2; exit 2 ;;
esac
(( $# <= 1 )) || exit 2
tag=geopilot-pace-834ec60bd
source "$here/image.sh"
url=https://github.com/pineapple3544/RouterTLN/releases/download/$tag
cache=${PACE_CACHE:-"$here/image-parts"}

if [[ $mode != --download-only ]]; then
    docker info >/dev/null
    cd "$here"
    sha256sum -c --quiet SHA256SUMS
    select_pace
    if [[ -n $base ]]; then
        echo "Found $base, verifying without a download."
        prepare_pace
        publish_image install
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
cd "$here"
base=$legacy
prepare_pace
publish_image install
