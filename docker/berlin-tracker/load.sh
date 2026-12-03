#!/usr/bin/env bash
# Run on Linux or WSL with Docker already running.
set -euo pipefail
base=https://github.com/pineapple3544/RouterTLN/releases/download/berlin-tracker-9-offpath-v1
cache=${1:-"$PWD/.routertln-images/berlin-tracker-9-offpath-v1"}
mkdir -p "$cache"
cd "$cache"
curl -fsSL --retry 3 "$base/SHA256SUMS" -o SHA256SUMS
parts=()
while read -r digest file; do
    [[ $digest =~ ^[0-9a-f]{64}$ && $file =~ ^routertln-berlin-tracker-9\.tar\.gz\.part-[0-9]{3}$ ]] || exit 1
    if ! printf '%s  %s\n' "$digest" "$file" | sha256sum --check --status 2>/dev/null; then
        curl -fL --retry 3 "$base/$file" -o "$file.tmp"
        printf '%s  %s\n' "$digest" "$file.tmp" | sha256sum --check --status
        mv -- "$file.tmp" "$file"
    fi
    parts+=("$file")
done < SHA256SUMS
((${#parts[@]} > 0))
sha256sum -c SHA256SUMS
cat "${parts[@]}" | gzip -dc | docker load
