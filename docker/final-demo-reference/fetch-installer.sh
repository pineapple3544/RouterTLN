#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
base=https://github.com/pineapple3544/RouterTLN/releases/download/final-demo-reference-v1
name=install_final_demo.sh
check=$(awk -v file="$name" '$2 == file {print $1}' SHA256SUMS)
[[ ${#check} == 64 ]]
if [[ -f "$name" ]] && printf '%s  %s\n' "$check" "$name" | sha256sum -c -; then chmod +x "$name"; exit 0; fi
tmp=$(mktemp "./$name.XXXXXXXX")
trap 'rm -f -- "$tmp"' EXIT
for part in 00 01 02 03; do
    curl --fail --location --silent --show-error "$base/$name.part-$part" >> "$tmp"
done
printf '%s  %s\n' "$check" "$tmp" | sha256sum -c -
chmod +x "$tmp"
mv -- "$tmp" "$name"
