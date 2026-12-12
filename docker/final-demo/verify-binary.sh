#!/usr/bin/env bash
# Run in the course image, after sourcing the two ROS setup files.
set -euo pipefail
exe=${1:?expected the controller path}
elf=$(cuobjdump -lelf "$exe")
ptx=$(cuobjdump -lptx "$exe")
libs=$(ldd "$exe")
printf '%s\n%s\n' "$elf" "$ptx"
if ! grep -Fq '.sm_89.cubin' <<<"$elf" || ! grep -Fq '.sm_89.ptx' <<<"$ptx"; then
    echo "Expected native SM 89 and forward-compatible compute_89 PTX" >&2
    exit 1
fi
if grep -E 'not found|libtorch|libc10' <<<"$libs"; then
    echo "Missing dependency or unexpected neural-network runtime" >&2
    exit 1
fi
sha256sum "$exe"
