#!/usr/bin/env bash
# Host utility for updating only the verified 74b2b26 demo. No host volumes.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
export LC_ALL=C
die(){ printf 'Update stopped. %s\n' "$*" >&2; exit 1; }
[[ $# == 0 ]] || die "Usage: bash upgrade.sh"
sha256sum -c SHA256SUMS
target=${DEMO_IMAGE:-misys:final_demo}
case "$target" in
    misys:final_demo|routertln:berlin-upgrade-test-*) ;;
    *) die 'Unset DEMO_IMAGE before installing.' ;;
esac
repo=${target%:*}
old=$(docker image inspect --format '{{.Id}}' "$target" 2>/dev/null) || die "Missing $target. Use the full image or build from misys:forza_full."
fingerprint=$(docker image inspect --format '{{json .RootFS.Layers}}' "$target" | sha256sum | cut -d' ' -f1)
new_code=d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6
package=74ee570a4b3a37ff386cec38523242cea61b00f72c1cde804b4d1f7a65ef884c
build_label=org.routertln.berlin.upgrade
check_demo() {
    local id=$1
    docker run --rm --pull=never --network none "$id" --check || return 1
    printf '%s  %s\n' "$new_code" /build/el_controller "$package" /home/misys/.routertln-package |
        docker run -i --rm --pull=never --network none --entrypoint sha256sum "$id" -c - || return 1
}
if [[ $fingerprint == 39b88a086142c83ae3dd8a56f9428c11de80abbc5fd58fca111162a64ece7bed ||
      $(docker image inspect --format '{{index .Config.Labels "org.routertln.berlin.upgrade"}}' "$target") == "$new_code" ]]; then
    check_demo "$old" || die 'Existing installation failed verification.'
    echo "$target already has this verified release."
    exit 0
fi
[[ $fingerprint == 2bdc7dbafefa453bdedc04792fb73d6c875d38f64d1ec1834ec2a0cd4da060b0 ]] ||
    die "Unrecognized demo $old. This update expects the original d0c8a8bf0d4f release. Use the full image. No image changed."
backup="$repo:final_demo-backup-${old:7:12}"
if existing=$(docker image inspect --format '{{.Id}}' "$backup" 2>/dev/null); then
    [[ $existing == "$old" ]] || die "Another image already uses $backup."
else
    docker tag "$old" "$backup"
fi
printf 'Previous image preserved as %s\n' "$backup"
iid_dir=$(mktemp -d)
trap 'rm -f -- "$iid_dir/id"; rmdir -- "$iid_dir"' EXIT
docker build --network=none --pull=false --build-arg "PREVIOUS=$backup" \
    --label "$build_label=$new_code" --iidfile "$iid_dir/id" .
built=$(cat "$iid_dir/id")
[[ $built =~ ^sha256:[0-9a-f]{64}$ ]] || die 'Missing image ID.'
check_demo "$built" || die 'The new image failed validation. The previous tag is unchanged.'
[[ $(docker image inspect --format '{{.Id}}' "$target") == "$old" ]] || die 'The selected image changed during the build.'
docker tag "$built" "$target"
printf 'Updated %s. Source e6e56d464. Rollback: docker tag %s %s\n' "$target" "$backup" "$target"
echo "Ready. Example: bash run.sh 5 2026 --rviz"
