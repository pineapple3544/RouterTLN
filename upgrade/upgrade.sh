#!/usr/bin/env bash
# Host utility for updating verified Berlin demos. No host volumes.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
export LC_ALL=C
# die 함수는 KN_Yeon 담당 (Git 이력 기준)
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
# Layer hashes vary between Docker builds. Identify the actual installed kit.
prior=$(docker run --rm --pull=never --network none --read-only --cap-drop=ALL \
    --security-opt=no-new-privileges --entrypoint /usr/bin/sha256sum \
    "$old" /home/misys/.routertln-package | cut -d' ' -f1) ||
    die 'Could not identify the previous RouterTLN release. No image changed.'
new_code=d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6
package=38e8d8ad871af2fc3f6e5198dc10296d1d7c4557068115e64f36dd301bbd6019
build_label=org.routertln.berlin.upgrade
# check_demo 함수는 KN_Yeon 담당 (Git 이력 기준)
check_demo() {
    local id=$1
    docker run --rm --pull=never --network none "$id" --check || return 1
    printf '%s  %s\n' "$new_code" /build/el_controller "$package" /home/misys/.routertln-package |
        docker run -i --rm --pull=never --network none --entrypoint sha256sum "$id" -c - || return 1
}
case "$prior" in
    "$package")
        check_demo "$old" || die 'Existing installation failed verification.'
        echo "$target already has this verified release."
        exit 0 ;;
    1d4febee237be3c4da1ad717df251018ed01416b41c8b27b5eca02abda0f589f|74ee570a4b3a37ff386cec38523242cea61b00f72c1cde804b4d1f7a65ef884c|044438a50e7e01759833c157e90e87fac043e565d890090fe99cd987de7f22cb|68fde0454b8c1f15cddc9ae9ec23d69f24f890669843db4cf96735459d1d8301|031061747fcc3aec7ca8ef7e7955466e5835e2bfb107cca8d736d728804088d9|08c0d62b25c2253eb9facb0fed9c78cbef2119bcfee606e7da58239ef4927719|620014cd1a727b0040547e79fc58ebacd80520a05c4662307af7345d8c29927d|2489f6403c67c1ae6584fc2ac0e5e9fbf0574400f816cd75d2189ab4176abe7e)
        docker run --rm --pull=never --network none "$old" --check ||
            die 'Previous installation failed verification. No image changed.' ;;
    *) die "Unrecognized demo $old. Expected 74b2b264, e6e56d464, a131254b0, c041c9db8, 1b9660b, 160be54, f158620 or cc76c43 without a PDF. No image changed." ;;
esac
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
    --label "$build_label=$package" --iidfile "$iid_dir/id" .
built=$(cat "$iid_dir/id")
[[ $built =~ ^sha256:[0-9a-f]{64}$ ]] || die 'Missing image ID.'
check_demo "$built" || die 'The new image failed validation. The previous tag is unchanged.'
[[ $(docker image inspect --format '{{.Id}}' "$target") == "$old" ]] || die 'The selected image changed during the build.'
docker tag "$built" "$target"
printf 'Updated %s. Source efac41635. Rollback: docker tag %s %s\n' "$target" "$backup" "$target"
echo "Ready. Example: bash run.sh 5 2026 --rviz-3d"
