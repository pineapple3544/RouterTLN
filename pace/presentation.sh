# Called inside publish_image, before changing the final tag.
matches_package() {
    docker run --rm -i --network none --pull=never --entrypoint python3 "$1" -c '
import json, sys
actual = json.load(open("/home/misys/.routertln-package"))
for ext in ("pdf", "pptx"):
    actual["media"].pop("final_presentation." + ext, None)
expected = json.load(sys.stdin)
if sys.argv[1]:
    expected["commit"] = sys.argv[1]
sys.exit(actual != expected)
' "${2:-}" <payload/package.json
}

with_presentation() (
    set -euo pipefail
    local dir stage doc edition=public
    dir=$(mktemp -d)
    stage="geopilot-staging:docs-${dir##*.}"
    stage=${stage,,}
    trap 'rm -rf -- "$dir"; if [[ $(image_id "$stage") == "$candidate" ]]; then docker image rm --no-prune "$stage" >/dev/null || true; fi' EXIT
    if [[ -n ${PACE_SUBMISSION_ZIP:-} ]]; then
        python3 - "$PACE_SUBMISSION_ZIP" "$dir" <<'PY'
from pathlib import Path
from zipfile import ZipFile
import sys
with ZipFile(sys.argv[1]) as z:
    for ext in ("pdf", "pptx"):
        name = "final_presentation." + ext
        if z.namelist().count(name) != 1 or z.getinfo(name).file_size > 16000000:
            raise SystemExit("Unexpected submission ZIP")
        (Path(sys.argv[2]) / name).write_bytes(z.read(name))
PY
        cp submission.sha256 "$dir/presentation.sha256"
        edition=submission
    else
        cp presentation/final_presentation.{pdf,pptx} "$dir/"
        (cd "$dir" && sha256sum final_presentation.{pdf,pptx} >presentation.sha256)
    fi
    (cd "$dir" && sha256sum -c presentation.sha256 >&2)
    if docker run --rm --network none --pull=never --entrypoint test "$candidate" -e /home/misys/final_presentation.pdf; then
        doc=$(image_hash "$candidate" /home/misys/presentation.sha256)
        if [[ $doc == "$(sha256sum submission.sha256 | cut -d' ' -f1)" ]]; then
            echo "$candidate"
            exit 0
        fi
        if [[ $doc != "$(cd presentation && sha256sum final_presentation.{pdf,pptx} | sha256sum | cut -d' ' -f1)" ]]; then
            echo 'Unrecognized presentation. Keeping the installed image.' >&2
            exit 1
        fi
        if [[ $edition == public ]]; then echo "$candidate"; exit 0; fi
    fi
    [[ -z $(image_id "$stage") ]] || exit 1
    docker tag "$candidate" "$stage"
    tar -cf - Presentation.Dockerfile repack_readme.py -C "$dir" \
        final_presentation.pdf final_presentation.pptx presentation.sha256 |
        docker build --network none --pull=false -q --build-arg "BASE=$stage" -f Presentation.Dockerfile -
)

check_presentation() {
    local sha
    docker run --rm --network none --pull=never "$candidate" --check-submission
    docker run --rm --network none --pull=never --entrypoint bash "$candidate" -euo pipefail -c '
        cd /home/misys
        sha256sum -c presentation.sha256
        line=$(LC_ALL=C awk "/^__ROUTERTLN_ARCHIVE__$/ {print NR+1; exit}" install_final_demo.sh)
        tmp=$(mktemp -d)
        tail -n +"$line" install_final_demo.sh | tar -xf - -C "$tmp" final_presentation.pdf final_presentation.pptx presentation.sha256 package.json
        cmp .routertln-package "$tmp/package.json"
        cmp presentation.sha256 "$tmp/presentation.sha256"
        cd "$tmp"
        sha256sum -c --quiet presentation.sha256
    '
    sha=$(image_hash "$candidate" /home/misys/presentation.sha256)
    if [[ $sha == "$(sha256sum submission.sha256 | cut -d' ' -f1)" ]]; then
        echo "Presentation: submission"
    else
        [[ -z ${PACE_SUBMISSION_ZIP:-} && $sha == "$(cd presentation && sha256sum final_presentation.{pdf,pptx} | sha256sum | cut -d' ' -f1)" ]] || return 1
        echo "Presentation: public (anonymous). For grading, run bash update_presentation.sh /path/to/GeoPilot-submission.zip"
    fi
}
