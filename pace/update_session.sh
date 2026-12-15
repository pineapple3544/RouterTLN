#!/usr/bin/env bash
# Update the existing checkout's viewer or use the original offline image installer.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
usage() {
    echo 'Usage: bash pace/update_session.sh [--offline | --container [final_demo]]' >&2
    exit 2
}
case ${1:---offline} in
    --offline)
        (( $# <= 1 )) || usage
        exec bash "$here/install.sh" --offline
        ;;
    --container)
        (( $# <= 2 )) || usage
        name=${2:-final_demo}
        [[ $name =~ ^[[:alnum:]][[:alnum:]_.-]*$ ]] || usage
        ;;
    *) usage ;;
esac

cd "$here/.."
sha256sum --quiet -c pace/container/SHA256SUMS
id=$(docker container inspect -f '{{.Id}}' "$name") ||
    { echo "Missing $name. To use a temporary container, run bash pace/run.sh 5 2026." >&2; exit 1; }
if [[ $(docker inspect -f '{{.State.Running}}' "$id") != true ]]; then
    # Do not accidentally start a simulation or an arbitrary command.
    meta=$(docker inspect -f '{{.Config.Image}} {{.HostConfig.NetworkMode}} {{.Path}} {{join .Args " "}}' "$id")
    case "$meta" in
        'misys:final_demo none sleep infinity'|'misys:final_demo none /usr/bin/sleep infinity'|\
        'misys:final_demo none bash '|'misys:final_demo none /bin/bash ')
            docker start "$id" >/dev/null ;;
        *) echo "Check the container command first, then start $name manually." >&2; exit 1 ;;
    esac
fi
bash "$here/container.sh" install "$name"
docker exec "$id" bash /home/misys/run_demo.sh --check-view
