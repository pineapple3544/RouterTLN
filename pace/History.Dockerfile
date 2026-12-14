ARG BASE
FROM ${BASE}
USER root
WORKDIR /home/misys
RUN --network=none --mount=type=bind,target=/tmp/update /bin/bash -euo pipefail -c '\
    install -m644 /tmp/update/payload/git_commit_history_branches.txt .; \
    python3 -B /tmp/update/repack_readme.py --history < README.md | tar -xf -'
USER misys
