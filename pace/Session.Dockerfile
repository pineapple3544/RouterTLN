# Reuse the benchmarked controller, simulator, scorer, RViz and optional media.
ARG BASE=misys:final_demo
FROM ${BASE} AS guide
USER root
WORKDIR /home/misys
RUN --network=none --mount=type=bind,target=/tmp/update /bin/bash -euo pipefail -c 'python3 -B /tmp/update/repack_readme.py < /tmp/update/payload/README.md | tar -xf -'
USER misys

FROM ${BASE} AS session
USER misys
WORKDIR /home/misys
RUN --network=none --mount=type=bind,target=/tmp/update set -eu; \
    git -C RouterTLN fetch --no-tags /tmp/update/payload/session.bundle HEAD; \
    test "$(git -C RouterTLN rev-parse FETCH_HEAD)" = "$(python3 -c 'import json; print(json.load(open("/tmp/update/payload/package.json"))["commit"])')"; \
    git -C RouterTLN diff --exit-code HEAD FETCH_HEAD -- CMakeLists.txt src include maps scripts/course_rviz; \
    git -C RouterTLN merge --ff-only FETCH_HEAD; \
    git -C RouterTLN log --stat > /tmp/session-history.txt; \
    git -C RouterTLN -c pack.threads=2 bundle create /tmp/session-source.bundle HEAD
USER root
RUN --network=none --mount=type=bind,target=/tmp/update /bin/bash -euo pipefail -c '\
    install -m644 /tmp/session-history.txt git_commit_history.txt; \
    install -m644 /tmp/update/payload/final_demo.mp4 final_demo.mp4; \
    install -m644 /tmp/update/payload/package.json /tmp/session-package.json; \
    python3 -B /tmp/update/repack_readme.py --session < /tmp/update/payload/README.md | tar -xf -; \
    rm -f /tmp/session-source.bundle /tmp/session-history.txt /tmp/session-package.json'
USER misys
RUN --network=none bash run_demo.sh --check
