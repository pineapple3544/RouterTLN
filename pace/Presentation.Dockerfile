ARG BASE
FROM ${BASE}
USER root
WORKDIR /home/misys
RUN --network=none --mount=type=bind,target=/tmp/update /bin/bash -euo pipefail -c '\
    install -m644 /tmp/update/final_presentation.* /tmp/update/presentation.sha256 .; \
    sha256sum -c presentation.sha256; \
    python3 -B /tmp/update/repack_readme.py --presentation < README.md | tar -xf -'
USER misys
RUN --network=none bash run_demo.sh --check-submission
