# Updating an immutable existing demo in an isolated build stage only.
ARG PREVIOUS=misys:final_demo-backup-d0c8a8bf0d4f
FROM ${PREVIOUS}
USER root
COPY --chmod=0755 install_final_demo.sh /home/misys/install_final_demo.sh
RUN set -eu; \
    cd /home/misys; \
    echo "1d4febee237be3c4da1ad717df251018ed01416b41c8b27b5eca02abda0f589f  .routertln-package" | sha256sum -c -; \
    echo "ebc67d0326ccea4e0fb426e93f1d36c83a1177a6adaeb1b6585632fcbe26323f  /build/el_controller" | sha256sum -c -; \
    echo "70c1a7316d23e7f2bad434261c7fd1529cb041a6f4926045c389da038cbcd58f  /home/misys/install_final_demo.sh" | sha256sum -c -; \
    test "$(readlink /workspace)" = /home/misys/RouterTLN; \
    test "$(readlink /home/misys/run_demo.sh)" = /home/misys/RouterTLN/docker/final-demo/run_demo.sh; \
    test -d /home/misys/RouterTLN/.git; \
    test ! -L /home/misys/RouterTLN; \
    test ! -e /home/misys/final_presentation.pdf; \
    unlink /workspace; \
    unlink /home/misys/run_demo.sh; \
    unlink /build/el_controller; \
    rm -rf -- /home/misys/RouterTLN; \
    bash /home/misys/install_final_demo.sh
USER misys
WORKDIR /home/misys
ENV HOME=/home/misys OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display
ENTRYPOINT ["/home/misys/run_demo.sh"]
CMD ["1", "2026"]
