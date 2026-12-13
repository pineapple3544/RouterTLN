# Build a separate experimental image with no writable mount of a running system.
ARG BASE=misys:forza_full
FROM ${BASE}
USER root
ARG BASE
COPY --chmod=0755 install_final_demo.sh /home/misys/install_final_demo.sh
RUN set -eu; \
    if [ "$BASE" != "misys:forza_full" ]; then \
        cd /home/misys; \
        test "$(readlink /workspace)" = /home/misys/RouterTLN; \
        test "$(readlink run_demo.sh)" = /home/misys/RouterTLN/docker/final-demo/run_demo.sh; \
        test -d RouterTLN/.git && test ! -L RouterTLN; \
        case "$(sha256sum .routertln-package | cut -d' ' -f1)" in \
            1d4febee237be3c4da1ad717df251018ed01416b41c8b27b5eca02abda0f589f) controller=ebc67d0326ccea4e0fb426e93f1d36c83a1177a6adaeb1b6585632fcbe26323f ;; \
            74ee570a4b3a37ff386cec38523242cea61b00f72c1cde804b4d1f7a65ef884c|044438a50e7e01759833c157e90e87fac043e565d890090fe99cd987de7f22cb|68fde0454b8c1f15cddc9ae9ec23d69f24f890669843db4cf96735459d1d8301|031061747fcc3aec7ca8ef7e7955466e5835e2bfb107cca8d736d728804088d9|08c0d62b25c2253eb9facb0fed9c78cbef2119bcfee606e7da58239ef4927719|620014cd1a727b0040547e79fc58ebacd80520a05c4662307af7345d8c29927d|2489f6403c67c1ae6584fc2ac0e5e9fbf0574400f816cd75d2189ab4176abe7e|38e8d8ad871af2fc3f6e5198dc10296d1d7c4557068115e64f36dd301bbd6019) controller=d57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6 ;; \
            *) echo "Unrecognized demo. Use misys:forza_full or the saved Pace image." >&2; exit 1 ;; \
        esac; \
        echo "$controller  /build/el_controller" | sha256sum -c -; \
        unlink /workspace; unlink run_demo.sh; unlink /build/el_controller; \
        rm -rf -- /home/misys/RouterTLN; \
        test ! -e /home/misys/final_presentation.pdf; rm -f -- /home/misys/final_demo.mp4; \
    fi; \
    bash /home/misys/install_final_demo.sh
USER misys
WORKDIR /home/misys
ENV HOME=/home/misys OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display
ENTRYPOINT ["/home/misys/run_demo.sh"]
CMD ["1", "2026"]
