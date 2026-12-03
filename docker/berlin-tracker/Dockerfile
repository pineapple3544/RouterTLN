ARG RUNTIME_DEPS=ros:humble-ros-base-jammy
FROM ${RUNTIME_DEPS} AS deps
USER root
SHELL ["/bin/bash","-eo","pipefail","-c"]
RUN if [ ! -e /opt/ros/humble/lib/libackermann_msgs__rosidl_typesupport_cpp.so ]; then apt-get update && apt-get install -y --no-install-recommends ros-humble-ackermann-msgs curl unzip ca-certificates; fi && \
    if [ ! -f /opt/libtorch/lib/libtorch_cuda.so ]; then \
      curl -fL --retry 3 https://download.pytorch.org/libtorch/cu128/libtorch-shared-with-deps-2.9.1%2Bcu128.zip -o /tmp/libtorch.zip && \
      echo 'b052452965093db69f537b3cf376812d5acf6dca28819b20d28d7f0b171d7699  /tmp/libtorch.zip' | sha256sum -c - && \
      unzip -q /tmp/libtorch.zip -d /opt && rm /tmp/libtorch.zip; fi && \
    mkdir -p /runtime/opt/libtorch/lib && cp -a /opt/libtorch/lib/*.so* /runtime/opt/libtorch/lib/ && \
    cd /runtime/opt/libtorch/lib && ln -sf "$(basename "$(find . -maxdepth 1 -name 'libcudart-*.so.12' -print -quit)")" libcudart.so.12 && \
    cd / && dpkg -L ros-humble-ackermann-msgs | while read -r item; do if [ -f "$item" ]; then cp -a --parents "$item" /runtime/; fi; done
FROM ros:humble-ros-base-jammy
ENV LD_LIBRARY_PATH=/opt/libtorch/lib:/opt/ros/humble/lib NVIDIA_VISIBLE_DEVICES=all NVIDIA_DRIVER_CAPABILITIES=compute,utility OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=0
COPY --from=deps /runtime/ /
WORKDIR /workspace
COPY maps/berlin/ maps/berlin/
COPY models/v1.5/race.pt models/v1.5/race.pt
COPY docker/berlin-tracker/el_controller /build/el_controller.evaluated
COPY docker/berlin-tracker/el_controller.portable /build/el_controller
COPY experiments/berlin-official/noisy_scan.py experiments/berlin-official/noisy_scan.py
COPY docker/berlin-tracker/entrypoint.sh /usr/local/bin/berlin-tracker
RUN echo '86052e5a87cb96f2a86222f731c2d5b3c971e385488d65df51f163062a5dbb28  /build/el_controller.evaluated' | sha256sum -c - && echo 'c80bc765018753eae04cf549e8235e09fb85264a37ca5f1013e4d74244c6d044  /build/el_controller' | sha256sum -c - && chmod +x /build/el_controller.evaluated /build/el_controller /usr/local/bin/berlin-tracker
ENTRYPOINT ["/usr/local/bin/berlin-tracker"]
CMD ["drive"]
