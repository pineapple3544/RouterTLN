FROM misys:forza_full
USER root
COPY --chmod=0755 install_final_demo.sh /home/misys/install_final_demo.sh
RUN bash /home/misys/install_final_demo.sh
USER misys
WORKDIR /home/misys
ENV HOME=/home/misys OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display
ENTRYPOINT ["/home/misys/run_demo.sh"]
CMD ["1", "2026"]
