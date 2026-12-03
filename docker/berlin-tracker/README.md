# Berlin tracker runtime

The release ships an offline-loadable linux/amd64 Docker image. Run `bash docker/berlin-tracker/load.sh` from the repository, then start the official simulator and controller with the command in the top-level README. The simulator is supplied separately with the course.

## Rebuild the image

Place the two executables from the same GitHub Release in this directory, then run the following from the repository root. The recipe checks both SHA-256 hashes. Use the default public dependencies or supply a prepared LibTorch 2.9.1+cu128 development image with `--build-arg RUNTIME_DEPS=el-migration:el-native-dev`.

```bash
base=https://github.com/pineapple3544/RouterTLN/releases/download/berlin-tracker-9-offpath-v1
for exe in el_controller el_controller.portable; do
  curl -fL "$base/$exe" -o "docker/berlin-tracker/$exe" || exit 1
done
docker build -f docker/berlin-tracker/Dockerfile -t routertln:berlin-tracker-9-offpath-v1 .
```

The portable executable uses the repository's Release CMake target `el_controller` and `-DCMAKE_CUDA_ARCHITECTURES='75-real;80-real;86-real;89-real;90-real;120'`. The original evaluated executable uses architecture 120. Both use CPU RaceTLN inference and the CUDA scenario planner. The NVIDIA driver must support the CUDA 12.8 runtime and the target GPU. Only the local GPU was tested.

To attach only the driver to an existing ROS simulation, substitute the simulator container name for `SIM`. The example assumes domain 0.

```bash
docker run --rm --gpus all --network container:SIM --ipc container:SIM \
  -e ROS_DOMAIN_ID=0 routertln:berlin-tracker-9-offpath-v1 drive
```
