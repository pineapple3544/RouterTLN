# RTX 3080 Ti tests of the v3 controller

The evaluation PCs have an RTX 3080 (`sm_86`) and an i7-10700K. This checks that the final controller, installed by `install_final_demo.sh` into a fresh `misys:forza_full`, drives on a GPU of the same generation, not only on the RTX 5070 Ti it was developed on.

## 9.0 m/s release settings (2026-12-04)

Same PC and image, re-installed with `install_final_demo.sh` from `main` at `3ee5ac5` plus the `submission/final-demo` scripts (CTest 24/24 passed). Controller binary sha256 `ec59b2b8eb87140cb376f71c73c037b24e5119e0ad58d18ae4b4b7a02830232d`. `run_demo.sh` used the options of `experiments/berlin-official/run_release.py`: tracker, 9.0 m/s, adaptive compute, same-side pairs, smoothed entry/exit, competition window. "Noise" runs set `DEMO_NOISE=1`, which feeds the controller the team's evaluation lidar noise (`experiments/berlin-official/noisy_scan.py`, `/scan` remapped to `/evaluation/scan_noise`). Seed 2026, obstacles re-drawn every lap by the official race_manager.

| Obstacles | Lidar | Laps (conflict-free) | Best lap | Mean lap | Collisions | Driving time | Compute p99 / max | Cycles over 25 ms | Longest scan gap |
|---:|---|---:|---:|---:|---:|---:|---|---:|---:|
| 1 | clean | 10 | 11.07 s | 11.54 s | 0 | 115.4 s | 2.88 / 4.46 ms | 0 | 13.2 ms |
| 3 | clean | 10 | 12.02 s | 12.94 s | 0 | 129.4 s | 2.92 / 3.84 ms | 0 | 15.4 ms |
| 5 | clean | 10 | 12.01 s | 13.82 s | 0 | 138.2 s | 3.00 / 4.43 ms | 0 | 30.1 ms |
| 1 | noise | 10 | 11.39 s | 11.82 s | 0 | 118.2 s | 3.09 / 4.23 ms | 0 | 16.4 ms |
| 3 | noise | 10 | 11.77 s | 12.95 s | 0 | 129.5 s | 2.91 / 3.80 ms | 0 | 14.4 ms |
| 5 | noise | 10 | 12.29 s | 13.73 s | 0 | 137.4 s | 3.15 / 4.61 ms | 0 | 14.4 ms |

No run had a protective stop or time standing still. Against the 4.6 m/s runs below, best laps are 2.8–3.6 s faster while compute rose by about 1 ms, still far below the 25 ms deadline. With 5 obstacles, lap times spread from 12.0 to 15.6 s, the avoid sections that are still being tuned.


## 4.6 m/s settings (2026-12-03)

### Setup

| Item | Value |
|---|---|
| GPU / driver | RTX 3080 Ti 12 GB (`sm_86`), Windows driver 621.14 |
| Host | Windows 11, WSL2 Ubuntu 22.04, Docker Engine + NVIDIA Container Toolkit |
| Base image | `misys:forza_full` built from the course Dockerfile on 2026-12-03 (includes the official Berlin map, race_stack `a30af44`) |
| Code | `main` at `ebd1e7a`, installed with `install_final_demo.sh` (CUDA archs `86;120`, CTest 20/20 passed) |
| Controller binary | `el_controller` sha256 `34d212bf5fd2c31275e553a1cb422265d7b001f009573a7a37f9b870157e4fed` |
| Run command | `DEMO_HEADLESS=1 ~/run_demo.sh <1/3/5> 2026` (unmodified `race_manager_launch.xml map_name:=berlin seed:=2026`, stock gym bridge, `v3` tracker, 4.6 m/s) |

### Results (official race_manager scorer)

| Obstacles | Laps (conflict-free) | Best lap | Mean lap | Collisions | Run ended | Driving time |
|---:|---:|---:|---:|---:|---|---:|
| 1 | 10 | 14.16 s | 14.48 s | 0 | `ten_laps` | 144.9 s |
| 3 | 10 | 14.87 s | 15.58 s | 0 | `ten_laps` | 155.8 s |
| 5 | 10 | 15.61 s | 16.26 s | 0 | `ten_laps` | 162.6 s |

Obstacles were re-drawn by race_manager every lap. Timing health in all three runs:

| Obstacles | Control compute p99 / max | Cycles over 25 ms | Longest scan gap | Time standing still |
|---:|---|---:|---:|---:|
| 1 | 2.05 / 3.55 ms | 0 | 13.6 ms | 0 s |
| 3 | 1.94 / 3.35 ms | 0 | 22.8 ms | 0 s |
| 5 | 2.02 / 3.09 ms | 0 | 13.8 ms | 0 s |

### WSL clock problem (first attempt)

The first three runs on the same PC, same binary and same seed all stopped on `sensor_timeout` after 0–2 laps, with no collision and compute under 2 ms. Each had one LiDAR gap of 515–545 ms. The cause is the WSL clock issue documented in `experiments/berlin-official/clock-repair.md`: with systemd enabled in WSL, Ubuntu's `systemd-timesyncd` and Hyper-V's `chronyd` both adjust the clock. After

```bash
sudo systemctl disable --now systemd-timesyncd
```

the longest scan gap fell to 13.6–22.8 ms and all three runs completed 10 laps. Anyone testing under WSL needs this first. A native Ubuntu host, which the lab PCs are expected to be, does not have two time services adjusting the clock.

## Limits

- One seed (2026) per condition; this is a hardware/installation check, not a replacement for the 30-seed evaluation in `experiments/berlin-official/tracker-holdout30/`.
- The 3080 Ti is somewhat faster than the lab 3080, and this host CPU differs from the i7-10700K. Compute stayed below 5 ms in every run, far from the 25 ms deadline.
- Raw logs (race_result JSON, scorer log, controller CSV) were shared with the team; they are not committed because `runs/` is ignored.
