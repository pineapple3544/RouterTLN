# Hardcoding and ground-truth audit (v3, `main` at `ebd1e7a`)

The final evaluation penalizes ground truth (GT) while driving and per-section hardcoding (waypoint indices or coordinates). This file records how the driving code was checked and what was found. It replaces the audit of the earlier `23fa886` code.

## Scope

Every file the final controller (`el_controller`, `mode=scenario`, hybrid `tracker`) is built from: `src/node.cpp`, `src/scenario_driver.cpp`, `src/scenario_plan.cu`, `src/path_reuse.cpp`, `src/path_residual_geometry.cpp`, `src/path_residual_model.cpp`, `src/core.cpp`, `src/policy.cpp` and all of `include/el/*.hpp` (6,144 lines).

## Ground truth

- `src/node.cpp` has one subscription: `/scan` (`sensor_msgs/LaserScan`). It publishes `/drive` and `/el/status`. No other source file in the controller creates a subscription.
- The pose comes from `include/el/scan_localizer.hpp`, which matches each scan to the static Berlin map.
- `/car_state/odom_GT` is read only by the race_manager scorer and by the observer in `scripts/official_berlin_trial.py`, which judge laps, collisions and stops. Neither feeds the controller.

## Hardcoding sweep

Searches over the files in scope (commands below), with every hit read in context:

| Pattern | Hits | Verdict |
|---|---|---|
| Waypoint index literals (`points[N]`, `index == N`, `n > N`, ...) | 2 | Size checks: map cell count limit (`n > 16000000`) and a residual-model input length (`n > 34`). Not positions |
| Seed-like or long numeric literals (7+ digits) | 4 | `pi`, a nanosecond conversion, the map size limit, and a teacher RNG seed used only in training code |
| `berlin` | 2 | Default paths: `/workspace/maps/berlin` and the (disabled) path-residual checkpoint |
| x/y compared with a literal | 0 | |
| Station or progress compared with a literal (metres along the track) | 0 | |
| Parameters named section / sector / segment / zone | 1 | `sim_section_speed_profile`: default `false`, not set by the final configuration |

## Things to explain if asked

- **Per-waypoint data is computed, not typed in.** The visibility atlas (`atlas_for` in `src/scenario_driver.cpp`) is built at start-up from the waypoints and the occupancy map. Obstacle observations and the path cache are filled while driving and cleared when the lap changes.
- **`maps/berlin/router.yaml`** holds map-wide values only (`race_checkpoint`, `avoid_lookahead_scale`, `race_speed_scale`). They apply to the whole lap, not to a section.
- **`road_region()`** (`include/el/scenarios.hpp`) labels a point "straight", "transition" or "corner" from its curvature. The thresholds are curvature values, so they apply anywhere on any map.
- **The final configuration is the same for 1, 3 and 5 obstacles** (`run_demo.sh`, step 4).

## Reproduce

```bash
F="src/node.cpp src/scenario_driver.cpp src/scenario_plan.cu src/path_reuse.cpp src/path_residual_geometry.cpp src/path_residual_model.cpp src/core.cpp src/policy.cpp include/el/*.hpp"
grep -noE 'create_subscription<[^>]*>\("[^"]*"' src/*.cpp
grep -nE '(points|wpnts|waypoints?)\[[0-9]+\]|\b(n|idx|index|waypoint|wp|nearest|closest)[A-Za-z_]*\s*(==|<=|>=|<|>)\s*[0-9]{2,}' $F
grep -nE '[0-9]{7,}' $F
grep -ni berlin $F
grep -nE '\.(x|y)\s*(<|>|<=|>=)\s*-?[0-9]+\.[0-9]+' $F
grep -nE '(\.s|station|progress[a-z_]*|_s_m|\bs)\s*(<|>|<=|>=|==)\s*[0-9]+(\.[0-9]+)?f?\b' $F
grep -noE '"[a-z_]*(sector|section|segment|zone|corner)[a-z_]*"' $F
```

A grep sweep can miss a constant written in an unusual form, so the table lists what was checked rather than claiming a proof.
