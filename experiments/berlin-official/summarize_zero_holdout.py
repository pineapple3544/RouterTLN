"""Summarize the preregistered Berlin zero-delta trials without replacing failures."""
import argparse
import bisect
import csv
from functools import lru_cache
import json
import math
from statistics import mean
from pathlib import Path

from summarize_path_residual import measure


def stationary_samples(obs):
    samples = obs.get("pose_samples", [])
    poses = obs["poses"]
    if len(samples) != len(poses):
        raise ValueError("missing odometry diagnostics")
    moving = False
    stopped = []
    for i, (a, b) in enumerate(zip(poses, poses[1:])):
        dt = b[0] - a[0]
        if dt <= 0:
            continue
        speed = math.hypot(b[1]-a[1], b[2]-a[2]) / dt
        if moving and speed < .01:
            stopped.append(dict(time=b[0], interval_s=dt, displacement_m=speed*dt,
                                source_dt_s=samples[i+1][0]-samples[i][0],
                                velocity_before=samples[i][1], velocity_after=samples[i+1][1]))
        moving = moving or speed > .12
    return stopped


def distinct_source_stop(obs):
    """Measure motion only between different simulator odometry updates."""
    previous = None
    moving, stationary, maximum = False, 0., 0.
    repeated = 0
    for pose, (stamp, speed) in zip(obs["poses"], obs["pose_samples"], strict=True):
        _, x, y = pose
        if previous is not None:
            last_stamp, px, py, old_speed = previous
            if stamp == last_stamp and (x, y, speed) == (px, py, old_speed):
                repeated += 1
                continue
            dt = stamp-last_stamp
            if dt <= 0:
                return None, repeated
            velocity = math.hypot(x-px, y-py)/dt
            stationary = stationary+dt if moving and velocity<.01 else 0.
            maximum = max(maximum, stationary)
            moving = moving or velocity>.12
        previous = (stamp, x, y, speed)
    return maximum, repeated


def exit_timings(obs, points):
    """Observer-only section times between 0.5 and 3 m past isolated boxes."""
    length = points[-1]["s_m"]
    xy = [(p["x_m"], p["y_m"]) for p in points]
    n = len(xy)-1

    @lru_cache(maxsize=8000)
    def neighbors(ix, iy):
        x, y = .2*ix, .2*iy
        j = min(range(n), key=lambda i: (xy[i][0]-x)**2 + (xy[i][1]-y)**2)
        return [(j+k) % n for k in range(-3, 4)]

    def station(x, y):
        best, pos = math.inf, 0.
        for j in neighbors(round(x/.2), round(y/.2)):
            ax, ay = xy[j]
            dx, dy = xy[j+1][0]-ax, xy[j+1][1]-ay
            u = min(1., max(0., ((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy)))
            error = (x-ax-u*dx)**2 + (y-ay-u*dy)**2
            if error < best:
                pos = points[j]["s_m"] + u*(points[j+1]["s_m"]-points[j]["s_m"])
                best = error
        return pos

    layouts = obs["layouts"]
    samples = [(t, station(x,y)) for t,x,y in obs["poses"]]
    times = [a for a,_ in samples]
    result = {}
    for i, layout in enumerate(layouts):
        begin = bisect.bisect_left(times, layout["t"])
        end = bisect.bisect_left(times, layouts[i+1]["t"]) if i+1 < len(layouts) else len(times)
        obstacles = [station(box[0],box[1]) for box in layout["boxes"]]
        for j, box in enumerate(obstacles):
            if any((other-box) % length < 7. for k,other in enumerate(obstacles) if k!=j):
                continue
            crossings = {}
            for (t0,s0),(t1,s1) in zip(samples[begin:end-1], samples[begin+1:end]):
                ds = (s1-s0+length/2) % length-length/2
                if not 0 < ds < 1 or not 0 < t1-t0 < .2:
                    continue
                for offset in (.5,3.):
                    dist = (box+offset-s0) % length
                    if dist <= ds and offset not in crossings:
                        crossings[offset] = t0 + (t1-t0)*dist/ds
            if len(crossings)==2 and crossings[3.] > crossings[.5]:
                result[f"{i}/{j}"] = crossings[3.]-crossings[.5]
    return result


def audit_exit_ticks(obs, ticks):
    """Compare requests with official obstacle locations and independent odometry offline."""
    poses = obs["poses"]
    pose_times = [p[0] for p in poses]
    layouts = obs["layouts"]
    layout_times = [row["t"] for row in layouts]
    counts = {"behind_within_3_6m": 0, "near_but_ahead": 0, "no_near_box": 0, "unavailable": 0}
    for tick in ticks:
        t = float(tick["stamp"])
        i = bisect.bisect_right(pose_times, t)-1
        layout = bisect.bisect_right(layout_times, t)-1
        if i < 0 or i+1 >= len(poses) or layout < 0:
            counts["unavailable"] += 1
            continue
        a, b = poses[i:i+2]
        dt, dx, dy = b[0]-a[0], b[1]-a[1], b[2]-a[2]
        if not 0 < dt < .2 or math.hypot(dx,dy) < .001:
            counts["unavailable"] += 1
            continue
        u = (t-a[0])/dt
        x,y = a[1]+u*dx,a[2]+u*dy
        nearby = [(x-bx,y-by) for bx,by,*_ in layouts[layout]["boxes"] if math.hypot(x-bx,y-by) <= 3.6]
        if any(ox*dx+oy*dy > 0 for ox,oy in nearby):
            counts["behind_within_3_6m"] += 1
        elif nearby:
            counts["near_but_ahead"] += 1
        else:
            counts["no_near_box"] += 1
    return counts


def summarize(root):
    manifest = json.loads(Path(__file__).with_name("zero-holdout-seeds.json").read_text())
    results, layouts = {}, {}
    points = json.loads((Path(__file__).resolve().parents[2]/"maps/berlin/global_waypoints.json").read_text())["global_traj_wpnts_iqp"]["wpnts"]
    for arm in sorted(root.iterdir()):
        if not arm.is_dir():
            continue
        for case in manifest["cases"]:
            key = f"{case['seed']}-{case['obstacles']}"
            folder = arm / key
            if not folder.is_dir():
                continue
            if not (folder / "observations.json").exists():
                results.setdefault(arm.name, {})[key] = {"status": "missing observations"}
                continue
            obs = json.loads((folder / "observations.json").read_text())
            settings = json.loads((folder / "settings.json").read_text())
            assert settings["apply_path_delta"] is False and settings["residual_checkpoint"] == ""
            assert settings["max_speed"] == manifest["max_speed_mps"] and settings["deadline_ms"] == 25
            files = json.loads((folder / "artifacts.json").read_text())
            assert files["seed"] == case["seed"] and files["obstacle_count"] == case["obstacles"]
            row = measure(folder)
            source_stop, duplicates = distinct_source_stop(obs)
            row["longest_distinct_source_stationary_s"] = source_stop
            row["repeated_odometry_updates"] = duplicates
            row["distinct_source_passed"] = bool(row["passed"] and row["compute_over25"] == 0 and source_stop == 0)
            row["passed"] = bool(row["passed"] and row["compute_over25"] == 0
                                 and row.get("longest_sampled_stationary_s") == 0)
            row["artifacts"] = files["files"]
            lap_times = {v["lap"]:v["t"] for v in obs["lap_events"]}
            row["layout_delay_s"] = {i:layout["t"]-lap_times[i] for i,layout in enumerate(obs["layouts"]) if i>0 and i in lap_times}
            row["actual_obstacle_counts"] = [len(x["boxes"]) for x in obs["layouts"]]
            stops = stationary_samples(obs)
            row["stationary_pairs"] = len(stops)
            row["stationary_examples"] = stops[:3]
            row["exit_sections_s"] = exit_timings(obs, points)
            with (folder/"control.csv.scenario.csv").open() as stream:
                ticks = list(csv.DictReader(stream))
            applied = [r for r in ticks if float(r.get("exit_increment") or 0) > .001]
            row["requested_exit_ticks"] = len(applied)
            row["exit_trigger_audit"] = audit_exit_ticks(obs, applied)
            row["delivered_exit_ticks"] = sum(r["reason"] == "scenario_race_tln" and
                abs(float(r["final_speed"])-float(r["desired_speed"])) < .001 for r in applied)
            row["join_changes"] = sum(r.get("join_changed") == "1" for r in ticks)
            row["verify_track_join"] = settings.get("scenario_verify_track_join", False)
            row["exit_reaccel"] = settings.get("scenario_exit_reaccel", False)
            results.setdefault(arm.name, {})[key] = row
            layouts.setdefault(key, {})[arm.name] = [x["boxes"] for x in obs["layouts"]]
    pairs = {}
    for key, arms in layouts.items():
        for name, boxes in arms.items():
            if name == "baseline" or "baseline" not in arms:
                continue
            n = min(len(boxes), len(arms["baseline"]))
            if boxes[:n] != arms["baseline"][:n]:
                raise ValueError(f"layout mismatch: {key}/{name}")
            pairs[f"{key}/{name}"] = n
    summary = {}
    for name, rows in results.items():
        completed = [v for v in rows.values() if "passed" in v]
        passed = [v for v in completed if v["passed"]]
        summary[name] = dict(evaluated=len(completed), passed=len(passed),
            mean_best_s=mean(r["best_s"] for r in passed) if passed else None,
            mean_lap_s=mean(r["mean_clean_lap_s"] for r in passed) if passed else None)
    paired = {}
    for key, on in results.get("isolated", {}).items():
        off = results.get("final-off", {}).get(key, {})
        if "artifacts" not in off or "artifacts" not in on:
            continue
        if off["artifacts"] != on["artifacts"] or not off["verify_track_join"] or not on["verify_track_join"] or off["exit_reaccel"] or not on["exit_reaccel"]:
            raise ValueError(f"incorrect paired configurations for {key}")
        if not (on["passed"] and off["passed"]):
            continue
        sections = sorted(set(off["exit_sections_s"]) & set(on["exit_sections_s"]))
        paired[key] = dict(best_delta_s=on["best_s"]-off["best_s"],
            mean_lap_delta_s=on["mean_clean_lap_s"]-off["mean_clean_lap_s"],
            matched_exits=len(sections),
            exit_delta_s=mean(on["exit_sections_s"][k]-off["exit_sections_s"][k] for k in sections) if sections else None)
    return dict(manifest=manifest, runs=results, matching_layout_counts=pairs,
                summary=summary, final_on_minus_off=paired)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(summarize(args.root), indent=2)+"\n")
