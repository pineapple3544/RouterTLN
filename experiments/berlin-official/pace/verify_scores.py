"""Recompute the GeoPilot Pace results from saved CSV files on an offline PC.

Use Python 3.10 or newer. The original simulator logs stay on the benchmark
host. This checks consistency between the exported tables, not their origin.
"""
import csv
import json
import re
import statistics
import sys
from collections import defaultdict
from decimal import Decimal
from pathlib import Path


LABELS = {"일반": "regular", "첫 랩 고난도": "official", "매 랩 고난도": "continuous"}
# The reference image has the published means 9.92319, 10.85951 and 11.49239.
TARGETS = {1: Decimal("8.92319"), 3: Decimal("9.85951"), 5: Decimal("10.49239")}


# read 함수는 KN_Yeon 담당
def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


# check 함수는 KN_Yeon 담당
def check(condition, explanation):
    if not condition:
        raise ValueError(explanation)


# close 함수는 KN_Yeon 담당
def close(a, b, tolerance="0.000001"):
    check(abs(Decimal(str(a)) - Decimal(str(b))) <= Decimal(tolerance), f"{a} != {b}")


# group 함수는 KN_Yeon 담당
def group(row, count):
    return (int(row["stage"]), row["mode"], int(row[count]))


# trial 함수는 KN_Yeon 담당
def trial(row, count):
    return (*group(row, count), int(row["seed"]))


# unique 함수는 KN_Yeon 담당
def unique(rows, key):
    indexed = {key(row): row for row in rows}
    check(len(indexed) == len(rows), "Duplicate key in table")
    return indexed


# collected 함수는 KN_Yeon 담당
def collected(rows, count):
    by_seed = defaultdict(list)
    for row in rows:
        by_seed[trial(row, count)].append(row)
    return by_seed


# verify_session 함수는 KN_Yeon 담당
def verify_session(row):
    count = int(row["highest_lap_count"])
    check(re.fullmatch(r"[0-9a-f]{64}", row["race_sha256"]), "Invalid race result hash")
    check(0 <= count <= int(row["laps"]) <= 10, "Invalid session length")
    hits = int(row["wall_collisions"]) + int(row["obstacle_collisions"])
    check(hits == int(row["collisions"]), "Collision total differs from the breakdown")
    check(int(row["noisy_frames"]) > 0, "No noisy scans")
    if count:
        check(row["session"] and Decimal(row["best_lap_s"]) > 0, "Untimed session")
        if int(row["laps"]) == count:
            close(row["best_lap_s"], row["fastest_s"])
    else:
        check(not row["best_lap_s"], "Zero-lap run has a lap time")


# verify_trial 함수는 KN_Yeon 담당
def verify_trial(key, run, laps, records):
    attempts = sorted(records, key=lambda r: int(r["attempt"]))
    check([int(r["attempt"]) for r in attempts] in ([1], [1, 2]), key)
    for attempt in attempts:
        verify_session(attempt)
    for missed in attempts[:-1]:
        check(missed["selected"] == missed["completed"] == "0", key)
    last = attempts[-1]
    check(last["selected"] == last["completed"] == "1", key)
    check(last["collisions"] == last["teleports"] == "0", key)
    check(last["laps"] == last["highest_lap_count"] == "10", key)
    check(int(run["pace_attempt"]) == len(attempts), key)
    check(run["pace_first_laps"] == attempts[0]["laps"], key)
    check(run["pace_session"] == last["session"], key)
    check(sorted(int(row["lap"]) for row in laps) == list(range(1, 11)), key)
    for lap in laps:
        check(lap["pace_attempt"] == run["pace_attempt"], key)
        check(lap["before_attempt"] == run["before_attempt"], key)
        close(Decimal(lap["before_s"]) - Decimal(lap["pace_s"]), lap["saved_s"])
    for name in ("before", "pace"):
        times = [Decimal(row[name + "_s"]) for row in laps]
        check(min(times) > 0, key)
        close(statistics.mean(times), run[name + "_avg_s"])
        close(min(times), run[name + "_best_s"])
        close(max(times), run[name + "_worst_s"])
    close(last["mean_s"], run["pace_avg_s"])
    close(last["best_lap_s"], run["pace_best_s"])
    close(last["slowest_s"], run["pace_worst_s"])
    close(last["mean_compute_ms"], run["pace_mean_compute_ms"])


# verify_group 함수는 KN_Yeon 담당
def verify_group(key, record, comparison, seeds, times, attempts):
    n, mode, k = key
    cases = [t for t in seeds if t[:-1] == key]
    check(len(cases) == n, key)
    data = [lap for t in cases for lap in times[t]]
    current = [Decimal(row["pace_s"]) for row in data]
    prior = [Decimal(row["before_s"]) for row in data]
    exact = [Decimal(row["pace_s"]) for row in data if int(row["pace_count"]) == k]
    matched = [Decimal(row["saved_s"]) for row in data
               if int(row["pace_count"]) == k == int(row["before_count"])]
    mean_s = statistics.mean(current)
    close(statistics.mean(prior) - mean_s, comparison["saved_s"])
    close(statistics.mean(prior), comparison["before_mean_s"])
    close(mean_s, comparison["pace_mean_s"])
    close(mean_s, record["mean_lap_s"])
    close(min(current), record["fastest_lap_s"])
    close(max(current), record["slowest_lap_s"])
    close(min(current), comparison["pace_min_s"])
    close(max(current), comparison["pace_max_s"])
    check(len(exact) == int(record["exact_count_laps"]), key)
    check(len(matched) == int(comparison["matched_exact_laps"]), key)
    if exact:
        close(statistics.mean(exact), record["exact_count_mean_lap_s"])
    if matched:
        close(statistics.mean(matched), comparison["matched_exact_saved_s"])
    check(len(current) == 10 * n == int(record["valid_laps"]), key)
    total = sum(len(attempts[t]) for t in cases)
    first = sum(len(attempts[t]) == 1 for t in cases)
    check(int(record["runs"]) == int(record["completed_runs"]) == n, key)
    check(int(record["first_completed_runs"]) == int(comparison["pace_first_completed"]) == first, key)
    check(int(record["total_attempts"]) == total, key)
    close(record["completion_pct"], 100)
    close(record["first_completion_pct"], Decimal(100 * first) / n)
    close(record["all_attempts_completion_pct"], Decimal(100 * n) / total)
    close(record["mean_compute_ms"], comparison["pace_compute_ms"])
    limit = TARGETS[k] if mode == "regular" else Decimal("12.5")
    if n == 10 and mode == "regular":
        close(statistics.mean(prior), limit + 1)
    check(mean_s <= limit and 0 < Decimal(record["mean_compute_ms"]) <= 15, key)
    check(record["passed"] == "True", key)


# verify_first_scores 함수는 KN_Yeon 담당
def verify_first_scores(path, attempts):
    published = unique(read(path), lambda r: (
        int(r["단계"]), LABELS[r["조건"]], int(r["요청 장애물 수"]), int(r["시드"])
    ))
    check(set(published) == set(attempts), "Missing first-attempt result")
    fields = {
        "선택 세션": "session", "최고 연속 랩 수": "highest_lap_count",
        "같은 세션 최고 기록(초)": "best_lap_s", "10랩 완주": "completed",
        "충돌": "collisions", "벽 충돌": "wall_collisions", "장애물 충돌": "obstacle_collisions",
        "종료 사유": "result", "채점기 결과 SHA-256": "race_sha256",
    }
    for key, item in published.items():
        first = next(a for a in attempts[key] if a["attempt"] == "1")
        for name, field in fields.items():
            check(item[name] == first[field], f"{key} first-attempt mismatch in {field}")


# verify_scorecard 함수는 KN_Yeon 담당
def verify_scorecard(path, final, comparisons):
    card = unique(read(path), lambda r: (10, LABELS[r["조건"]], int(r["요청 장애물 수"])))
    check(set(card) == set(final), "Missing final row on scorecard")
    fields = {
        "최단(초)": "fastest_lap_s", "평균(초)": "mean_lap_s", "최장(초)": "slowest_lap_s",
        "최초 완주": "first_completed_runs", "재시도 반영 완주": "completed_runs",
        "배치 수": "runs", "총 시도": "total_attempts", "최초 완주율(%)": "first_completion_pct",
        "모든 시도 완주율(%)": "all_attempts_completion_pct", "제어 연산 평균(ms)": "mean_compute_ms",
        "요청 수 일치 랩": "exact_count_laps", "일치 랩 평균(초)": "exact_count_mean_lap_s",
    }
    paired = {
        "제출본 평균(초)": "before_mean_s", "평균 단축(초)": "saved_s",
        "양쪽 일치 랩": "matched_exact_laps", "양쪽 일치 단축(초)": "matched_exact_saved_s",
        "평균 개선 배치 수": "faster_seeds",
    }
    for key, row in card.items():
        for name, column in fields.items():
            close(row[name], final[key][column])
        for name, column in paired.items():
            close(row[name], comparisons[key][column])
        close(row["명령 간격 평균(ms)"], final[key]["mean_drive_interval_ms"], "0.000501")


# verify 함수는 KN_Yeon 담당
def verify(root, *, expect_card=True):
    meta = json.loads((root / "configuration.json").read_text())
    records = read(root / "attempts.csv")
    runs = read(root / "paired-runs.csv")
    laps = read(root / "paired-laps.csv")
    seeds = unique(runs, lambda row: trial(row, "requested"))
    times = collected(laps, "requested")
    attempts = collected(records, "requested_count")
    stages = unique(read(root / "stages.csv"), lambda r: group(r, "requested_obstacles"))
    final = unique(read(root / "final-summary.csv"), lambda r: group(r, "requested_obstacles"))
    comparisons = unique(read(root / "comparison.csv"), lambda r: group(r, "count"))
    expected = {(n, mode, k) for n in (3, 5, 10) for mode in LABELS.values() for k in TARGETS}
    check(set(stages) == set(comparisons) == expected, "Unexpected benchmark groups")
    check(set(final) == {g for g in expected if g[0] == 10}, "Unexpected final groups")
    check(len(runs) == 162 and len(laps) == 1620, "Unexpected sample size")
    check(set(seeds) == set(times) == set(attempts), "Missing seed, session or lap")
    check({r["controller_sha256"] for r in records} == {meta["controller"]}, "Controller changed")
    check({r["image"] for r in records} == {meta["tested_docker_id"]}, "Image changed")
    for key, run in seeds.items():
        verify_trial(key, run, times[key], attempts[key])
    for key, row in stages.items():
        verify_group(key, row, comparisons[key], seeds, times, attempts)
        if key in final:
            check(final[key] == row, key)
    if expect_card:
        verify_first_scores(root / "first-attempts.csv", attempts)
        verify_scorecard(root / "scorecard.csv", final, comparisons)
    print(f"Verified {len(stages)} groups, {len(seeds)} runs, {len(laps)} selected laps, "
          f"{len(records)} attempts and all {len(final)} final rows.")


if __name__ == "__main__":
    verify(Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent)
