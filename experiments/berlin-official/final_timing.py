"""Recompute the telemetry table for completed, clean Berlin panels."""
import argparse
import csv
import json
import math
import statistics
from collections import Counter
from itertools import zip_longest
from pathlib import Path

import final_panel as panel


# distribution 함수는 KN_Yeon 담당 (Git 이력 기준)
def distribution(values):
    """Percentiles use the nearest rank without interpolation."""
    ordered = sorted(values)
    if not ordered or not all(map(math.isfinite, ordered)):
        raise ValueError("Empty or non-finite timing data")
    return dict(mean=statistics.mean(ordered), maximum=ordered[-1],
                **{f'p{x}': ordered[(x * len(ordered) + 99) // 100 - 1] for x in (50, 95, 99)})


# decisions 함수는 KN_Yeon 담당 (Git 이력 기준)
def decisions(control, scenario):
    """Pair each decision with its planner diagnostics by sequence and scan stamp."""
    previous = None
    for i, (row, state) in enumerate(zip_longest(csv.DictReader(control), csv.DictReader(scenario))):
        if (not row or not state or row['step'] != str(i) or state['step'] != row['step']
                or state['stamp'] != row['stamp']):
            raise ValueError(f'Logs out of sync at step {i}')
        ms = float(row['compute_ms'])
        age = float(row['scan_source_age_ms'])
        t = float(row['stamp']) + .001 * age
        if not (ms >= 0 and math.isfinite(t) and (previous is None or t > previous)):
            raise ValueError(f'Invalid decision timing at step {i}')
        withheld = row['valid'] == '0'
        if withheld and float(row['target_speed']) != 0:
            raise ValueError('Rejected command requested motion')
        learned_speed = float(state['race_learned_speed'])
        if int(state['residual_evaluated']) or not math.isfinite(learned_speed):
            raise ValueError('Unexpected residual or invalid controller output')
        interval = 1000 * (t - previous) if previous is not None else None
        yield ms, age, interval, row['reason'] if withheld else None, learned_speed >= 0
        previous = t


# drive_intervals 함수는 KN_Yeon 담당 (Git 이력 기준)
def drive_intervals(observations, messages):
    """External receiver intervals during the scored laps, including zero commands."""
    events = observations['lap_events']
    if [ev['lap'] for ev in events] != list(range(11)):
        raise ValueError('Expected start and 10 finish line crossings')
    begin, end = (int(events[i]['monotonic_s'] * 1e9) for i in (0, -1))
    previous = None
    for arrival_ns, _, _ in messages:
        if begin <= arrival_ns <= end:
            if previous is not None:
                if arrival_ns < previous:
                    raise ValueError('Drive receipt clock moved backwards')
                yield (arrival_ns - previous) / 1e6
            previous = arrival_ns


# gpu_requests 함수는 KN_Yeon 담당 (Git 이력 기준)
def gpu_requests(profile):
    """Sum CUDA event timings per planner request, including retries and optional work."""
    generation = None
    times = []
    optional_batches = 0
    for batch in csv.DictReader(profile):
        number = int(batch['generation'])
        elapsed = float(batch['kernel_ms'])
        extra = int(batch['optional'])
        if (number < 1 or (generation is not None and number < generation)
                or not math.isfinite(elapsed) or elapsed < 0 or extra not in (0, 1)
                or int(batch['candidates']) <= 0 or (number != generation and extra)):
            raise ValueError('Invalid GPU batch sequence or timing')
        if number != generation:
            if times:
                yield math.fsum(times), len(times), optional_batches
            generation = number
            times = []
            optional_batches = 0
        times.append(elapsed)
        optional_batches += extra
    if not times:
        raise ValueError('Empty GPU profile')
    yield math.fsum(times), len(times), optional_batches


# deployed_counts 함수는 KN_Yeon 담당 (Git 이력 기준)
def deployed_counts(observations, row, stress):
    """A verified stress draw may repeat the preceding pose array exactly."""
    if observations.get('pose_source') == 'scan_matching':
        panel.validate_lidar_graph(observations)
        # result() parsed the official spawner log after shutdown. The
        # stress audit independently matched all ordered IDs in that log.
        actual = row['actual_counts']
        if len(actual) != 10 or (stress and (row['verified_layouts'] != 10
                or actual != [row['count']]*10)):
            raise ValueError('Unverified spawner counts')
        return actual
    deployed = [len(layout['boxes']) for layout in observations['layouts'][:10]]
    if stress:
        # stress_panel.inspect_layout checked every lap's ordered IDs,
        # including consecutive repeats omitted from the pose stream.
        if (not deployed or row['verified_layouts'] != 10
                or any(k != row['count'] for k in deployed)):
            raise ValueError("Unverified stress layout")
        deployed = [row['count']]*10
    if deployed != row['actual_counts']:
        raise ValueError("Observer and race manager disagree")
    return deployed


# stage_timing 함수는 KN_Yeon 담당 (Git 이력 기준)
def stage_timing(directory, n):
    """Call after final_panel.verify has validated the panel and all file hashes."""
    report = json.loads((directory / f'stage{n}.json').read_text())
    manifest = json.loads((directory / 'manifest.json').read_text())
    stress = 'plan_sha256' in manifest
    executable = manifest['inputs']['1']['controller'] if stress else manifest['controller']
    tln_invocations = 0
    withheld = Counter()
    counts = Counter()
    laps, compute, ages, slow = [], [], [], []
    by_count = {}
    for k in (1, 3, 5):
        if stress and str(k) not in report['by_count']:
            continue
        seconds, durations, delays, intervals, exact = [], [], [], [], []
        receipts, gpu_times = [], []
        batches = optional = 0
        holds = 0
        for row in report['rows']:
            if row['count'] != k:
                continue
            run = (directory / str(k) / f"run-{k}-{row['seed']}" if stress
                   else directory / f"s{n}-{k}-{row['seed']}")
            drive = panel.selected_folder(run, row) / 'drive'
            obs = json.loads((drive / 'observations.json').read_text())
            deployed = deployed_counts(obs, row, stress)
            for actual, lap in zip(deployed, row['laps'], strict=True):
                counts[f'{k}->{actual}'] += 1
                seconds.append(lap)
                if actual == k:
                    exact.append(lap)
            slow.append(obs['longest_slow_s'])
            mode = 'CPU RaceTLN disabled, deterministic Avoid tracker, control residual disabled, path residual disabled'
            controller = (drive / 'controller.log').read_text()
            holds += controller.count('holding for fresh scan after')
            holds += controller.count('braking for fresh scan:')
            arrivals = json.loads((drive / 'sensor-arrivals.json').read_text())
            gaps = list(drive_intervals(obs, arrivals['drive']))
            if not gaps:
                raise ValueError(f'No observed drive intervals in {drive}')
            receipts.extend(gaps)
            with (drive / 'gpu.csv').open() as profile:
                for elapsed, count, extras in gpu_requests(profile):
                    gpu_times.append(elapsed)
                    batches += count
                    optional += extras
            if mode not in controller:
                raise ValueError(f'Cannot confirm tracker mode in {drive}')
            with (drive / 'control.csv').open() as f, (drive / 'control.csv.scenario.csv').open() as g:
                for ms, age, interval, reason, learned in decisions(f, g):
                    tln_invocations += learned
                    durations.append(ms)
                    delays.append(age)
                    if interval is not None:
                        intervals.append(interval)
                    if reason is not None:
                        withheld[reason] += 1
        by_count[k] = dict(laps=len(seconds), lap_s=distribution(seconds),
                           compute_ms=distribution(durations), scan_to_decision_ms=distribution(delays),
                           cycle_interval_ms=distribution(intervals),
                           drive_interval_ms=distribution(receipts), drive_intervals=len(receipts),
                           gpu_kernel_ms_per_request=distribution(gpu_times),
                           gpu_requests=len(gpu_times), gpu_batches=batches, gpu_optional_batches=optional,
                           localization_holds=holds, exact_count_laps=len(exact),
                           exact_count_mean_s=statistics.mean(exact) if exact else None)
        laps.extend(seconds)
        compute.extend(durations)
        ages.extend(delays)

    return dict(n=n, by_count=by_count, runs=len(report['rows']), laps=len(laps),
                lap_s=statistics.mean(laps), longest_lap_s=max(laps),
                compute_ms=distribution(compute), scan_to_decision_ms=distribution(ages),
                cycles=len(compute), withheld_by_reason=dict(withheld), over_25_ms=sum(x > 25 for x in compute),
                max_slow_s=max(slow), noisy_frames=sum(r['noisy_frames'] for r in report['rows']),
                deployed_by_request=dict(counts), controller=executable,
                settings=report['rows'][0]['settings_sha256'], tln_invocations=tln_invocations)


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--through', type=int, choices=(3, 5, 10), default=10)
    args = parser.parse_args()
    metadata = json.loads((args.directory / 'manifest.json').read_text())
    if 'plan_sha256' in metadata:
        import stress_panel
        if not stress_panel.process(args.directory, metadata['mode'], metadata,
                                    verify=True, through=args.through):
            raise ValueError('Unqualified stress stage')
    else:
        panel.verify(args.directory, args.through)
    metrics = [stage_timing(args.directory, n) for n in (3, 5, 10) if n <= args.through]
    target = args.directory / 'timing.json'
    target.write_text(json.dumps(metrics, indent=2) + '\n')
    print(f'Timing breakdown saved in {target}')


if __name__ == '__main__':
    main()
