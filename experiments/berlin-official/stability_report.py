"""Summarize three verified Berlin panels, with the final stage kept separate."""
import argparse
import csv
import io
import math
from collections import Counter
from pathlib import Path

import final_panel as p
import final_timing
import stress_panel as stress


# check_input 함수는 KN_Yeon 담당 (Git 이력 기준)
def check_input(item, base, mode, count=None):
    """Only the selected draws and the sustained-stress recipe may differ."""
    speed = p.SPEED if base.get('obstacle_size_source') == 'noisy_lidar_silhouette' else p.ARCHIVED_SPEED
    settings = base['settings'].copy()
    if mode == 'regular':
        stages = p.as_json({n: p.cases(n) for n in stress.STAGES})
    else:
        stages = {str(n): [t['seed'] for t in stress.cases(mode, n, full_pool=True)
                           if t['count'] == count]
                  for n in stress.STAGES}
        if mode == 'continuous':
            recipe = item['settings'][stress.CFG]
            if recipe == settings[stress.CFG]:
                raise ValueError('Missing sustained-stress recipe')
            settings[stress.CFG] = recipe
    if (item != dict(base, stages=stages, settings=settings)
            or settings.keys() != p.MOUNTS.keys() or item['simulator'] != p.panel.image
            or not item['lidar_noise'] or item['archive'] != p.ARCHIVE_SHA
            or item['max_speed_mps'] != speed):
        raise ValueError(f'Inconsistent {mode} evaluation inputs')


# check_deployment 함수는 KN_Yeon 담당 (Git 이력 기준)
def check_deployment(files, base):
    """Check the stock image inputs before any sustained-stress mount."""
    expected = {dest: base['settings'][source] for source, dest in p.MOUNTS.items()}
    expected.update({
        '/workspace/scripts/official_berlin_trial.py': base['invocation'],
        '/workspace/experiments/berlin-official/noisy_scan.py': base['noise_script'],
        '/workspace/maps/berlin/global_waypoints.json': base['waypoints'],
        '/build/el_controller': base['controller'],
    })
    if any(files.get(name) != value for name, value in expected.items()):
        raise ValueError('Installed files differ from the benchmark inputs')


# check_sessions 함수는 KN_Yeon 담당 (Git 이력 기준)
def check_sessions(rows, timing):
    """Reconcile the staged export with the published timing and score fields."""
    counts = Counter()
    for r in rows:
        laps = r['laps']
        if (not r['completed'] or r['session'] != 1 or r['reason'] != 'ten_laps'
                or r['highest_lap_count'] != 10 or len(laps) != 10 or r['best_lap_s'] != min(laps)
                or any(not math.isfinite(v) or v <= 0 for v in laps) or sum(laps) > 180.01
                or r['collisions'] or r['teleports'] or r['noisy_frames'] <= 0
                or r['cycles'] <= 0 or not 0 <= r['over_25_ms'] <= r['cycles']
                or not math.isclose(r['compute_sum_ms']/r['cycles'], r['compute_ms'])
                or len(r['actual_counts']) != 10
                or any(not 0 <= k <= r['count'] for k in r['actual_counts'])):
            raise ValueError(f"Inconsistent session for seed {r['seed']}")
        counts.update(f"{r['count']}->{k}" for k in r['actual_counts'])
    summary = p.summarize(rows)
    if (any(timing[key] != summary[key] for key in ('runs', 'laps', 'cycles', 'over_25_ms'))
            or timing['noisy_frames'] != sum(r['noisy_frames'] for r in rows)
            or timing['deployed_by_request'] != dict(counts)
            or timing['longest_lap_s'] != max(max(r['laps']) for r in rows)
            or not math.isclose(timing['lap_s'], summary['lap_s'])
            or not math.isclose(timing['compute_ms']['mean'], summary['compute_ms'])):
        raise ValueError('Timing and session reports disagree')


# records 함수는 KN_Yeon 담당 (Git 이력 기준)
def records(mode, n, rows, timing, *, full_pool=False):
    """Preserve the seed and lap of each extreme in the original CSV."""
    counts = stress.COUNTS if mode == 'regular' or full_pool else stress.SCHEDULE[n]
    if set(timing['by_count']) != {str(k) for k in counts}:
        raise ValueError('Unexpected timing groups')
    for row in csv.DictReader(io.StringIO(p.final_summary_csv(rows))):
        count = row['requested_obstacles']
        if int(count) not in counts:
            continue
        t = timing['by_count'][count]
        group = [r for r in rows if r['count'] == int(count)]
        laps = [v for r in group for v in r['laps']]
        dist = final_timing.distribution(laps)
        if (len(laps) != 10*n or len(laps) != t['laps'] or t['lap_s'] != dist
                or int(row['exact_count_laps']) != t['exact_count_laps']
                or not math.isclose(float(row['exact_count_mean_lap_s']), t['exact_count_mean_s'])
                or not math.isclose(float(row['mean_compute_ms']), t['compute_ms']['mean'])):
            raise ValueError(f'Inconsistent {mode} timing for stage {n}, {count} obstacles')
        limits = p.LAP_LIMIT_S if mode == 'regular' else stress.LAP_LIMIT_S
        gate = dict(mean_lap_limit_exclusive_s=limits[int(count)])
        if full_pool:
            regular = mode == 'regular'
            gate = dict(mean_lap_limit_s=limits[int(count)] if regular else 12.5,
                        mean_lap_inclusive=not regular, passed=True,
                        fresh_lidar_fits=sum(r['fresh_fits'] for r in group))
        yield dict(mode=mode, stage=n, **row, **gate,
                   stdev_lap_s=stress.lap_deviation(laps),
                   p95_lap_s=dist['p95'], p99_lap_s=dist['p99'],
                   p99_compute_ms=t['compute_ms']['p99'],
                   p95_drive_interval_ms=t['drive_interval_ms']['p95'],
                   mean_drive_interval_ms=t['drive_interval_ms']['mean'],
                   mean_scan_to_decision_ms=t['scan_to_decision_ms']['mean'],
                   mean_gpu_ms_per_request=t['gpu_kernel_ms_per_request']['mean'],
                   over_25_ms=sum(r['over_25_ms'] for r in group),
                   collisions=sum(r['collisions'] for r in group),
                   teleports=sum(r['teleports'] for r in group))


# panel_records 함수는 KN_Yeon 담당 (Git 이력 기준)
def panel_records(mode, root, base, settings):
    """Validate compact artifacts without requiring Docker or the original logs."""
    full_pool = base.get('obstacle_size_source') == 'noisy_lidar_silhouette'
    meta = stress.read(root/'manifest.json')
    if mode == 'regular':
        check_input(meta, base, mode)
    else:
        if meta['mode'] != mode or meta['plan_sha256'] != stress.PLAN_SHA:
            raise ValueError('Unexpected stress panel')
        for k in stress.COUNTS:
            check_input(meta['inputs'][str(k)], base, mode, k)
    stages = []
    timings = stress.read(root/'timing.json')
    for n, t in zip(stress.STAGES, timings, strict=True):
        stage = stress.read(root/f'stage{n}.json')
        rows = stage['rows']
        expected = (p.as_json(p.stage_report(rows, n)) if mode == 'regular'
                    else stress.report(mode, n, rows, full_pool=full_pool))
        if not expected['passed'] or expected != stage:
            raise ValueError(f'Invalid {mode} stage {n}')
        if full_pool and any(r['graph_samples'] != 3 or r['fresh_fits'] <= 0
                             or not 0 < r['median_side_m'] < math.inf
                             or not 0 <= r['median_fit_rms_m'] < math.inf
                             or len(r['boxes_sha256']) != 64 or len(r['telemetry_sha256']) != 64
                             for r in rows):
            raise ValueError('Missing scan graph or measurement evidence')
        if full_pool:
            image = stress.read(root/'deployment.json')['image']
            for row in rows:
                p.check_runtime(row.get('runtime'), image)
        check_sessions(rows, t)
        if (t['n'] != n or t['controller'] != base['controller'] or t['settings'] != settings
                or t['tln_invocations'] or any(r['settings_sha256'] != settings for r in rows)):
            raise ValueError(f'Mixed settings or unexpected telemetry in {mode} stage {n}')
        stages.append((n, rows))
        yield from records(mode, n, rows, t, full_pool=full_pool)
    for k in stress.COUNTS:
        if (root/f'laps-{k}.csv').read_text() != p.lap_csv(stages, k):
            raise ValueError(f'Changed lap export for {mode} with {k} obstacles')
    final = stages[-1][1] if mode == 'regular' or full_pool else stress.final_rows(stages)
    if ((root/'final-runs.csv').read_text() != p.final_runs_csv(final)
            or (root/'final-summary.csv').read_text() != p.final_summary_csv(final)):
        raise ValueError(f'Changed final CSV for {mode}')


# attempts_for 함수는 KN_Yeon 담당 (Git 이력 기준)
def attempts_for(row):
    """Check and expose the initial attempt as well as the selected session."""
    if 'first_attempt' in row:
        first = row['first_attempt']
        if ('first_attempt' in first or first['completed'] or not row['completed']
                or any(first[k] != row[k] for k in ('seed', 'count', 'runtime', 'settings_sha256'))
                or first['race_sha256'] == row['race_sha256']
                or first['telemetry_sha256'] == row['telemetry_sha256']
                or len(first['laps']) != len(first['actual_counts']) or len(first['laps']) > 10
                or any(not math.isfinite(t) or t <= 0 for t in first['laps'])
                or any(k < 0 or k > row['count'] for k in first['actual_counts'])
                or first['cycles'] <= 0 or first['noisy_frames'] <= 0
                or not math.isclose(first['compute_sum_ms']/first['cycles'], first['compute_ms'])
                or first['best_lap_s'] != min(first['laps'], default=None)):
            raise ValueError(f"Invalid first attempt or changed retry for seed {row['seed']}")
        yield first
    yield row


# include_attempts 함수는 KN_Yeon 담당 (Git 이력 기준)
def include_attempts(root, rows):
    """Attach first-attempt statistics without mixing laps from two attempts."""
    attempts = []
    for entry in rows:
        mode, n, k = entry['mode'], entry['stage'], int(entry['requested_obstacles'])
        stage = stress.read(root/mode/f'stage{n}.json')
        group = [r for r in stage['rows'] if r['count'] == k]
        firsts = []
        for selected in group:
            pair = list(attempts_for(selected))
            firsts.append(pair[0])
            for i, trial in enumerate(pair, 1):
                laps = trial['laps']
                attempts.append(dict(
                    mode=mode, stage=n, requested_obstacles=k, seed=trial['seed'],
                    attempt=i, selected=i == len(pair), completed=trial['completed'],
                    clean_laps=len(laps), reason=trial['reason'], session=trial['session'],
                    fastest_lap_s=min(laps, default=''),
                    mean_lap_s=math.fsum(laps)/len(laps) if laps else '',
                    slowest_lap_s=max(laps, default=''), mean_compute_ms=trial['compute_ms'],
                    collisions=trial['collisions'], teleports=trial['teleports'],
                    actual_obstacles=' '.join(map(str, trial['actual_counts'])),
                    lap_times_s=' '.join(map(str, laps)), image=trial['runtime']['image'],
                    settings_sha256=trial['settings_sha256'], race_sha256=trial['race_sha256'],
                    telemetry_sha256=trial['telemetry_sha256']))
        completed = sum(t['completed'] for t in firsts)
        retries = len(group)-completed
        initial = [lap for t in firsts for lap in t['laps']]
        entry.update(completion_basis="one_selected_session_per_seed", first_completed_runs=completed, first_completion_pct=100*completed/len(group),
                     first_completion_passed=100*completed >= 99*len(group),
                     first_valid_laps=len(initial),
                     first_mean_lap_s=math.fsum(initial)/len(initial) if initial else '',
                     retry_count=retries, total_attempts=len(group)+retries,
                     all_attempts_completion_pct=100*len(group)/(len(group)+retries))
    return attempts


# export 함수는 KN_Yeon 담당 (Git 이력 기준)
def export(root, verify):
    base = stress.read(root/'regular/manifest.json')
    deployments = [root/mode/'deployment.json' for mode in ('regular', *stress.MODES)]
    full_pool = base.get('obstacle_size_source') == 'noisy_lidar_silhouette'
    if full_pool and (base['controller_model'] is not None or not all(f.exists() for f in deployments)):
        raise ValueError('Missing frozen LiDAR deployment')
    if any(path.exists() for path in deployments):
        installed = stress.read(deployments[0])
        if any(stress.read(path) != installed for path in deployments[1:]):
            raise ValueError('Mixed Docker images')
        check_deployment(installed['files'], base)
    settings = p.digest(root/'settings.json')
    rows = [r for mode in ('regular', *stress.MODES)
            for r in panel_records(mode, root/mode, base, settings)]
    final = [r for r in rows if r['stage'] == (10 if r['mode'] == 'regular' or full_pool
             else stress.final_stage(int(r['requested_obstacles'])))]
    tables = [('stages', rows), ('final-summary', final)]
    # Historical and already recorded raw panels use the older two-table format.
    # A new compact LiDAR export always includes the audit table.
    if full_pool and (not verify or (root/'attempts.csv').exists()):
        tables.append(('attempts', include_attempts(root, rows)))
    for name, data in tables:
        stream = io.StringIO(newline='')
        writer = csv.DictWriter(stream, fieldnames=list(data[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(data)
        path = root/f'{name}.csv'
        if verify:
            if path.read_text() != stream.getvalue():
                raise ValueError(f'Changed summary {path}')
        else:
            with path.open('x', newline='') as f:
                f.write(stream.getvalue())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--verify', action='store_true', help='check the existing tables without writing')
    args = parser.parse_args()
    export(args.directory, args.verify)
    print('Checked the 3, 5 and 10 run stages for all three panels.')
