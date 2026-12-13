"""Compare verified Berlin builds on matching modes, stages, counts and seeds."""
import argparse
import csv
import io
import json
import statistics
from pathlib import Path

import stability_report
import stress_panel


# read 함수는 KN_Yeon 담당 (Git 이력 기준)
def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


# index 함수는 KN_Yeon 담당 (Git 이력 기준)
def index(folder):
    stability_report.export(folder, True)
    results = {}
    for mode in ('regular', *stress_panel.MODES):
        root = folder / mode
        for n in stress_panel.STAGES:
            for row in read(root / f'stage{n}.json')['rows']:
                key = mode, n, row['count'], row['seed']
                if key in results:
                    raise ValueError(f'Duplicate trial {key}')
                results[key] = row
    return results


# compare_inputs 함수는 KN_Yeon 담당 (Git 이력 기준)
def compare_inputs(before, after):
    for mode in ('regular', *stress_panel.MODES):
        old, new = (read(d / mode / 'manifest.json') for d in (before, after))
        if old.get('plan_sha256') != new.get('plan_sha256'):
            raise ValueError(f'Different stress plans for {mode}')
        for k in stress_panel.COUNTS:
            a, b = (m if mode == 'regular' else m['inputs'][str(k)] for m in (old, new))
            for field in ('settings', 'archive', 'simulator', 'stages', 'lidar_noise',
                          'noise_script', 'waypoints'):
                if a[field] != b[field]:
                    raise ValueError(f'Different {field} for {mode} obs{k}')


# paired_rows 함수는 KN_Yeon 담당 (Git 이력 기준)
def paired_rows(before, after):
    compare_inputs(before, after)
    old, new = index(before), index(after)
    extras = {key for key in new if key not in old}
    if (not old.keys() <= new.keys() or len(old) != 142 or len(extras) != 20
            or any(m not in stress_panel.MODES or n != 10 or k != 1 for m, n, k, _ in extras)):
        raise ValueError('Expected the 142 archived trials and 20 new hard one-obstacle trials')
    for mode, stage, count, seed in sorted(old):
        key = (mode, stage, count, seed)
        a, b = old[key], new[key]
        x, y = a['laps'], b['laps']
        if len(x) != 10 or len(y) != 10 or not (a['completed'] and b['completed']):
            raise ValueError(f'Incomplete pair {key}')
        yield dict(mode=mode, stage=stage, requested_obstacles=count, seed=seed,
                   same_counts=a['actual_counts'] == b['actual_counts'],
                   previous_count_sequence=' '.join(map(str, a['actual_counts'])),
                   lidar_count_sequence=' '.join(map(str, b['actual_counts'])),
                   previous_laps=len(x), lidar_laps=len(y),
                   lidar_first_laps=len(b.get('first_attempt', b)['laps']),
                   lidar_retried='first_attempt' in b,
                   previous_fastest_s=min(x), lidar_fastest_s=min(y),
                   previous_mean_s=statistics.mean(x), lidar_mean_s=statistics.mean(y),
                   delta_mean_s=round(statistics.mean(y) - statistics.mean(x), 6),
                   previous_slowest_s=max(x), lidar_slowest_s=max(y),
                   previous_compute_ms=round(a['compute_ms'], 6), lidar_compute_ms=round(b['compute_ms'], 6),
                   previous_race_sha256=a['race_sha256'], lidar_race_sha256=b['race_sha256'])


# groups 함수는 KN_Yeon 담당 (Git 이력 기준)
def groups(pairs):
    for mode in ('regular', *stress_panel.MODES):
        for k in stress_panel.COUNTS:
            rows = [r for r in pairs if r['mode'] == mode and r['requested_obstacles'] == k]
            x = statistics.mean(r['previous_mean_s'] for r in rows)
            y = statistics.mean(r['lidar_mean_s'] for r in rows)
            yield dict(mode=mode, requested_obstacles=k, paired_runs=len(rows),
                       same_count_sequences=sum(r['same_counts'] for r in rows),
                       lidar_retries=sum(r['lidar_retried'] for r in rows),
                       previous_mean_s=round(x, 6), lidar_mean_s=round(y, 6),
                       delta_mean_s=round(y - x, 6),
                       faster_runs=sum(r['delta_mean_s'] < 0 for r in rows))


# emit 함수는 KN_Yeon 담당 (Git 이력 기준)
def emit(path, rows, verify):
    f = io.StringIO(newline='')
    writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    if verify:
        if path.read_text(encoding='utf-8') != f.getvalue():
            raise ValueError(f'Unexpected comparison in {path}')
    else:
        with path.open('x', encoding='utf-8', newline='') as dst:
            dst.write(f.getvalue())


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--previous', type=Path, default=Path(__file__).with_name('stable-noise'))
    parser.add_argument('--current', type=Path, default=Path(__file__).with_name('lidar-only'))
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    pairs = list(paired_rows(args.previous, args.current))
    emit(args.current / 'matched-runs.csv', pairs, args.verify)
    emit(args.current / 'matched-summary.csv', list(groups(pairs)), args.verify)
    print(f"Matched {len(pairs)} trials. Mean difference {statistics.mean(r['delta_mean_s'] for r in pairs):+.4f} s.")


if __name__ == '__main__':
    main()
