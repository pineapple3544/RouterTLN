"""Report scan receipt gaps, drive command gaps and actual overlap per Berlin run."""
import argparse
import csv
import io
import json
import statistics
from pathlib import Path

import final_panel
import final_timing
import lidar_panel as panel


# samples 함수는 KN_Yeon 담당 (Git 이력 기준)
def samples(raw):
    for n in panel.stress.STAGES:
        for test in panel.schedule(n):
            mode, k, seed = test['mode'], test['count'], test['seed']
            path = raw / mode
            run = (path / f's{n}-{k}-{seed}' if mode == 'regular'
                   else path / str(k) / f'run-{k}-{seed}')
            result = run.with_suffix('.json')
            if not result.exists():
                continue
            row = json.loads(result.read_text())
            retried = not row['completed']
            if retried:
                run = final_panel.retry_folder(run)
                result = run.with_suffix('.json')
                if not result.exists():
                    raise ValueError(f'Incomplete race {run}')
                row = json.loads(result.read_text())
                if not row['completed']:
                    raise ValueError(f'Incomplete retry {run}')
            drive = run / 'drive'
            obs = json.loads((drive / 'observations.json').read_text())
            data = json.loads((drive / 'sensor-arrivals.json').read_text())
            start, end = [obs['lap_events'][i]['monotonic_s'] for i in (0, -1)]
            report = dict(stage=n, mode=mode, requested_obstacles=k, seed=seed, attempt=2 if retried else 1,
                          duration_s=round(end-start, 5), mean_lap_s=statistics.mean(row['laps']),
                          mean_control_ms=round(row['compute_ms'], 5), over_25_ms=row['over_25_ms'])
            for name in ('scan', 'drive'):
                series = list(final_timing.drive_intervals(obs, data[name]))
                stats = final_timing.distribution(series)
                report[name + '_intervals'] = len(series)
                for field in ['mean', 'p99', 'maximum']:
                    report[f'{name}_{field}_ms'] = round(stats[field], 5)
                report[name + '_over_150ms'] = sum(gap > 150 for gap in series)
            report['verified_gap_recoveries'] = (drive / 'controller.log').read_text().count(
                'verified registration after')
            yield report, start, end


# collect 함수는 KN_Yeon 담당 (Git 이력 기준)
def collect(raw):
    all_runs = list(samples(raw))
    if not all_runs:
        raise ValueError('No completed runs')
    for info, begin, end in all_runs:
        others = [(max(begin, a), min(end, b)) for row, a, b in all_runs
                  if row is not info and a < end and b > begin]
        events = sorted(event for a, b in others for event in ((a, 1), (b, -1)))
        previous, overlap, active, peak = begin, 0., 1, 1
        for t, delta in events:
            if active > 1:
                overlap += t - previous
            active += delta
            peak = max(peak, active)
            previous = t
        if peak > 4:
            raise ValueError('More than four concurrent driving sessions')
        info['overlap_s'] = round(overlap, 5)
        info['peak_running'] = peak
        yield info


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw', type=Path)
    parser.add_argument('--csv', type=Path)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    rows = list(collect(args.raw))
    if args.csv:
        if len(rows) != 162:
            raise ValueError('Final timing table requires all 162 runs')
        buf = io.StringIO(newline='')
        writer = csv.DictWriter(buf, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
        if args.verify:
            if args.csv.read_text() != buf.getvalue():
                raise ValueError('Timing summary differs from logs')
        else:
            with args.csv.open('x', newline='') as f:
                f.write(buf.getvalue())
    print(f"{len(rows)} complete, {sum(r['overlap_s']>0 for r in rows)} with overlap,"
          f" {sum(r['verified_gap_recoveries'] for r in rows)} scan re-registrations")
    for name in ['scan', 'drive']:
        total = sum(r[name + '_intervals'] for r in rows)
        mean = sum(r[name + '_intervals'] * r[name + '_mean_ms'] for r in rows) / total
        biggest = max(r[name + '_maximum_ms'] for r in rows)
        over = sum(r[name + '_over_150ms'] for r in rows)
        print(f'{name} gap mean {mean:.3f} ms, maximum {biggest:.2f} ms, {over}/{total} above 150 ms')


if __name__ == '__main__':
    main()
