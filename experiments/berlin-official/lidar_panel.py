"""Run the frozen noisy LiDAR image with up to four isolated simulators: 3, 5, 10 trials per group."""
import argparse
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from itertools import groupby
import shutil
import tempfile
from pathlib import Path
from threading import Lock

import final_panel as p
import final_timing
import stability_report
import stress_panel as stress

MODES = ('regular', *stress.MODES)
_settings_lock = Lock()


# tests 함수는 KN_Yeon 담당 (Git 이력 기준)
def tests(mode, n):
    if mode == 'regular':
        return [dict(mode=mode, count=k, seed=seed) for k, seed in p.cases(n)]
    return stress.cases(mode, n, full_pool=True)


# schedule 함수는 KN_Yeon 담당 (Git 이력 기준)
def schedule(n):
    """Run one count at a time; preserve the published order within each group."""
    for count in stress.COUNTS:
        for mode in MODES:
            yield from (case for case in tests(mode, n) if case['count'] == count)


# manifest 함수는 KN_Yeon 담당 (Git 이력 기준)
def manifest(path, mode):
    if mode == 'regular':
        return p.as_json(p.run_manifest(path/'el_controller', path/'settings'))
    return stress.manifest(path, mode)


# prepare 함수는 KN_Yeon 담당 (Git 이력 기준)
def prepare(root, tag, archive, resume, verify):
    if verify:
        return None
    if resume:
        with tempfile.TemporaryDirectory() as tmp:
            demo = p.DemoImage(tag, archive, Path(tmp))
            if stress.read(Path(tmp)/'deployment.json') != stress.read(root/'regular/deployment.json'):
                raise ValueError('A changed Docker image requires a new evaluation directory')
            return demo
    regular = root/'regular'
    root.mkdir(parents=True)
    regular.mkdir()
    demo = p.DemoImage(tag, archive, regular)
    p.unpack_settings(archive, regular/'settings')
    stress.save(regular/'manifest.json', manifest(regular, 'regular'))
    for mode in stress.MODES:
        directory = root/mode
        directory.mkdir()
        shutil.copy2(regular/'deployment.json', directory)
        stress.prepare(directory, mode, demo.binary, archive, demo)
    return demo


# check_inputs 함수는 KN_Yeon 담당 (Git 이력 기준)
def check_inputs(root):
    base = stress.read(root/'regular/manifest.json')
    installed = stress.read(root/'regular/deployment.json')
    stability_report.check_deployment(installed['files'], base)
    for mode in MODES:
        path = root/mode
        value = manifest(path, mode)
        if (stress.read(path/'deployment.json') != installed
                or stress.read(path/'manifest.json') != value):
            raise ValueError(f'Changed {mode} image, binary or inputs')
        if mode == 'regular':
            stability_report.check_input(value, base, mode)
        else:
            for k in stress.COUNTS:
                stability_report.check_input(value['inputs'][str(k)], base, mode, k)


# compare_or_save 함수는 KN_Yeon 담당 (Git 이력 기준)
def compare_or_save(path, value, verify):
    if verify or path.exists():
        if stress.read(path) != value:
            raise ValueError(f'Raw evidence differs from {path}')
    else:
        stress.save(path, value)


# record_attempt 함수는 KN_Yeon 담당 (Git 이력 기준)
def record_attempt(root, n, case, demo, verify, run, attempt):
    mode, k, seed = case['mode'], case['count'], case['seed']
    directory = root/mode
    regular = mode == 'regular'
    record = run.with_suffix('.json')
    if not verify and not record.exists():
        if run.exists():
            raise ValueError(f'Incomplete evidence; refusing to overwrite {run}')
        print(f'Begin {n=} {mode} obs{k} seed={seed} attempt={attempt}', flush=True)
        p.trial(run, run.parent/'el_controller', k, seed, demo, mode == 'continuous')
    row = p.result(run, k, seed)
    row['runtime'] = stress.read(run/'runtime.json')
    p.check_runtime(row['runtime'], stress.read(directory/'deployment.json')['image'])
    if not regular:
        row.update(verified_layouts=stress.inspect_layout(run, case), aim=case['aim'])
    compare_or_save(record, row, verify)
    settings = root/'settings.json'
    with _settings_lock:
        if not verify and not settings.exists():
            shutil.copy2(run/'drive/settings.json', settings)
        if row['settings_sha256'] != p.digest(settings):
            raise ValueError('Controller parameters have changed between trials')
    return row


# drive 함수는 KN_Yeon 담당 (Git 이력 기준)
def drive(root, n, case, demo, verify, retry_once=False):
    mode, k, seed = case['mode'], case['count'], case['seed']
    directory = root/mode
    regular = mode == 'regular'
    run = directory/f's{n}-{k}-{seed}' if regular else directory/str(k)/f'run-{k}-{seed}'
    retry = p.retry_folder(run)
    first = record_attempt(root, n, case, demo, verify, run, 1)
    have_retry = retry.exists() or retry.with_suffix('.json').exists()
    if first['completed']:
        if have_retry:
            raise ValueError(f'Unexpected retry after a clean finish: {run}')
        row = first
    else:
        if not (retry_once or (verify and have_retry)):
            raise ValueError(f"Failed {run}: {first['reason']}, {len(first['laps'])} laps")
        print(f"First attempt incomplete {run.name}: {len(first['laps'])} laps", flush=True)
        second = record_attempt(root, n, case, demo, verify, retry, 2)
        if not second['completed']:
            raise ValueError(f"Both attempts failed {run}: keep both records and restart the panel")
        row = dict(second, first_attempt=first)
    print(f"End {n=} {mode} obs{k} seed={seed} mean={p.summarize([row])['lap_s']:.4f} "
          f"control={row['compute_ms']:.3f} ms fits={row['fresh_fits']}", flush=True)
    return row


# stage 함수는 KN_Yeon 담당 (Git 이력 기준)
def stage(root, n, mode, rows, history, verify):
    ordered = [rows[mode, case['count'], case['seed']] for case in tests(mode, n)]
    report = (p.as_json(p.stage_report(ordered, n)) if mode == 'regular'
              else stress.report(mode, n, ordered, full_pool=True))
    directory = root/mode
    compare_or_save(directory/f'stage{n}.json', report, verify)
    history.append((n, ordered))
    if not verify:
        p.export_laps(directory, history)
    for k, group in report['by_count'].items():
        print(f"{n=} {mode} obs{k} {group['completed']}/{n} "
              f"mean={group['lap_s']:.5f} control={group['compute_ms']:.4f} ms", flush=True)
    if not report['passed']:
        return False
    timing = p.as_json(final_timing.stage_timing(directory, n))
    stability_report.check_sessions(ordered, timing)
    if timing['tln_invocations']:
        raise ValueError('Unexpected neural controller activity')
    compare_or_save(directory/f'timing{n}.json', timing, verify)
    return True


# compact 함수는 KN_Yeon 담당 (Git 이력 기준)
def compact(root, output):
    """Copy only verified summaries, never huge raw telemetry or executables."""
    stability_report.export(root, True)
    output.mkdir(parents=True)
    shutil.copy2(root/'settings.json', output/'settings.json')
    for mode in MODES:
        (output/mode).mkdir()
        names = ['deployment.json', 'manifest.json', 'timing.json', 'final-summary.csv',
                 'final-runs.csv', *(f'stage{n}.json' for n in stress.STAGES),
                 *(f'laps-{k}.csv' for k in stress.COUNTS)]
        for name in names:
            shutil.copy2(root/mode/name, output/mode/name)
    stability_report.export(output, False)
    stability_report.export(output, True)


# concurrent_cases 함수는 KN_Yeon 담당 (Git 이력 기준)
def concurrent_cases(cases, task, workers=2):
    """Finish the current obstacle count before starting another.

    Only submit the next draw when a slot is free. If any draw fails,
    keep all running logs, stop issuing work, and propagate the failure.
    """
    if workers not in (2, 3, 4):
        raise ValueError('Choose 2, 3 or 4 workers')
    with ThreadPoolExecutor(max_workers=workers) as pool:
        for _, group in groupby(cases, key=lambda case: case['count']):
            jobs = {}
            while True:
                while len(jobs) < workers:
                    case = next(group, None)
                    if case is None:
                        break
                    jobs[pool.submit(task, case)] = case
                if not jobs:
                    break
                done, _ = wait(jobs, return_when=FIRST_COMPLETED)
                for job in done:
                    yield jobs.pop(job), job.result()


# run 함수는 KN_Yeon 담당 (Git 이력 기준)
def run(root, demo, verify, through, jobs=1, retry_once=False):
    if jobs not in (1, 2, 3, 4):
        raise ValueError('Choose between one and four isolated simulators')
    history = {mode: [] for mode in MODES}
    for n in stress.STAGES:
        check_inputs(root)
        rows = {}

        # execute 함수는 KN_Yeon 담당 (Git 이력 기준)
        def execute(case):
            return drive(root, n, case, demo, verify, retry_once)

        if jobs > 1 and not verify:
            results = concurrent_cases(schedule(n), execute, jobs)
        else:
            results = ((case, execute(case)) for case in schedule(n))
        for case, row in results:
            key = case['mode'], case['count'], case['seed']
            rows[key] = row
        check_inputs(root)
        passed = [stage(root, n, mode, rows, history[mode], verify) for mode in MODES]
        if not all(passed):
            raise ValueError(f'Stage {n} did not pass. Do not advance or drop failed trials.')
        print(f'Passed {n} runs per group across all nine groups', flush=True)
        if n == through:
            break
    if through == 10:
        for mode in MODES:
            directory = root/mode
            data = [stress.read(directory/f'timing{n}.json') for n in stress.STAGES]
            compare_or_save(directory/'timing.json', data, verify)
        if not verify and not (root/'stages.csv').exists():
            stability_report.export(root, False)
        stability_report.export(root, True)


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--archive', type=Path, default=p.ROOT.parent/'final_setting.tar.gz')
    parser.add_argument('--demo-image', default='misys:final_demo')
    parser.add_argument('--through', type=int, choices=stress.STAGES, default=10)
    parser.add_argument('--jobs', type=int, choices=(1, 2, 3, 4), default=1,
                        help='Maximum simultaneous offline containers per obstacle count')
    parser.add_argument('--retry-once', action='store_true',
                        help='Allow one repeat of an incomplete race with the same image and seed; keep both')
    parser.add_argument('--compact', type=Path)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--resume', action='store_true')
    action.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    root = args.output.resolve()
    if args.through != 10 and args.compact:
        parser.error('Compact reports require all stages')
    demo = prepare(root, args.demo_image, args.archive.resolve(), args.resume, args.verify)
    run(root, demo, args.verify, args.through, args.jobs, args.retry_once)
    if args.compact:
        compact(root, args.compact.resolve())


if __name__ == '__main__':
    main()
