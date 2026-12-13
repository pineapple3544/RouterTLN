"""Replay locked Berlin layouts. Only the independent evaluator reads the case list."""
import argparse
import json
import math
import re
import shutil
import statistics
from decimal import Decimal, localcontext
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import final_panel as p

FILE = Path(__file__).with_name('stress_cases.json')
PLAN_SHA = '3a256b5e6b68a63b02c41f725e7dbdc6d9555568e0546b11a584e6ee410de51d'
CFG = 'utilities/nodes/race_manager/config/race_manager_params.yaml'
MODES = ('official', 'continuous')
STAGES = (3, 5, 10)
COUNTS = (1, 3, 5)
# The final expansion targets the two higher counts. All initial draws stay frozen.
SCHEDULE = {3: COUNTS, 5: COUNTS, 10: (3, 5)}
# Only the hard five-obstacle panels have a relaxed mean lap target.
LAP_LIMIT_S = {**p.LAP_LIMIT_S, 5: 12.5}


# read 함수는 KN_Yeon 담당 (Git 이력 기준)
def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


# save 함수는 KN_Yeon 담당 (Git 이력 기준)
def save(path, value):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')


if p.digest(FILE) != PLAN_SHA:
    raise ValueError('Stress case list has changed')
PLAN = read(FILE)


# cases 함수는 KN_Yeon 담당 (Git 이력 기준)
def cases(mode, n, *, full_pool=False):
    """Select the active groups in their original order. Retain the full input pool for integrity checks."""
    if mode not in MODES or n not in STAGES:
        raise ValueError('Expected one stress mode and stage 3, 5 or 10')
    buckets = [[t for t in PLAN['tests'] if (t['mode'], t['stage'], t['count']) == (mode, n, k)]
               for k in (COUNTS if full_pool else SCHEDULE[n])]
    if any(len(b) != n for b in buckets):
        raise ValueError('Incomplete stage')
    return [t for row in zip(*buckets) for t in row]


# final_stage 함수는 KN_Yeon 담당 (Git 이력 기준)
def final_stage(count):
    return max(n for n, counts in SCHEDULE.items() if count in counts)


# final_rows 함수는 KN_Yeon 담당 (Git 이력 기준)
def final_rows(stages):
    """Use the last evaluated stage of each group, without pooling across stages."""
    if [n for n, _ in stages] != list(STAGES):
        raise ValueError('Missing stress stage')
    return [r for n, rows in stages for r in rows if n == final_stage(r['count'])]


# adapt 함수는 KN_Yeon 담당 (Git 이력 기준)
def adapt(source, mode, count):
    """The sustained stress test changes only the copy of the recipe block."""
    if mode == 'official':
        return source
    if mode != 'continuous':
        raise ValueError('Unknown stress mode')
    text = source.decode()
    start = text.index('    recipes:')
    end = text.index('\nscorer:', start)
    specs = PLAN['continuous'][str(count)]
    block = '    recipes:\n' + ''.join(f"      - '{s}'\n" for s in specs)
    return (text[:start] + block + text[end:]).encode()


# inspect_layout 함수는 KN_Yeon 담당 (Git 이력 기준)
def inspect_layout(folder, test):
    """Post-run only. Match the official spawner's complete ordered draw log."""
    observations = read(folder/'drive/observations.json')
    layouts = observations.get('layouts')  # historical archives only
    events = {}
    for line in (folder/'race-manager.log').read_text().splitlines():
        match = re.search(r'lap (\d+) \[(.*?)\]: (\d+) obstacles', line)
        if not match or int(match[1]) >= 10:
            continue
        number = int(match[1])
        ids = re.findall(r'(s\d+d[+-]\d+t\d+)\[', line)
        event = [match[2], ids]
        if len(ids) != int(match[3]) or events.setdefault(number, event) != event:
            raise ValueError(f'Conflicting spawns on lap {number+1}')
    if not events or sorted(events) != list(range(len(events))):
        raise ValueError('Missing spawner record')
    index = -1
    previous = None
    for number in sorted(events):
        recipe, ids = events[number]
        if [recipe, ids] != test['draws'][number]:
            raise ValueError(f'Unexpected draw on lap {number+1}')
        if layouts is None:
            if observations.get('pose_source') != 'scan_matching':
                raise ValueError('Missing scan-only observer record')
            continue
        # Historical archives logged unchanged arrays only once.
        if ids != previous:
            previous = ids
            index += 1
        if index >= len(layouts):
            raise ValueError(f'Missing observation on lap {number+1}')
        for measured, key in zip(layouts[index]['boxes'], ids, strict=True):
            x, y, heading = PLAN['layouts'][key]
            error = math.remainder(2*math.atan2(*measured[2:])-heading, 2*math.pi)
            if not (math.dist(measured[:2], (x, y)) < 1e-5 and abs(error) < 1e-5):
                raise ValueError(f'Obstacle pose mismatch on lap {number+1}')
    return len(events)


# lap_deviation 함수는 KN_Yeon 담당 (Git 이력 기준)
def lap_deviation(laps):
    """Round once to binary64 even on the Python 3.10 course image."""
    with localcontext() as context:
        context.prec = 64
        return float(statistics.pstdev(Decimal(v) for v in laps))


# summarize 함수는 KN_Yeon 담당 (Git 이력 기준)
def summarize(rows):
    stats = p.summarize(rows)
    laps = sorted(v for r in rows for v in r['laps'])
    return dict(stats, fastest_s=min(laps, default=None), slowest_s=max(laps, default=None),
                p95_s=laps[math.ceil(.95*len(laps))-1] if laps else None,
                stdev_s=lap_deviation(laps) if laps else None)


# report 함수는 KN_Yeon 담당 (Git 이력 기준)
def report(mode, n, rows, *, full_pool=False):
    """Keep the previous published protocol reproducible. The LiDAR panel
    runs all three counts at every stage and uses inclusive 12.5 s gates."""
    counts = COUNTS if full_pool else SCHEDULE[n]
    if [(t['count'], t['seed']) for t in cases(mode, n, full_pool=full_pool)] != [(r['count'], r['seed']) for r in rows]:
        raise ValueError('Wrong order, missing case or unplanned seed')
    ok = len({r['settings_sha256'] for r in rows}) == 1
    for r in rows:
        ok &= bool(r['completed'] and r['noisy_frames'] and r['verified_layouts'] == 10
                   and not r['collisions'] and not r['teleports'] and len(r['laps']) == 10
                   and r['actual_counts'] == [r['count']]*10
                   and all(0 < value <= 180 for value in r['laps']))
    groups = {k: summarize([r for r in rows if r['count'] == k]) for k in counts}
    for k, s in groups.items():
        ok &= (s['runs'] == n and 100*s['completed'] >= 99*n
               and s['lap_s'] is not None
               and (s['lap_s'] <= 12.5 if full_pool else s['lap_s'] < LAP_LIMIT_S[k])
               and s['compute_ms'] is not None and s['compute_ms'] <= 15.)
    return p.as_json(dict(mode=mode, stage=n, summary=summarize(rows),
                          by_count=groups, passed=ok, rows=rows))


# manifest 함수는 KN_Yeon 담당 (Git 이력 기준)
def manifest(root, mode):
    data = dict(mode=mode, plan_sha256=PLAN_SHA, inputs={})
    for k in COUNTS:
        folder = root/str(k)
        values = p.run_manifest(folder/'el_controller', folder/'settings')
        # Bind all preselected seeds, including unused one-obstacle draws.
        values['stages'] = {n: [t['seed'] for t in cases(mode, n, full_pool=True)
                                if t['count'] == k] for n in STAGES}
        data['inputs'][k] = values
    if len({item['controller'] for item in data['inputs'].values()}) != 1:
        raise ValueError('All counts must use one binary')
    return p.as_json(data)


# prepare 함수는 KN_Yeon 담당 (Git 이력 기준)
def prepare(root, mode, binary, archive, demo=None):
    if not demo:
        root.mkdir(parents=True)
    for k in COUNTS:
        folder = root/str(k)
        folder.mkdir()
        shutil.copy2(demo.binary if demo else binary, folder/'el_controller')
        p.unpack_settings(archive, folder/'settings')
        cfg = folder/'settings'/CFG
        cfg.write_bytes(adapt(cfg.read_bytes(), mode, k))
    frozen = manifest(root, mode)
    save(root/'manifest.json', frozen)
    return frozen


# drive 함수는 KN_Yeon 담당 (Git 이력 기준)
def drive(root, case, verify=False, demo=None):
    count, seed = case['count'], case['seed']
    folder = root/str(count)
    run = folder/f'run-{count}-{seed}'
    if not verify:
        print(f"Start {case['mode']} {count} {seed}", flush=True)
        p.trial(run, folder/'el_controller', count, seed, demo, case['mode'] == 'continuous')
    row = p.result(run, count, seed)
    row['verified_layouts'] = inspect_layout(run, case)
    row['aim'] = case['aim']
    if not verify:
        save(run.with_suffix('.json'), row)
        print(f"End {seed} {row['reason']} {len(row['laps'])} laps {row['laps']}", flush=True)
    elif read(run.with_suffix('.json')) != row:
        raise ValueError(f'Raw results changed for {seed}')
    return row


# process 함수는 KN_Yeon 담당 (Git 이력 기준)
def process(root, mode, frozen, jobs=1, verify=False, through=10, demo=None, resume=False):
    stages = []
    settings = set()
    for n in STAGES:
        if manifest(root, mode) != frozen:
            raise ValueError('Inputs have changed')
        path = root/f'stage{n}.json'
        recorded = verify or (resume and path.exists())

        # run 함수는 KN_Yeon 담당 (Git 이력 기준)
        def run(test):
            k = test['count']
            output = root/str(k)/f"run-{k}-{test['seed']}"
            recheck = recorded or (resume and output.with_suffix('.json').exists())
            if resume and not recheck and output.exists():
                raise ValueError(f'Incomplete run, cannot reuse or overwrite {output}')
            return drive(root, test, recheck, demo)

        with ThreadPoolExecutor(max_workers=jobs) as pool:
            rows = list(pool.map(run, cases(mode, n)))
        settings.update(r['settings_sha256'] for r in rows)
        if len(settings) != 1 or manifest(root, mode) != frozen:
            raise ValueError('Controller, simulator settings or inputs changed during the panel')
        stage = report(mode, n, rows)
        stages.append((n, rows))
        final = final_rows(stages) if n == 10 else None
        if recorded:
            if read(path) != stage:
                raise ValueError(f'Changed stage {n}')
            for k in COUNTS:
                # A complete run may have more rows than a partial verification.
                actual = (root/f'laps-{k}.csv').read_bytes()
                expected = p.lap_csv(stages, k).encode()
                if actual != expected and (n == 10 or not actual.startswith(expected)):
                    raise ValueError(f'Changed lap records for {k}')
            if n == 10:
                for name, data in [('summary', p.final_summary_csv(final)), ('runs', p.final_runs_csv(final))]:
                    if (root/f'final-{name}.csv').read_bytes() != data.encode():
                        raise ValueError(f'Changed final {name}')
        else:
            save(path, stage)
            p.export_laps(root, stages, final=final)
        print(f"{mode} stage {n} passed={stage['passed']} {stage['by_count']}", flush=True)
        if not stage['passed']:
            return False
        if n == through:
            return True


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=MODES, help='stock recipes or sustained difficult recipes')
    parser.add_argument('output', type=Path)
    runtime = parser.add_mutually_exclusive_group()
    runtime.add_argument('--binary', type=Path, default=p.ROOT/'build/el_controller')
    runtime.add_argument('--demo-image', help='drive the installed controller in one offline container')
    parser.add_argument('--archive', type=Path, default=p.ROOT.parent/'final_setting.tar.gz')
    parser.add_argument('--jobs', type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument('--through', type=int, choices=STAGES, default=10)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--verify', action='store_true', help='recompute reports from existing logs')
    action.add_argument('--resume', action='store_true',
                        help='recheck existing results and continue with the same installed image')
    action.add_argument('--diagnose', type=int, nargs='+', metavar='SEED',
                        help='replay specific seeds separately from the gated panel')
    args = parser.parse_args()
    root = args.output.resolve()
    mode = args.mode
    demo = None
    if args.verify or args.resume:
        frozen = read(root/'manifest.json')
        if args.resume:
            if not args.demo_image:
                parser.error('--resume requires the original --demo-image')
            with tempfile.TemporaryDirectory() as tmp:
                demo = p.DemoImage(args.demo_image, args.archive, Path(tmp))
                if read(Path(tmp)/'deployment.json') != read(root/'deployment.json'):
                    raise ValueError('Cannot resume with a different deployment')
            demo.binary = root/'el_controller'
            if p.digest(demo.binary) != demo.controller:
                raise ValueError('Image and saved binary differ')
    else:
        if args.demo_image:
            root.mkdir(parents=True)
            demo = p.DemoImage(args.demo_image, args.archive, root)
        frozen = prepare(root, mode, args.binary, args.archive, demo)
    if args.diagnose:
        entries = {t['seed']: t for n in STAGES for t in cases(mode, n)}
        if len(args.diagnose) != len(set(args.diagnose)) or any(s not in entries for s in args.diagnose):
            parser.error('Expected unique seeds from the specified mode')
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            rows = list(pool.map(lambda s: drive(root, entries[s], demo=demo), args.diagnose))
        save(root/'diagnostics.json', dict(summary=summarize(rows), rows=rows))
        return
    if not process(root, mode, frozen, args.jobs, args.verify, args.through, demo, args.resume):
        raise SystemExit('Stage did not qualify')


if __name__ == '__main__':
    main()
