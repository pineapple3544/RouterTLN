"""Berlin benchmark with the final race manager and perturbed LiDAR, on Linux/WSL."""
import argparse
import csv
import hashlib
import io
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import tarfile
import tempfile
from pathlib import Path

import pristine_panel as panel

ROOT = panel.repo
HERE = Path(__file__).resolve().parent
ARCHIVE_SHA = '261cfdabd44afb909d8901828b94cf36db66651fb43f18a10dcc7fda30ac342a'
ARCHIVED_SPEED = 7.5  # final-noise and stable-noise were measured at this cap
SPEED = 8.1
LAP_LIMIT_S = {1: 12.0, 3: 12.0, 5: 12.3}
SIM_CFG = panel.base + '/stack_master/config/SIM'
RACE = panel.base + '/install/race_manager'
MOUNTS = {
    'stack_master/config/SIM/sim.yaml': SIM_CFG + '/sim.yaml',
    'utilities/nodes/race_manager/config/race_manager_params.yaml':
        RACE + '/share/race_manager/config/race_manager_params.yaml',
    **{f'utilities/nodes/race_manager/race_manager/{name}.py':
       RACE + f'/lib/python3.10/site-packages/race_manager/{name}.py'
       for name in ('obstacle_spawner', 'scorer', 'report')},
}


# digest 함수는 KN_Yeon 담당 (Git 이력 기준)
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


# unpack_settings 함수는 KN_Yeon 담당 (Git 이력 기준)
def unpack_settings(archive, folder):
    if digest(archive) != ARCHIVE_SHA:
        raise ValueError('Unexpected final_setting.tar.gz checksum')
    with tarfile.open(archive, 'r:gz') as tar:
        for name in MOUNTS:
            member = tar.getmember(name)
            if not member.isfile():
                raise ValueError(name)
            # Write only the five expected regular files under a new run directory.
            dest = folder / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(tar.extractfile(member).read())


# cases 함수는 KN_Yeon 담당 (Git 이력 기준)
def cases(n):
    """Reuse the published nine seeds. The two expansions use disjoint draws."""
    if n not in (3, 5, 10):
        raise ValueError('stage must be 3, 5 or 10')
    if n == 3:
        starts = json.loads((HERE/'offpath9/starts.json').read_text())
        return [(x['count'], int(key)) for key, x in starts.items()]
    return [(count, int(hashlib.sha256(f'RouterTLN-final-{n}-{i}-{count}'.encode()).hexdigest()[:8], 16) >> 1)
            for i in range(n) for count in (1, 3, 5)]


# demo_mounts 함수는 KN_Yeon 담당 (Git 이력 기준)
def demo_mounts(settings, original, count, continuous):
    """No mounts on official draws. Only an exact locked recipe on sustained stress."""
    mounts = []
    for name, dest in MOUNTS.items():
        expected = original[name]
        if continuous and name.endswith('/race_manager_params.yaml'):
            import stress_panel
            expected = stress_panel.adapt(expected, 'continuous', count)
            mounts.extend(['-v', f'{settings/name}:{dest}:ro'])
        if (settings/name).read_bytes() != expected:
            raise ValueError(f'Unexpected input for the installed image: {name}')
    return mounts


# check_runtime 함수는 KN_Yeon 담당 (Git 이력 기준)
def check_runtime(runtime, image):
    """Review only the launch settings relevant to the fixed offline panel."""
    if (not re.fullmatch(r'sha256:[a-f0-9]{64}', image) or runtime != dict(
            image=image, network='none', cpuset='', cpu_quota=0, nano_cpus=0)):
        raise ValueError('Changed image, network enabled or CPU limit detected')


class DemoImage:
    """Pin the submitted image once and use its binary for the entire panel."""
    # __init__ 함수는 KN_Yeon 담당 (Git 이력 기준)
    def __init__(self, tag, archive, output):
        run = panel.docker
        image = run('image', 'inspect', '-f', '{{.Id}}', tag, stdout=subprocess.PIPE).stdout.decode().strip()
        if not re.fullmatch(r'sha256:[a-f0-9]{64}', image):
            raise ValueError('Expected a single local demo image')
        self.image = image
        common = ['--pull=never', '--network', 'none']
        with tempfile.TemporaryDirectory() as tmp:
            unpack_settings(archive, Path(tmp))
            self.original = {name: (Path(tmp)/name).read_bytes() for name in MOUNTS}
        run('run', '--rm', *common, image, '--check')
        files = ['scripts/official_berlin_trial.py', 'experiments/berlin-official/noisy_scan.py',
                 'maps/berlin/global_waypoints.json', 'maps/berlin/berlin.yaml', 'maps/berlin/berlin.png']
        data = run('run', '--rm', *common, '--entrypoint', 'sha256sum', image,
                   *['/workspace/'+f for f in files], *MOUNTS.values(),
                   '/build/el_controller', stdout=subprocess.PIPE).stdout.decode()
        actual = {name: sha for sha, name in (row.split() for row in data.splitlines())}
        if any(actual['/workspace/'+f] != digest(ROOT/f) for f in files) or any(
                actual[dest] != hashlib.sha256(self.original[src]).hexdigest()
                for src, dest in MOUNTS.items()):
            raise ValueError('Incompatible deployment or course files')
        self.controller = actual['/build/el_controller']
        self.binary = output/'el_controller'
        cid = run('create', *common, image, stdout=subprocess.PIPE).stdout.decode().strip()
        try:
            run('cp', cid+':/build/el_controller', str(self.binary))
        finally:
            run('rm', cid, stdout=subprocess.DEVNULL)
        if digest(self.binary) != self.controller:
            raise ValueError('Installed controller hash mismatch')
        (output/'deployment.json').write_text(json.dumps(dict(image=image, files=actual), indent=2))

    # trial 함수는 KN_Yeon 담당 (Git 이력 기준)
    def trial(self, folder, exe, count, seed, continuous):
        if digest(exe) != self.controller:
            raise ValueError('Controller changed during the panel')
        mounts = demo_mounts(folder.parent/'settings', self.original, count, continuous)
        run = panel.docker
        cid = run('create', '--pull=never', '--network', 'none', '--gpus', 'all', '--init',
                  '-e', 'ROUTERTLN_PANEL=1', *mounts, self.image, str(count), str(seed),
                  stdout=subprocess.PIPE).stdout.decode().strip()
        try:
            # Check the actual Docker configuration before the timer starts.
            # Don't keep host paths, environment variables or other metadata.
            fields = ('{"image":{{json .Image}},"network":{{json .HostConfig.NetworkMode}},'
                      '"cpuset":{{json .HostConfig.CpusetCpus}},'
                      '"cpu_quota":{{.HostConfig.CpuQuota}},"nano_cpus":{{.HostConfig.NanoCpus}}}')
            runtime = json.loads(run('inspect', '-f', fields, cid, stdout=subprocess.PIPE).stdout)
            check_runtime(runtime, self.image)
            (folder/'runtime.json').write_text(json.dumps(runtime, indent=2)+'\n')
            with (folder/'demo.log').open('wb') as log:
                run('start', '-a', cid, stdout=log, stderr=subprocess.STDOUT, timeout=360)
            code = run('inspect', '-f', '{{.State.ExitCode}}', cid, stdout=subprocess.PIPE)
            if code.stdout.strip() != b'0':
                raise RuntimeError(f'Failed installed run in {folder}')
        finally:
            run('stop', '-t', '22', cid, stdout=subprocess.DEVNULL)
            run('cp', cid+':/evidence/.', str(folder))
            run('rm', cid, stdout=subprocess.DEVNULL)


# retry_folder 함수는 KN_Yeon 담당 (Git 이력 기준)
def retry_folder(first):
    """A second trial never overwrites any part of the original recording."""
    return first.with_name(first.name + '-retry')


# selected_folder 함수는 KN_Yeon 담당 (Git 이력 기준)
def selected_folder(first, result):
    return retry_folder(first) if 'first_attempt' in result else first


# trial 함수는 KN_Yeon 담당 (Git 이력 기준)
def trial(folder, exe, count, seed, demo=None, continuous=False):
    folder.mkdir()
    if demo:
        demo.trial(folder, exe, count, seed, continuous)
        return
    sim = 'final-' + hashlib.sha256(str(folder).encode()).hexdigest()[:12]
    run = panel.docker
    user = f'{os.getuid()}:{os.getgid()}'
    mounts = []
    settings = folder.parent/'settings'
    for src, dest in MOUNTS.items():
        if not (settings/src).is_file():
            raise FileNotFoundError(settings/src)
        mounts.extend(['-v', f'{settings/src}:{dest}:ro'])
    common = ['-e', 'ROS_DOMAIN_ID=0', '-e', 'OMP_NUM_THREADS=1', '-e', 'OPENBLAS_NUM_THREADS=1',
              '-e', 'ROS_LOG_DIR=/tmp/ros-log', '-v', f'{folder}:/evidence']
    run('run', '-d', '--network', 'none', '--ipc', 'shareable', '--name', sim,
        *mounts, *common, '-v', f'{ROOT/"maps/berlin"}:{panel.maps}:ro',
        '--entrypoint', 'bash', panel.image, '-c', panel.setup +
        f'exec ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:={seed} '
        f'num_obstacles:={count} plot:=false log_dir:=/evidence', stdout=subprocess.DEVNULL)
    try:
        bridge = ('exec ros2 run f1tenth_gym_ros gym_bridge --ros-args -r __node:=bridge '
                  f'--params-file {SIM_CFG}/sim.yaml -p map_path:={panel.maps}/berlin.yaml '
                  f'-p sim_params:={SIM_CFG}/sim_params.yaml -p kb_teleop:=false')
        with (folder/'bridge.log').open('w') as log, (folder/'trial.log').open('w') as obs:
            proc = subprocess.Popen(['docker', 'exec', sim, 'bash', '-c', panel.setup+bridge],
                                    stdout=log, stderr=subprocess.STDOUT)
            try:
                command = ('cd /workspace && exec python3 scripts/official_berlin_trial.py '
                           f'v3 {count} /evidence/drive --seed {seed} --competition-window '
                           '--external-race-stack --hybrid-control tracker --verify-track-join '
                           '--transition-smoothing both --same-side-pairs on --adaptive-compute on '
                           f'--max-speed {SPEED} --lidar-noise --final-session')
                run('run', '--rm', '--gpus', 'all', '--network', f'container:{sim}',
                    '--ipc', f'container:{sim}', '--user', user, '-e', 'HOME=/tmp', *common,
                    '-v', f'{ROOT}:/workspace:ro', '-v', f'{exe}:/build/el_controller:ro',
                    '--entrypoint', 'bash', panel.dev, '-c', panel.setup+command,
                    stdout=obs, stderr=subprocess.STDOUT, timeout=340)
            finally:
                run('stop', '--signal', 'SIGINT', '--timeout', '15', sim, stdout=subprocess.DEVNULL)
                proc.wait(timeout=20)
    finally:
        with (folder/'race-manager.log').open('w') as log:
            run('logs', sim, stdout=log, stderr=subprocess.STDOUT)
        run('rm', sim, stdout=subprocess.DEVNULL)


# session_score 함수는 KN_Yeon 담당 (Git 이력 기준)
def session_score(race):
    """Pick the longest conflict-free session, using only its own best time."""
    clean = [lap for lap in race['laps']
             if lap['session'] and not lap['partial'] and not lap['total']]
    sessions = race['sessions']
    for session in sessions:
        times = [lap['time'] for lap in clean if lap['session'] == session['id']]
        if (len(times) != session['lap_count'] or min(times, default=None) != session['best_lap']
                or any(not math.isfinite(t) or t <= 0 for t in times)):
            raise ValueError('Inconsistent race-manager session')
    if len(clean) != sum(s['lap_count'] for s in sessions):
        raise ValueError('Lap outside the recorded sessions')
    best = max(sessions, key=lambda s: (s['lap_count'], -(s['best_lap'] or math.inf)),
               default=None)
    return clean, best


# validate_lidar_graph 함수는 KN_Yeon 담당 (Git 이력 기준)
def validate_lidar_graph(obs, *, require_display=False, noisy=True, manager_markers=False):
    """Reject a second drive source or any unexpected sensor/pose input."""
    if (obs.get('pose_source') != 'scan_matching' or 'layouts' in obs
            or len(obs.get('ros_graph', ())) != 3):
        raise ValueError('Missing scan-only telemetry or graph samples')
    # Older benchmark captures predate the mode field. Never infer the
    # requested path from the recorded graph itself.
    if obs.get('lidar_noise', True) is not noisy or (obs['noisy_scan_frames'] > 0) != noisy:
        raise ValueError('Unexpected LiDAR noise mode')
    expected = {
        'el_native_controller': {'/evaluation/scan_noise' if noisy else '/scan'},
        'external_trial_observer': {'/scan', '/drive', '/sim/lap_count'},
    }
    if noisy:
        expected['eval_lidar_noise'] = {'/scan'}
        expected['external_trial_observer'].add('/evaluation/scan_noise')
    for graph in obs['ros_graph']:
        if graph['drive_publishers'] != ['el_native_controller']:
            raise ValueError('Unexpected drive publisher')
        if graph['scan_publishers'] != (['eval_lidar_noise'] if noisy else []):
            raise ValueError('Unexpected noisy scan publisher')
        if not noisy:
            raw = graph.get('raw_scan_publishers', [])
            if len(raw) != 1 or 'eval_lidar_noise' in raw or 'eval_lidar_noise' in graph:
                raise ValueError('Expected a single official scan source')
        # Humble calls the process rviz2, but its graph node is usually
        # /rviz and TF is handled by a separate generated listener node.
        views = {'rviz', 'rviz2'} & graph.keys()
        listeners = [k for k in graph if k.startswith('transform_listener_impl_')]
        # Archived runs predate the manual tool. Audit it whenever present.
        if 'manual_relocalization' in graph:
            helper = graph['manual_relocalization']
            if (not views or set(helper['subscribed']) - {'/parameter_events'} != {'/initialpose'}
                    or set(helper['published']) - {'/parameter_events', '/rosout'}):
                raise ValueError('Unexpected manual reset inputs or outputs')
        if require_display or manager_markers or views or listeners:
            if len(views) != 1 or not listeners:
                raise ValueError('Missing display or TF listener provenance')
            display = set(graph[next(iter(views))]['subscribed'])
            required = {'/el/lidar_view', '/map'}
            sources = {'/map': ['map_server'], '/el/lidar_view': ['el_native_controller'],
                       '/el/display_tf': [], '/el/display_tf_static': []}
            if manager_markers:
                required.add('/sim/obstacles/markers')
                sources['/sim/obstacles/markers'] = ['obstacle_spawner']
            if not required <= display <= required | {'/map_updates', '/parameter_events'}:
                raise ValueError('Unexpected RViz inputs')
            for listener in listeners:
                channels = set(graph[listener]['subscribed']) - {'/parameter_events'}
                if channels != {'/el/display_tf', '/el/display_tf_static'}:
                    raise ValueError('Unexpected RViz TF listener')
            if graph.get('display_publishers') != sources:
                raise ValueError('Unexpected RViz data source')
        for node, inputs in expected.items():
            if set(graph[node]['subscribed']) - {'/parameter_events'} != inputs:
                raise ValueError(f'Unexpected inputs on {node}')


# lidar_measurements 함수는 KN_Yeon 담당 (Git 이력 기준)
def lidar_measurements(path, completed):
    """Summarize only observations supported by this scan, not held tracks."""
    sizes, residuals = [], []
    with path.open() as stream:
        for row in csv.DictReader(stream):
            if float(row['age_s']) != 0:
                continue
            side, error = float(row['side_m']), float(row['fit_rms_m'])
            if (not math.isfinite(side) or side <= 0 or not math.isfinite(error)
                    or error < 0 or int(row['fit_samples']) < 2):
                raise ValueError('Invalid LiDAR fit')
            sizes.append(side)
            residuals.append(error)
    if completed and not sizes:
        raise ValueError('Missing LiDAR silhouette measurements')
    return dict(boxes_sha256=digest(path), fresh_fits=len(sizes),
                median_side_m=statistics.median(sizes) if sizes else None,
                median_fit_rms_m=statistics.median(residuals) if sizes else None)


# result 함수는 KN_Yeon 담당 (Git 이력 기준)
def result(folder, count, seed):
    drive = folder/'drive'
    race_path, = folder.glob('race_result*.json')
    race = json.loads(race_path.read_text())
    obs = json.loads((drive/'observations.json').read_text())
    binary = json.loads((drive/'artifacts.json').read_text())
    settings = json.loads((drive/'settings.json').read_text())
    log = (folder/'race-manager.log').read_text()
    if (race['seed'] != seed or binary['seed'] != seed or binary['obstacle_count'] != count
            or race['time_limit_s'] != 180 or race['map'] != 'berlin'
            or race['session_max_laps'] != 10 or race['session_restart_back_m'] != 3
            or f'picking {count} per lap' not in log or settings['max_speed'] != SPEED
            or settings['mode'] != 'scenario' or settings['residual_checkpoint']
            or settings.get('scenario_race_tln') is not False or 'race_checkpoint' in settings
            or not all(settings[k] for k in ('scenario_adaptive_compute', 'scenario_same_side_pairs',
                                             'scenario_smooth_entry', 'scenario_smooth_exit',
                                             'scenario_hybrid_control', 'scenario_verify_track_join'))
            or binary['files']['/build/el_controller'] != digest(folder.parent/'el_controller')):
        raise ValueError(f'Unexpected simulator or controller settings in {folder}')
    # The exact initial pose is fixed by the authenticated course sim.yaml.
    # Check the first *estimate* independently, allowing for scan noise.
    if obs['reason'] == 'ten_laps':
        validate_lidar_graph(obs)
    if (obs['noisy_scan_frames'] <= 0 or (obs['reason'] == 'ten_laps' and not obs['poses'])):
        raise ValueError(f'Missing noisy LiDAR or pose estimates in {folder}')
    if obs['poses'] and (
            not math.dist(obs['poses'][0][1:], (6.082, -10.535)) <= .10
            or not abs(obs['start_heading'] + 1.7291) <= .06):
        raise ValueError(f'Missing noisy LiDAR or incorrect initial scan match in {folder}')
    with (drive/'control.csv').open() as f:
        durations = [float(r['compute_ms']) for r in csv.DictReader(f)]
    if any(not math.isfinite(d) or d < 0 for d in durations):
        raise ValueError(f'Invalid timing data in {folder}')
    clean, selected = session_score(race)
    laps = [lap['time'] for lap in clean]
    completed = (len(race['sessions']) == 1 and selected is not None and selected['lap_count'] == 10
                 and selected['ended_by'] == '10 laps' and len(race['laps']) == 10
                 and not race['collisions']['total'] and not race['teleports']
                 and obs['reason'] == 'ten_laps' and bool(durations))
    counts = {int(i): int(n) for i, n in re.findall(r'lap (\d+) \[.*?\]: (\d+) obstacles', log)}
    actual = [counts.get(lap['lap'] - 1) for lap in clean]
    if any(n is None or not 0 <= n <= count for n in actual):
        raise ValueError(f'Incomplete obstacle log in {folder}')
    return dict(count=count, seed=seed, completed=completed, laps=laps,
                **lidar_measurements(drive/'control.csv.boxes.csv', completed),
                graph_samples=len(obs.get('ros_graph', ())),
                telemetry_sha256=digest(drive/'observations.json'),
                session=selected['id'] if selected else None,
                highest_lap_count=selected['lap_count'] if selected else 0,
                best_lap_s=selected['best_lap'] if selected else None,
                collisions=race['collisions']['total'], teleports=len(race['teleports']),
                reason=obs['reason'], cycles=len(durations), compute_sum_ms=math.fsum(durations),
                compute_ms=statistics.mean(durations) if durations else None,
                over_25_ms=sum(x>25 for x in durations), noisy_frames=obs['noisy_scan_frames'],
                actual_counts=actual, settings_sha256=digest(drive/'settings.json'),
                race_sha256=digest(race_path), control_sha256=digest(drive/'control.csv'))


# summarize 함수는 KN_Yeon 담당 (Git 이력 기준)
def summarize(rows):
    times = [t for row in rows for t in row['laps']]
    cycles = sum(x['cycles'] for x in rows)
    completed = sum(row['completed'] for row in rows)
    best = max(rows, key=lambda r: (r['highest_lap_count'], -(r['best_lap_s'] or math.inf)),
               default=None)
    return dict(runs=len(rows), completed=completed, completion=completed/len(rows) if rows else None,
                highest_lap_count=best['highest_lap_count'] if best else 0,
                best_lap_s=best['best_lap_s'] if best else None,
                best_seed=best['seed'] if best and best['highest_lap_count'] else None,
                laps=len(times), lap_s=statistics.mean(times) if times else None,
                cycles=cycles, compute_ms=math.fsum(x['compute_sum_ms'] for x in rows)/cycles if cycles else None,
                collisions=sum(row['collisions'] for row in rows),
                teleports=sum(row['teleports'] for row in rows),
                over_25_ms=sum(row['over_25_ms'] for row in rows))


# passed 함수는 KN_Yeon 담당 (Git 이력 기준)
def passed(rows, n):
    if [(row['count'], row['seed']) for row in rows] != cases(n):
        return False
    if len({r['settings_sha256'] for r in rows}) != 1:
        return False
    # A quicker one-obstacle run must never offset a slower five-obstacle run.
    # Each group must pass on unrounded lap times, including the first lap.
    for k in (1, 3, 5):
        group = [r for r in rows if r['count'] == k]
        s = summarize(group)
        if not (s['runs'] == n and 100*s['completed'] >= 99*n
                and s['lap_s'] is not None and s['lap_s'] < LAP_LIMIT_S[k]
                and s['compute_ms'] is not None and s['compute_ms'] <= 15.):
            return False
    return True


# stage_report 함수는 KN_Yeon 담당 (Git 이력 기준)
def stage_report(rows, n):
    return dict(summary=summarize(rows),
                by_count={k: summarize([r for r in rows if r['count'] == k]) for k in (1, 3, 5)},
                passed=passed(rows, n), rows=rows)


# lap_csv 함수는 KN_Yeon 담당 (Git 이력 기준)
def lap_csv(stages, count):
    """One row per official clean lap, grouped by requested obstacle count."""
    f = io.StringIO(newline='')
    writer = csv.writer(f, lineterminator='\n')
    writer.writerow(['stage', 'requested_obstacles', 'seed', 'clean_lap_index',
                     'actual_obstacles', 'lap_s', 'run_completed', 'run_compute_ms',
                     'run_fastest_lap_s', 'run_mean_lap_s', 'run_slowest_lap_s'])
    for n, rows in stages:
        for row in rows:
            if row['count'] != count:
                continue
            times = row['laps']
            stats = (min(times), statistics.mean(times), max(times)) if times else ()
            for i, (seconds, actual) in enumerate(zip(times, row['actual_counts'], strict=True), 1):
                writer.writerow([n, count, row['seed'], i, actual, seconds,
                                 int(row['completed']), row['compute_ms'], *stats])
    return f.getvalue()


# final_summary_csv 함수는 KN_Yeon 담당 (Git 이력 기준)
def final_summary_csv(rows):
    """Final stage only. Resolve equal extremes by the first run and lap in panel order."""
    f = io.StringIO(newline='')
    writer = csv.writer(f, lineterminator='\n')
    writer.writerow(['requested_obstacles', 'fastest_lap_s', 'mean_lap_s', 'slowest_lap_s',
                     'valid_laps', 'completed_runs', 'runs', 'completion_pct', 'mean_compute_ms',
                     'fastest_seed', 'fastest_lap_index', 'fastest_actual_obstacles',
                     'slowest_seed', 'slowest_lap_index', 'slowest_actual_obstacles',
                     'exact_count_laps', 'exact_count_fastest_lap_s', 'exact_count_mean_lap_s',
                     'exact_count_slowest_lap_s', 'fastest_run_index', 'slowest_run_index'])
    for count in (1, 3, 5):
        group = [row for row in rows if row['count'] == count]
        summary = summarize(group)
        run_index = {row['seed']: i for i, row in enumerate(group, 1)}
        laps = [(seconds, row['seed'], index, actual)
                for row in group
                for index, (seconds, actual) in enumerate(
                    zip(row['laps'], row['actual_counts'], strict=True), 1)]
        empty = (None, None, None, None)
        fastest = min(laps, key=lambda lap: lap[0], default=empty)
        slowest = max(laps, key=lambda lap: lap[0], default=empty)
        exact = [lap[0] for lap in laps if lap[3] == count]
        writer.writerow([count, fastest[0], summary['lap_s'], slowest[0], len(laps),
                         summary['completed'], summary['runs'],
                         100 * summary['completion'] if group else None, summary['compute_ms'],
                         *fastest[1:], *slowest[1:], len(exact), min(exact, default=None),
                         statistics.mean(exact) if exact else None, max(exact, default=None),
                         run_index.get(fastest[1]), run_index.get(slowest[1])])
    return f.getvalue()


# final_runs_csv 함수는 KN_Yeon 담당 (Git 이력 기준)
def final_runs_csv(rows):
    """One row per trial, keeping the scorer's selected session and time together."""
    f = io.StringIO(newline='')
    writer = csv.writer(f, lineterminator='\n')
    writer.writerow(['requested_obstacles', 'run_index', 'seed', 'fastest_lap_s', 'mean_lap_s',
                     'slowest_lap_s', 'fastest_lap_index', 'slowest_lap_index', 'valid_laps',
                     'completed', 'mean_compute_ms', 'selected_session', 'consecutive_laps',
                     'session_best_lap_s', 'collisions', 'teleports'])
    for count in (1, 3, 5):
        trials = (row for row in rows if row['count'] == count)
        for i, row in enumerate(trials, 1):
            times = row['laps']
            low, high = min(times, default=None), max(times, default=None)
            writer.writerow([count, i, row['seed'], low, statistics.mean(times) if times else None,
                             high, times.index(low)+1 if times else None,
                             times.index(high)+1 if times else None, len(times), int(row['completed']),
                             row['compute_ms'], row['session'], row['highest_lap_count'],
                             row['best_lap_s'], row['collisions'], row['teleports']])
    return f.getvalue()


# export_laps 함수는 KN_Yeon 담당 (Git 이력 기준)
def export_laps(output, stages, *, final=None):
    for count in (1, 3, 5):
        (output/f'laps-{count}.csv').write_bytes(lap_csv(stages, count).encode())
    for n, rows in stages:
        if n == 10:
            if final is not None:
                rows = final
            (output/'final-summary.csv').write_bytes(final_summary_csv(rows).encode())
            (output/'final-runs.csv').write_bytes(final_runs_csv(rows).encode())


# as_json 함수는 KN_Yeon 담당 (Git 이력 기준)
def as_json(value):
    """Normalize tuple pairs and integer keys as stored in the report."""
    return json.loads(json.dumps(value))


# run_manifest 함수는 KN_Yeon 담당 (Git 이력 기준)
def run_manifest(exe, settings):
    return dict(controller=digest(exe), settings={s: digest(settings/s) for s in MOUNTS},
                archive=ARCHIVE_SHA, simulator=panel.image, max_speed_mps=SPEED,
                stages={n: cases(n) for n in (3, 5, 10)}, lidar_noise=True,
                noise_script=digest(HERE/'noisy_scan.py'),
                controller_model=None, obstacle_size_source='noisy_lidar_silhouette',
                invocation=digest(ROOT/'scripts/official_berlin_trial.py'),
                waypoints=digest(ROOT/'maps/berlin/global_waypoints.json'))


# verify 함수는 KN_Yeon 담당 (Git 이력 기준)
def verify(output, through=10):
    """Recompute from raw official session logs, observer records and control CSVs."""
    manifest = json.loads((output/'manifest.json').read_text())
    actual = run_manifest(output/'el_controller', output/'settings')
    if as_json(actual) != manifest:
        raise ValueError('Run manifest differs from the recorded build or evaluation inputs')
    settings = set()
    stages = []
    for n in (3, 5, 10):
        rows = [result(output/f's{n}-{k}-{seed}', k, seed) for k, seed in cases(n)]
        settings.update(row['settings_sha256'] for row in rows)
        stage = json.loads((output/f'stage{n}.json').read_text())
        if len(settings) != 1 or as_json(stage_report(rows, n)) != stage:
            raise ValueError(f'Stage {n} differs from its raw evidence or other settings')
        if not passed(rows, n):
            raise ValueError(f'Stage {n} did not pass')
        stages.append((n, rows))
        print(n, stage['by_count'])
        if n == through:
            break
    for count in (1, 3, 5):
        actual = (output/f'laps-{count}.csv').read_text()
        expected = lap_csv(stages, count)
        if actual != expected and (through == 10 or not actual.startswith(expected)):
            raise ValueError(f'Incorrect lap export for {count} obstacles')
    if through == 10 and (output/'final-summary.csv').read_text() != final_summary_csv(stages[-1][1]):
        raise ValueError('Incorrect final summary export')
    if through == 10 and (output/'final-runs.csv').read_text() != final_runs_csv(stages[-1][1]):
        raise ValueError('Incorrect final run export')


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--archive', type=Path, default=ROOT.parent/'final_setting.tar.gz')
    runtime = parser.add_mutually_exclusive_group()
    runtime.add_argument('--binary', type=Path, default=ROOT/'build/el_controller')
    runtime.add_argument('--demo-image', help='drive the installed controller in one offline container')
    parser.add_argument('--through', type=int, choices=[3, 5, 10], default=10)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--verify', action='store_true', help='audit a completed panel without running Docker')
    action.add_argument('--single', type=int, nargs=2, metavar=('COUNT', 'SEED'),
                        help='drive one separate diagnostic session, never eligible for promotion')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.verify:
        verify(output, args.through)
        return
    if args.single and (args.single[0] not in (1, 3, 5) or not 0 <= args.single[1] <= 2**31 - 1):
        parser.error('--single requires 1, 3 or 5 obstacles and a nonnegative 31-bit seed')
    output.mkdir(parents=True)
    settings = output/'settings'
    unpack_settings(args.archive, settings)
    exe = output/'el_controller'
    demo = DemoImage(args.demo_image, args.archive, output) if args.demo_image else None
    if not demo:
        shutil.copy2(args.binary, exe)
    manifest = run_manifest(exe, settings)
    if args.single:
        manifest['single'] = args.single
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2))
    if args.single:
        count, seed = args.single
        folder = output/f'single-{count}-{seed}'
        trial(folder, exe, count, seed, demo)
        row = result(folder, count, seed)
        (output/'single.json').write_text(json.dumps(row, indent=2))
        print(row)
        return
    fixed_settings = None
    stages = []
    for n in (3, 5, 10):
        rows = []
        for count, seed in cases(n):
            folder = output / f's{n}-{count}-{seed}'
            print(folder.name, flush=True)
            trial(folder, exe, count, seed, demo)
            row = result(folder, count, seed)
            if fixed_settings is None:
                fixed_settings = row['settings_sha256']
            if row['settings_sha256'] != fixed_settings or digest(exe) != manifest['controller']:
                raise ValueError('Controller or parameters changed between runs')
            rows.append(row)
            report = stage_report(rows, n)
            (output/f'stage{n}.json').write_text(json.dumps(report, indent=2))
            print(row, report['by_count'], flush=True)
        stages.append((n, rows))
        export_laps(output, stages)
        if not passed(rows, n) or n == args.through:
            break


if __name__ == '__main__':
    main()
