"""Run the Berlin demo inside one network-isolated container."""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from demo_evidence import panel, video_score

HOME = Path('/home/misys')
VIEW = Path(__file__).with_name('berlin.rviz')
COURSE = Path('/opt/routertln/course')


# rviz_command 함수는 KN_Yeon 담당
def rviz_command(course, manager_config=None):
    # Only the RViz child needs the extra plugin path. The controller and
    # simulator use the original environment in all three modes.
    prefix = []
    view = VIEW
    if course:
        view = COURSE/'berlin.rviz'
    if manager_config is not None:
        from manager_view import write_view
        write_view(view, manager_config)
        view = manager_config
    # The standalone viewer already supplied a complete display environment.
    if course or not os.environ.get('BERLIN_DISPLAY_DIR'):
        prefix = ['env', f'BERLIN_DISPLAY_DIR={COURSE}',
                  f'AMENT_PREFIX_PATH={COURSE}:' + os.environ['AMENT_PREFIX_PATH'],
                  f'LD_LIBRARY_PATH={COURSE}/lib:' + os.environ['LD_LIBRARY_PATH']]
    return [*prefix, 'rviz2', '-d', str(view), '--ros-args',
            '-r', '/tf:=/el/display_tf', '-r', '/tf_static:=/el/display_tf_static']


# print_new_laps 함수는 KN_Yeon 담당 (Git 이력 기준)
def print_new_laps(race, printed):
    """The scorer appends one record per crossing and writes snapshots atomically."""
    laps = race['laps']
    for lap in laps[printed:]:
        note = ' · partial' if lap['partial'] else ''
        print(f"Lap {lap['lap']} · {lap['time']:.3f} s · collisions {lap['total']} "
              f"(obstacle {lap['obstacle']}, wall {lap['wall']}){note}", flush=True)
    return max(printed, len(laps))


# print_final_score 함수는 KN_Yeon 담당 (Git 이력 기준)
def print_final_score(count, race):
    clean, session = panel.session_score(race)
    if session and session['lap_count']:
        _, n, best = video_score(race)
        winner = next(lap for lap in clean
                      if lap['session'] == session['id'] and lap['time'] == best)
        result = f'{best:.3f}'
        summary = f"Lap {winner['lap']} · {result} s"
    else:
        n, result, summary = 0, 'N/A', 'N/A'
    # Preserve the machine-readable line for existing evaluation tools.
    print(f'obs{count}_highest_lap_count={n}  obs{count}_best_lap_time={result}')
    print(f'Best lap · {summary}', flush=True)


# print_scorer_summary 함수는 KN_Yeon 담당
def print_scorer_summary(log):
    """Relay only the original scorer's final table, never spawner diagnostics."""
    # The launch process adds a variable prefix, e.g. [scorer-2]. Its output
    # may be interleaved with exits from other ROS nodes in the same log.
    lines = []
    prefix = None
    with log.open(errors='replace') as stream:
        for raw in stream:
            line = re.sub(r'\x1b\[[0-9;]*m', '', raw.rstrip('\r\n'))
            match = re.match(r'^(\[scorer(?:-\d+)?\]\s?)?(--- seed .+ laps ---)$', line)
            if match:
                prefix = (match[1] or '').strip()
                lines = [line]
            elif prefix is not None and line.startswith(prefix):
                lines.append(line)
                if line[len(prefix):].lstrip().startswith('report:'):
                    print('\n' + '\n'.join(lines) + '\n', flush=True)
                    return
    print(f'Scorer table unavailable. See {log}', flush=True)


# stop_processes 함수는 KN_Yeon 담당
def stop_processes(processes):
    # Give ROS time to flush its final JSON and terminal report on SIGINT.
    for sig, seconds in [(signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
        end = time.monotonic()+seconds
        for _, proc in processes:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    pass
        for _, proc in processes:
            try:
                proc.wait(timeout=max(.01, end-time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        if all(proc.poll() is not None for _, proc in processes):
            break


# run 함수는 KN_Yeon 담당 (Git 이력 기준)
def run(count, seed, rviz, course=False, manager=False):
    rviz = rviz or course
    if manager:
        from manager_view import watch_command, save_final_report
        if not rviz or os.environ.get('ROUTERTLN_PANEL') == '1':
            raise SystemExit('Race Manager spectator mode is separate from LiDAR benchmarks.')
    if rviz and not os.environ.get('DISPLAY'):
        raise SystemExit('RViz needs X11. Open a desktop terminal or use --headless.')
    subprocess.run(['nvidia-smi', '-L'], check=True)
    benchmark = os.environ.get('ROUTERTLN_PANEL') == '1'
    if benchmark:
        # The panel compares settings byte-for-byte, including log paths.
        out = Path('/evidence')
        if any(out.iterdir()):
            raise SystemExit('Expected a fresh container')
    else:
        out = Path(tempfile.mkdtemp(prefix=f'obs{count}-seed{seed}-', dir=HOME/'results'))
    print(f'Berlin · {count} obstacles · seed {seed} · {out}', flush=True)
    print('LiDAR · ' + ('benchmark /evaluation/scan_noise' if benchmark else 'official /scan'), flush=True)
    processes = []
    report = None
    printed = 0
    stop_requested = False

    # launch 함수는 KN_Yeon 담당 (Git 이력 기준)
    def launch(name, *cmd):
        with (out/f'{name}.log').open('wb') as log:
            p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, p))
        return p

    # interrupt 함수는 KN_Yeon 담당 (Git 이력 기준)
    def interrupt(*_):
        # Leave cleanup, the final log read and PNG export interrupt-safe.
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        # The live report is started separately below with this run's exact JSON file.
        launch('race-manager', 'ros2', 'launch', 'race_manager', 'race_manager_launch.xml',
               'map_name:=berlin', f'seed:={seed}', f'num_obstacles:={count}', 'plot:=false',
               f'log_dir:={out}')
        launch('bridge', 'ros2', 'run', 'f1tenth_gym_ros', 'gym_bridge', '--ros-args',
               '-r', '__node:=bridge', '--params-file', panel.SIM_CFG+'/sim.yaml',
               '-p', f'map_path:={panel.panel.maps}/berlin.yaml',
               '-p', f'sim_params:={panel.SIM_CFG}/sim_params.yaml', '-p', 'kb_teleop:=false')
        if rviz:
            launch('map-server', 'ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
                   '-p', 'yaml_filename:=/workspace/maps/berlin/berlin.yaml',
                   '-p', 'topic:=map', '-p', 'frame_id:=map')
            launch('lifecycle', 'ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager',
                   '--ros-args', '-r', '__node:=lifecycle_manager_demo', '-p', 'autostart:=true',
                   '-p', 'node_names:=[map_server]')
            launch('manual-reset', sys.executable, '-u', str(VIEW.with_name('manual_reset.py')))
            if course:
                print('RViz · Berlin 3D · LiDAR vehicle pose', flush=True)
            config = out/'manager.rviz' if manager else None
            launch('rviz', *rviz_command(course, config))
            if manager:
                print('Race Manager · official obstacle markers in RViz only', flush=True)
        trial_script = Path(__file__).resolve().parents[2]/'scripts/official_berlin_trial.py'
        trial = launch('trial', sys.executable, '-u', str(trial_script),
                       'v3', str(count), str(out/'drive'), '--seed', str(seed),
                       '--competition-window', '--external-race-stack', '--hybrid-control', 'tracker',
                       '--verify-track-join', '--transition-smoothing', 'both', '--same-side-pairs',
                       'on', '--adaptive-compute', 'on', '--max-speed', str(panel.SPEED),
                       '--final-session', *(['--lidar-noise'] if benchmark else []))
        while not stop_requested and trial.poll() is None:
            for name, proc in processes:
                if proc is trial:
                    continue
                if proc is report and proc.poll() == 0:
                    continue  # Closing only the sheet does not end a run.
                if proc.poll() is not None:
                    raise RuntimeError(f'{name} exited. See {out}/{name}.log')
            result = next(out.glob('race_result*.json'), None)
            if result:
                if manager and report is None:
                    report = launch('report', *watch_command(result))
                try:
                    race = json.loads(result.read_text())
                except json.JSONDecodeError:
                    pass
                else:
                    printed = print_new_laps(race, printed)
            time.sleep(.4)
        interrupted = stop_requested and trial.poll() is None
        if not interrupted and trial.returncode:
            raise RuntimeError(f'Trial failed. See {out}/trial.log and {out}/drive/controller.log')

        # Freeze the simulation and scoring before displaying the final result.
        # Only RViz and the official --watch report stay open. The report reads
        # the scorer's final file, with no further callbacks from the car.
        stop_processes([(name, p) for name, p in processes if name not in ('rviz', 'report')])
        path = next(out.glob('race_result*.json'), None)
        if path is None:
            if interrupted:
                print(f'Stopped before the scorer created a result. Logs: {out}', flush=True)
                raise SystemExit(130)
            raise RuntimeError(f'Missing race result. See {out}/race-manager.log')
        race = json.loads(path.read_text())
        if race['seed'] != seed:
            raise RuntimeError('Unexpected seed')
        print_new_laps(race, printed)
        reason = 'interrupted'
        if not interrupted:
            if course and 'Berlin course model loaded:' not in (out/'rviz.log').read_text(errors='replace'):
                raise RuntimeError(f'Course vehicle failed to load. See {out}/rviz.log')
            observed = json.loads((out/'drive/observations.json').read_text())
            if observed['lidar_noise'] != benchmark or (observed['noisy_scan_frames'] > 0) != benchmark:
                raise RuntimeError('LiDAR path does not match the requested run mode')
            reason = observed['reason']
            if reason == 'ten_laps' or len(observed['ros_graph']) == 3:
                panel.validate_lidar_graph(observed, require_display=rviz, noisy=benchmark,
                                           manager_markers=manager)
        print_scorer_summary(out/'race-manager.log')
        print(f"Result · {reason} · collisions {race['collisions']['total']} · {path}")
        print_final_score(count, race)
        if rviz and not benchmark and reason in ('ten_laps', 'duration') and not stop_requested:
            print('Driving and scoring stopped. Press Ctrl+C to close the windows.', flush=True)
            while not stop_requested:
                time.sleep(.2)
    finally:
        stop_processes(processes)
    # The live report also writes the PNG. Render again only after it has closed.
    if manager:
        save_final_report(path)
    if interrupted:
        raise SystemExit(130)


# parse_args 함수는 KN_Yeon 담당 (Git 이력 기준)
def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('count', type=int, choices=(1, 3, 5))
    parser.add_argument('seed', type=int)
    views = parser.add_mutually_exclusive_group()
    views.add_argument('--rviz', action='store_true', help='top-down 2D display')
    views.add_argument('--rviz-3d', action='store_true', help='course model and 3D cameras')
    views.add_argument('--headless', action='store_true', help='run without either window')
    parser.add_argument('--lidar-only', action='store_true',
                        help='show only LiDAR detections in RViz, without the race report')
    args = parser.parse_args(argv)
    if args.seed < 0:
        parser.error('seed must be nonnegative')
    if args.headless and args.lidar_only:
        parser.error('--lidar-only requires a display')
    benchmark = os.environ.get('ROUTERTLN_PANEL') == '1'
    # Preserve automatic, display-free benchmark and non-graphical invocations.
    if not (args.rviz or args.rviz_3d or args.headless):
        args.rviz_3d = args.lidar_only or (not benchmark and bool(os.environ.get('DISPLAY')))
    args.manager = (args.rviz or args.rviz_3d) and not (args.lidar_only or benchmark)
    return args


if __name__ == '__main__':
    if sys.argv[1:] == ['--check-view']:
        from manager_view import check_view
        check_view()
        raise SystemExit(0)
    args = parse_args()
    try:
        run(args.count, args.seed, args.rviz, args.rviz_3d, args.manager)
    except KeyboardInterrupt:
        raise SystemExit(130)
