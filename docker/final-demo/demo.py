"""Run the Berlin demo inside one network-isolated container."""
import argparse
import json
import os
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

    # launch 함수는 KN_Yeon 담당 (Git 이력 기준)
    def launch(name, *cmd):
        with (out/f'{name}.log').open('wb') as log:
            p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, p))
        return p

    # interrupt 함수는 KN_Yeon 담당 (Git 이력 기준)
    def interrupt(*_):
        raise KeyboardInterrupt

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
        printed = 0
        while trial.poll() is None:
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
        if trial.returncode:
            raise RuntimeError(f'Trial failed. See {out}/trial.log and {out}/drive/controller.log')
    finally:
        # The official ROS scorer flushes the final session on SIGINT.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        for sig, seconds in [(signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
            end = time.monotonic()+seconds
            for _, p in processes:
                if p.poll() is None:
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        pass
            for _, p in processes:
                try:
                    p.wait(timeout=max(.01, end-time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass
            if all(p.poll() is not None for _, p in processes):
                break
    path, = out.glob('race_result*.json')
    race = json.loads(path.read_text())
    # The trial can exit before the next poll sees the last crossing.
    print_new_laps(race, printed)
    if course and 'Berlin course model loaded:' not in (out/'rviz.log').read_text(errors='replace'):
        raise RuntimeError(f'Course vehicle failed to load. See {out}/rviz.log')
    observed = json.loads((out/'drive/observations.json').read_text())
    if race['seed'] != seed:
        raise RuntimeError('Unexpected seed')
    if observed['lidar_noise'] != benchmark or (observed['noisy_scan_frames'] > 0) != benchmark:
        raise RuntimeError('LiDAR path does not match the requested run mode')
    if observed['reason'] == 'ten_laps' or len(observed['ros_graph']) == 3:
        panel.validate_lidar_graph(observed, require_display=rviz, noisy=benchmark,
                                   manager_markers=manager)
    print(f"Result · {observed['reason']} · collisions {race['collisions']['total']} · {path}")
    print_final_score(count, race)
    if manager:
        save_final_report(path)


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
