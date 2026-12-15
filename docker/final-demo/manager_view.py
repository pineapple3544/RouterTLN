"""Display-only use of the original race_manager report and RViz markers."""
from pathlib import Path
import os
import subprocess

import yaml

TOPIC = '/sim/obstacles/markers'


# write_view 함수는 KN_Yeon 담당
def write_view(template, output):
    """Keep localization, 2D Pose Estimate and camera controls from the installed view."""
    config = yaml.safe_load(Path(template).read_text())
    manager = config['Visualization Manager']
    displays = manager['Displays']
    car, = (item for item in displays if item['Class'] in
            ('berlin_course_view/FlatCar', 'berlin_course_view/EstimatedCar'))
    car['Obstacles'] = False
    # The course spawner supplies cubes, numbers and DELETEALL for each new layout.
    displays.append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Race Manager · Obstacles',
        'Enabled': True, 'Value': True,
        'Topic': {'Value': TOPIC, 'Reliability Policy': 'Reliable',
                  'Durability Policy': 'Transient Local', 'Depth': 1,
                  'History Policy': 'Keep Last'},
    })
    Path(output).write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True))


# watch_command 함수는 KN_Yeon 담당
def watch_command(result):
    # The course launcher's plot:=true only watches ./race_result, which is not
    # the per-run log_dir used by GeoPilot. Bind the original UI to this run.
    return ['env', 'MPLBACKEND=Qt5Agg', 'PYTHONUNBUFFERED=1', 'ros2', 'run',
            'race_manager', 'report', str(result), '--watch']


# save_final_report 함수는 KN_Yeon 담당
def save_final_report(result):
    """The live viewer may close before its next poll. Render the scorer's last write."""
    log = result.parent / 'report.log'
    with log.open('ab') as stream:
        subprocess.run(['ros2', 'run', 'race_manager', 'report', str(result), '--no-show'],
                       env=dict(os.environ, MPLBACKEND='Agg'), stdout=stream,
                       stderr=subprocess.STDOUT, check=True, timeout=25)
    print(f'Race Manager · {result.with_suffix(".png")}', flush=True)

# check_view 함수는 KN_Yeon 담당
def check_view():
    """Verify native GUI dependencies without starting a race or a ROS node."""
    import ctypes
    from tempfile import TemporaryDirectory
    from ament_index_python.packages import get_package_prefix
    from matplotlib.backends import backend_qt5agg  # noqa: F401

    prefix = Path(get_package_prefix('race_manager'))
    if not os.access(prefix/'lib/race_manager/report', os.X_OK):
        raise SystemExit('Missing native race_manager report executable.')
    with TemporaryDirectory() as tmp:
        write_view(Path('/opt/routertln/course/berlin.rviz'), Path(tmp)/'manager.rviz')
    x11 = ctypes.CDLL('libX11.so.6')
    x11.XOpenDisplay.restype = ctypes.c_void_p
    display = x11.XOpenDisplay(None)
    if not display:
        raise SystemExit('Cannot open X11. Pass DISPLAY, the X11 socket and current Xauthority to the container.')
    x11.XCloseDisplay(ctypes.c_void_p(display))
    print('GeoPilot viewer OK · X11 connected · 3D RViz + race_manager report · no simulation started')
