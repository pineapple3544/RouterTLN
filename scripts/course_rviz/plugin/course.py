"""Select only the course displays that use map data and local estimates."""
import json
import pathlib
import subprocess
import sys
import yaml

STACK = pathlib.Path('/home/misys/forza_ws/race_stack')
MODEL = STACK/'install/f1tenth_gym_ros/share/f1tenth_gym_ros/config/ego_racecar.xacro'


# configuration 함수는 KN_Yeon 담당
def configuration():
    src = yaml.safe_load((STACK/'forza_rviz.rviz').read_text())
    manager = src['Visualization Manager']
    displays = {d['Name']: d for d in manager['Displays']}
    grid, track = displays['Grid'], displays['Map']
    if (grid['Class'] != 'rviz_default_plugins/Grid'
            or track['Class'] != 'rviz_default_plugins/Map'
            or track['Topic']['Value'] != '/map'
            or track['Update Topic']['Value'] != '/map_updates'):
        raise ValueError('Unrecognized course map configuration')
    track['Topic']['Durability Policy'] = 'Transient Local'
    track['Topic']['Reliability Policy'] = 'Reliable'
    manager['Displays'] = [grid, track, {
        'Class': 'berlin_course_view/EstimatedCar',
        'Enabled': True, 'Name': 'Ego Robot (LiDAR)', 'Value': True,
        'Topic': {'Value': '/el/lidar_view', 'Depth': 1, 'Reliability Policy': 'Best Effort',
                  'Durability Policy': 'Volatile', 'History Policy': 'Keep Last'},
        'Global Waypoints': False, 'Track Bounds': False, 'Obstacles': True, 'Ego Scan': True,
    }]
    manager['Global Options']['Fixed Frame'] = 'map'
    panels = {p['Class']: p for p in src['Panels']}
    displays_panel, views_panel = panels['rviz_common/Displays'], panels['rviz_common/Views']
    displays_panel['Property Tree Widget']['Expanded'] = ['/Ego Robot (LiDAR)1']
    views_panel['Expanded'] = []
    src['Panels'] = [displays_panel, views_panel]
    camera = manager['Views']['Current']
    if camera['Class'] != 'rviz_default_plugins/Orbit':
        raise ValueError('Expected the course Orbit camera')
    # The original focal point belongs to a different map.
    def view(name, yaw, pitch, distance, x, y):
        return dict(camera, Name=name, Yaw=yaw, Pitch=pitch, Distance=distance,
                    **{'Focal Point': {'X': x, 'Y': y, 'Z': 0.0}})
    overview = view('Berlin overview', 3.655, 1.51, 26.5, 3.35, -8.41)
    berlin = view('Berlin 3D', 3.57, 1.045, 25.8, 2.5, -9.1)
    manager['Views'] = {'Current': berlin, 'Saved': [
        overview, dict(berlin),
        view('Start corner', 3.88, .58, 8.2, 4.8, -16.1),
        view('Hairpin', 3.35, .53, 5.4, .15, -3.7),
        {'Name': 'Overhead', 'Class': 'rviz_default_plugins/TopDownOrtho',
         'Angle': 1.5708, 'Scale': 32, 'X': 1.7, 'Y': -9.45, 'Target Frame': 'map'}]}
    src['Window Geometry'] = dict(Width=1500, Height=870, X=0, Y=0)
    class Plain(yaml.SafeDumper):
        def ignore_aliases(self, data):
            return True
    text = yaml.dump(src, Dumper=Plain, sort_keys=False, width=2000)
    if any(key in text for key in ('/sim/', '/car_state/', '/tf', '/scan', '/odom', '_GT')):
        raise ValueError('Unexpected simulator or sensor channel in course displays')
    return text


# assets 함수는 KN_Yeon 담당
def assets(directory):
    with (directory/'ego.urdf').open('wb') as f:
        subprocess.run(['xacro', str(MODEL)], stdout=f, check=True)
    m = json.loads(pathlib.Path('/workspace/maps/berlin/global_waypoints.json').read_text())
    route = m['global_traj_wpnts_iqp']['wpnts']
    first = route[0]
    with (directory/'finish.txt').open('w') as f:
        print(first['psi_rad'], first['d_left'], first['d_right'], file=f)
        for p in route:
            print(p['x_m'], p['y_m'], p['s_m'], file=f)
    with (directory/'route.txt').open('w') as f:
        for p in m['global_traj_wpnts_iqp']['wpnts']:
            print(p['x_m'], p['y_m'], file=f)
    with (directory/'bounds.txt').open('w') as f:
        for marker in m['trackbounds_markers']['markers']:
            p = marker['pose']['position']
            print(p['x'], p['y'], file=f)


if __name__ == '__main__':
    if len(sys.argv) == 1:
        print(configuration(), end='')
    else:
        assets(pathlib.Path(sys.argv[1]))
