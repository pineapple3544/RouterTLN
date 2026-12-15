"""Regression checks for the display launcher, independent of the simulator."""
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

from berlin_graph_fixture import display_observations

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'docker/final-demo'))
import demo
import manager_view


class ManagerViewTest(unittest.TestCase):
    def test_default_and_legacy_modes(self):
        with patch.dict(os.environ, {'DISPLAY': ':0'}, clear=True):
            for flags, expected in [
                ([], (False, True, True)),
                (['--rviz-3d'], (False, True, True)),
                (['--rviz'], (True, False, True)),
                (['--lidar-only'], (False, True, False)),
                (['--rviz', '--lidar-only'], (True, False, False)),
                (['--headless'], (False, False, False)),
            ]:
                args = demo.parse_args(['5', '2026', *flags])
                self.assertEqual((args.rviz, args.rviz_3d, args.manager), expected)
        for env in ({}, {'DISPLAY': ':0', 'ROUTERTLN_PANEL': '1'}):
            with patch.dict(os.environ, env, clear=True):
                args = demo.parse_args(['1', '0'])
                self.assertFalse(args.rviz or args.rviz_3d or args.manager)

    def test_native_report_watches_just_this_run(self):
        path = Path('/home/misys/results/one run/race_result_1.json')
        cmd = manager_view.watch_command(path)
        self.assertEqual(cmd[cmd.index('ros2'):],
                         ['ros2', 'run', 'race_manager', 'report', str(path), '--watch'])

    def test_only_the_obstacle_layer_changes(self):
        with tempfile.TemporaryDirectory() as folder:
            template = Path(folder)/'original.rviz'
            output = Path(folder)/'manager.rviz'
            for model in ('FlatCar', 'EstimatedCar'):
                original = demo.VIEW.read_text().replace('FlatCar', model)
                template.write_text(original)
                manager_view.write_view(template, output)
                self.assertEqual(template.read_text(), original)
                expected = yaml.safe_load(original)
                observed = yaml.safe_load(output.read_text())
                marker = observed['Visualization Manager']['Displays'].pop()
                self.assertEqual(marker['Class'], 'rviz_default_plugins/MarkerArray')
                self.assertEqual(marker['Topic']['Value'], '/sim/obstacles/markers')
                self.assertEqual(marker['Topic']['Durability Policy'], 'Transient Local')
                self.assertEqual(marker['Topic']['Reliability Policy'], 'Reliable')
                self.assertEqual(marker['Topic']['Depth'], 1)
                expected['Visualization Manager']['Displays'][1]['Obstacles'] = False
                self.assertEqual(observed, expected)

    def test_only_rviz_can_read_the_official_markers(self):
        obs = display_observations()
        key = manager_view.TOPIC
        validate = demo.panel.validate_lidar_graph
        validate(obs)
        with self.assertRaises(ValueError):
            validate(obs, manager_markers=True)
        for graph in obs['ros_graph']:
            graph['rviz']['subscribed'].append(key)
            graph['display_publishers'][key] = ['obstacle_spawner']
        validate(obs, manager_markers=True)
        with self.assertRaises(ValueError):
            validate(obs)
        graph = obs['ros_graph'][1]
        for node, topic in [('el_native_controller', key), ('el_native_controller', '/sim/obstacles'),
                            ('rviz', '/car_state/pose_GT'), ('rviz', '/sim/obstacles'),
                            ('transform_listener_impl_1', '/tf')]:
            graph[node]['subscribed'].append(topic)
            with self.assertRaises(ValueError):
                validate(obs, manager_markers=True)
            graph[node]['subscribed'].pop()
        graph['display_publishers'][key].append('second_publisher')
        with self.assertRaises(ValueError):
            validate(obs, manager_markers=True)


if __name__ == '__main__':
    unittest.main()
