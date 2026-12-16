"""Console output must follow the official scorer's per-lap records."""
import contextlib
import io
import json
import tempfile
import sys
import unittest
from unittest.mock import Mock, patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'docker/final-demo'))
import demo


# lap 함수는 KN_Yeon 담당 (Git 이력 기준)
def lap(i, t, session=1, hits=0, partial=False):
    return dict(lap=i, time=t, total=hits, obstacle=hits, wall=0,
                session=session, partial=partial)


class DemoViewTest(unittest.TestCase):
    # test_both_views_isolate_tf 함수는 KN_Yeon 담당
    def test_both_views_isolate_tf(self):
        with patch.dict(demo.os.environ, {'AMENT_PREFIX_PATH': '/ros', 'LD_LIBRARY_PATH': '/ros/lib'}):
            basic = demo.rviz_command(False)
            course = demo.rviz_command(True)
            self.assertEqual(demo.os.environ['AMENT_PREFIX_PATH'], '/ros')
            self.assertEqual(demo.os.environ['LD_LIBRARY_PATH'], '/ros/lib')
        self.assertEqual(basic[-8:-5], ['rviz2', '-d', str(demo.VIEW)])
        self.assertIn('BERLIN_DISPLAY_DIR=/opt/routertln/course', basic)
        self.assertIn('BERLIN_DISPLAY_DIR=/opt/routertln/course', course)
        self.assertIn('/opt/routertln/course/berlin.rviz', course)
        self.assertNotIn('/course/launch.sh', course)
        for command in (basic, course):
            self.assertEqual(command[-4:], ['-r', '/tf:=/el/display_tf',
                                            '-r', '/tf_static:=/el/display_tf_static'])


class DemoLapOutputTest(unittest.TestCase):
    # test_snapshot_repeats_skipped_polls_and_shutdown 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_snapshot_repeats_skipped_polls_and_shutdown(self):
        rows = [lap(1, 10.699), lap(2, 12.6), lap(3, 11.56), lap(4, 11.39)]
        printed = 0
        with contextlib.redirect_stdout(io.StringIO()) as output:
            for n in (0, 1, 1, 3, 4, 4):
                printed = demo.print_new_laps(dict(laps=rows[:n]), printed)
        lines = output.getvalue().splitlines()
        self.assertEqual(len(lines), 4)
        for row, line in zip(rows, lines):
            self.assertTrue(line.startswith(f"Lap {row['lap']} · {row['time']:.3f} s · "))
            self.assertNotIn('best', line.lower())

    # test_best_belongs_to_selected_session 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_best_belongs_to_selected_session(self):
        race = dict(map='berlin', seed=11, time_limit_s=180, session_max_laps=10,
                    laps=[lap(1, 9.1), lap(2, 8.2, None, 1), lap(3, 4.3, None, partial=True),
                          lap(4, 11.5, 2), lap(5, 10.123, 2), lap(6, 10.123, 2)],
                    sessions=[dict(id=1, lap_count=1, best_lap=9.1),
                              dict(id=2, lap_count=3, best_lap=10.123)])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            demo.print_new_laps(race, 1)
            demo.print_final_score(5, race)
        lines = output.getvalue().splitlines()
        self.assertIn('collisions 1 (obstacle 1, wall 0)', lines[0])
        self.assertIn('partial', lines[1])
        self.assertEqual(lines[-2], 'obs5_highest_lap_count=3  obs5_best_lap_time=10.123')
        self.assertEqual(lines[-1], 'Best lap · Lap 5 · 10.123 s')

    # test_no_eligible_lap 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_no_eligible_lap(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            demo.print_final_score(1, dict(laps=[], sessions=[]))
        self.assertEqual(output.getvalue().splitlines(), [
            'obs1_highest_lap_count=0  obs1_best_lap_time=N/A', 'Best lap · N/A'])


class DemoFinishTest(unittest.TestCase):
    # test_only_original_summary_is_echoed 함수는 KN_Yeon 담당
    def test_only_original_summary_is_echoed(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp)/'race-manager.log'
            table = ['[scorer-12] --- seed 2026  ·  berlin  ·  2 laps ---',
                     '[scorer-12]   best lap    9.17 s',
                     '[scorer-12]   collisions  1   (obstacle 1, wall 0)',
                     '[scorer-12]     1 *    9.17 s      0          0      0',
                     '[scorer-12]     2      0.37 s      0          0      0   partial',
                     '[scorer-12]     -      (lap not finished)    1          1      0',
                     '[scorer-12]   session   laps      best   ended by',
                     '[scorer-12]   log:    /tmp/test.json',
                     '[scorer-12]   report: ros2 run race_manager report /tmp/test.json']
            log.write_text('[scorer-12] [INFO] warm-up\n\x1b[0m' + table[0] +
                           '\x1b[0m\n[obstacle_spawner-1] ignore\n' +
                           '\n'.join(table[1:]) + '\n[scorer-12] shutdown\n')
            with contextlib.redirect_stdout(io.StringIO()) as capture:
                demo.print_scorer_summary(log)
            self.assertEqual(capture.getvalue().strip().splitlines(), table)
            log.write_text(table[0] + '\n')
            with contextlib.redirect_stdout(io.StringIO()) as capture:
                demo.print_scorer_summary(log)
            self.assertIn(str(log), capture.getvalue())
            self.assertNotIn('--- seed', capture.getvalue())

    # test_stop_then_wait_for_interrupt 함수는 KN_Yeon 담당
    def test_stop_then_wait_for_interrupt(self):
        for reason, display in [('duration', True), ('ten_laps', True),
                                ('ten_laps', False), ('duration', False)]:
            with self.subTest(reason=reason, display=display), tempfile.TemporaryDirectory() as tmp:
                home = Path(tmp)
                (home/'results').mkdir()
                signals, phases = {}, []
                output = io.StringIO()

                def spawn(cmd, stdout, **kw):
                    folder = Path(stdout.name).parent
                    process = Mock(returncode=None)
                    process.poll.return_value = None
                    if Path(stdout.name).stem == 'trial':
                        process.returncode = 0
                        process.poll.side_effect = [None, 0]
                        (folder/'race_result_1.json').write_text(json.dumps(dict(
                            seed=11, laps=[], sessions=[], collisions=dict(total=0))))
                        (folder/'drive').mkdir()
                        (folder/'drive/observations.json').write_text(json.dumps(dict(
                            lidar_noise=False, noisy_scan_frames=0, reason=reason, ros_graph=[])))
                    return process

                def tick(delay):
                    if delay == .2:
                        self.assertTrue(display)
                        self.assertEqual(len(phases), 1)
                        self.assertIn('race-manager', phases[0])
                        self.assertIn('bridge', phases[0])
                        self.assertNotIn('rviz', phases[0])
                        self.assertNotIn('report', phases[0])
                        self.assertIn('Press Ctrl+C', output.getvalue())
                        signals[demo.signal.SIGINT]()

                with contextlib.ExitStack() as stack:
                    for ctx in [
                        patch.object(demo, 'HOME', home),
                        patch.dict(demo.os.environ, {'DISPLAY': ':0', 'ROUTERTLN_PANEL': '0'}),
                        patch.object(demo, 'rviz_command', return_value=['rviz2']),
                        patch.object(demo.subprocess, 'run'),
                        patch.object(demo.subprocess, 'Popen', side_effect=spawn),
                        patch.object(demo.panel, 'validate_lidar_graph'),
                        patch.object(demo.signal, 'signal', side_effect=signals.__setitem__),
                        patch.object(demo, 'stop_processes', side_effect=lambda ps: phases.append(dict(ps))),
                        patch.object(demo.time, 'sleep', side_effect=tick),
                        contextlib.redirect_stdout(output),
                    ]:
                        stack.enter_context(ctx)
                    demo.run(1, 11, display, manager=display)
                self.assertEqual('Press Ctrl+C' in output.getvalue(), display)
                self.assertEqual('rviz' in phases[-1], display)
                self.assertEqual('report' in phases[-1], display)
                self.assertIn('Result · '+reason, output.getvalue())
