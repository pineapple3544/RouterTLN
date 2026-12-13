"""Console output must follow the official scorer's per-lap records."""
import contextlib
import io
import sys
import unittest
from unittest.mock import patch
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
