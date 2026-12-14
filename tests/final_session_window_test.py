"""The external observer must use the same sessions as the course scorer."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from official_berlin_trial import FinalSessionWindow


class FinalSessionTest(unittest.TestCase):
    # setUp 함수는 KN_Yeon 담당
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.path = self.folder / "race_result_20261214_100000.json"
        self.laps = [{"lap": 0, "monotonic_s": 15.0}]
        self.window = FinalSessionWindow(self.folder, started=10.0)

    # record 함수는 KN_Yeon 담당
    def record(self, *counts, total=0, finished=None, epoch=123.0):
        self.path.write_text(json.dumps(dict(
            timing_started_epoch=epoch, finished_at=finished, laps_completed=total,
            sessions=[dict(id=i, lap_count=n) for i, n in enumerate(counts, 1)]
        )))

    # test_collision_and_partial_lap 함수는 KN_Yeon 담당
    def test_collision_and_partial_lap(self):
        # One valid lap, a collision and one partial lap, then the second session.
        for total in range(2, 13):
            self.laps.append({"lap": total})
            self.record(1, total - 2, total=total)
            self.assertEqual(self.window.poll(15 + 10 * total, self.laps),
                             "ten_laps" if total == 12 else None)

    # test_first_session_and_delayed_publication 함수는 KN_Yeon 담당
    def test_first_session_and_delayed_publication(self):
        self.laps.append({"lap": 10})
        self.assertIsNone(self.window.poll(106, self.laps))
        self.path.write_text("{")
        self.assertIsNone(self.window.poll(107, self.laps))
        self.record(9, total=9)
        self.assertIsNone(self.window.poll(108, self.laps))
        self.record(10, total=10)
        self.assertEqual(self.window.poll(108.1, self.laps), "ten_laps")

    # test_multiple_sessions_without_a_winner 함수는 KN_Yeon 담당
    def test_multiple_sessions_without_a_winner(self):
        self.record(5, 5, 3, total=16)
        self.laps.append({"lap": 16})
        self.assertIsNone(self.window.poll(194.999, self.laps))
        self.assertEqual(self.window.poll(195.0, self.laps), "duration")

    # test_stopped_and_missing_log 함수는 KN_Yeon 담당
    def test_stopped_and_missing_log(self):
        self.record(4, total=4)
        self.assertIsNone(self.window.poll(80, self.laps))
        self.path.unlink()
        self.assertIsNone(self.window.poll(194.9, self.laps))
        self.assertEqual(self.window.poll(195, self.laps), "duration")

    # test_scorer_clock_when_lap_zero_was_missed 함수는 KN_Yeon 담당
    def test_scorer_clock_when_lap_zero_was_missed(self):
        self.record(3, total=3)
        self.assertIsNone(self.window.poll(63, []))
        self.assertIsNone(self.window.poll(191, []))
        self.record(3, total=3, finished=180.04)
        self.assertEqual(self.window.poll(195.04, []), "duration")

    # test_no_start_watchdog 함수는 KN_Yeon 담당
    def test_no_start_watchdog(self):
        self.record(epoch=None)
        self.assertIsNone(self.window.poll(189.999, []))
        self.assertEqual(self.window.poll(190, []), "no_start")

    # test_tenth_lap_before_timeout_wins 함수는 KN_Yeon 담당
    def test_tenth_lap_before_timeout_wins(self):
        self.record(3, 9, total=13)
        self.assertIsNone(self.window.poll(194.99, self.laps))
        self.record(3, 10, total=14, finished=180)
        self.assertEqual(self.window.poll(195, self.laps), "ten_laps")


if __name__ == "__main__":
    unittest.main()
