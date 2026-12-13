"""Keep the paired comparison and sensor summaries independent of the race score."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'experiments/berlin-official'))
import compare_lidar
import lidar_panel
import panel_timing


class LidarReportTest(unittest.TestCase):
    # panels 함수는 KN_Yeon 담당 (Git 이력 기준)
    @staticmethod
    def panels():
        old, new = {}, {}
        for n in (3, 5, 10):
            for t in lidar_panel.schedule(n):
                mode, k = t['mode'], t['count']
                key = (mode, n, k, t['seed'])
                row = dict(laps=[11.0] * 10, completed=True, actual_counts=[k] * 10,
                           compute_ms=1.1, race_sha256='1' * 64)
                if not (n == 10 and k == 1 and mode != 'regular'):
                    old[key] = row
                new[key] = dict(row, laps=[11.2] * 10, race_sha256='2' * 64)
        return old, new

    # compare 함수는 KN_Yeon 담당 (Git 이력 기준)
    def compare(self, old, new):
        with patch.object(compare_lidar, 'compare_inputs'), \
             patch.object(compare_lidar, 'index', side_effect=[old, new]):
            return list(compare_lidar.paired_rows(None, None))

    # test_compare_all_overlapping_draws_with_actual_counts 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_compare_all_overlapping_draws_with_actual_counts(self):
        old, new = self.panels()
        k = next(key for key in old if key[0] == 'regular' and key[2] == 5)
        new[k]['actual_counts'] = [4] + [5] * 9
        pairs = self.compare(old, new)
        self.assertEqual(len(pairs), 142)
        self.assertEqual(sum(pair['same_counts'] for pair in pairs), 141)
        groups = list(compare_lidar.groups(pairs))
        self.assertEqual([row['paired_runs'] for row in groups], [18, 18, 18, 8, 18, 18, 8, 18, 18])
        self.assertTrue(all(row['delta_mean_s'] == .2 for row in groups))
        self.assertEqual(groups[2]['same_count_sequences'], 17)

    # test_missing_and_incomplete_pairs_raise 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_missing_and_incomplete_pairs_raise(self):
        old, new = self.panels()
        missing = dict(new)
        del missing[next(iter(old))]
        with self.assertRaises(ValueError):
            self.compare(old, missing)
        new[next(iter(old))]['completed'] = False
        with self.assertRaises(ValueError):
            self.compare(old, new)

    # test_overlap_across_successive_neighbors 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_overlap_across_successive_neighbors(self):
        with patch.object(panel_timing, 'samples', return_value=[({}, 0, 10), ({}, 2, 5), ({}, 5, 8), ({}, 15, 17)]):
            rows = list(panel_timing.collect(None))
            self.assertEqual([row['overlap_s'] for row in rows], [6, 3, 3, 0])

    # test_four_simulators_count_shared_seconds_once 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_four_simulators_count_shared_seconds_once(self):
        windows = [({}, 0, 10), ({}, 2, 6), ({}, 5, 8), ({}, 4, 7)]
        with patch.object(panel_timing, 'samples', return_value=windows):
            rows = list(panel_timing.collect(None))
            self.assertEqual([r['overlap_s'] for r in rows], [6, 4, 3, 3])
            self.assertTrue(all(row['peak_running'] == 4 for row in rows))
        with patch.object(panel_timing, 'samples', return_value=windows + [({}, 3, 6)]):
            with self.assertRaisesRegex(ValueError, 'More than four'):
                list(panel_timing.collect(None))


if __name__ == '__main__':
    unittest.main()
