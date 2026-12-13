"""Host-side scheduling constraints for the paired Berlin panel."""
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.append(str(Path(__file__).resolve().parents[1]/'experiments/berlin-official'))
import lidar_panel as panel


class PairedPanelTest(unittest.TestCase):
    # test_per_count_barrier_and_unique_draws 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_per_count_barrier_and_unique_draws(self):
        cases = list(panel.schedule(3))
        lock = threading.Lock()
        active = {}
        seen = []
        barrier = threading.Barrier(2, timeout=5)

        # run 함수는 KN_Yeon 담당 (Git 이력 기준)
        def run(case):
            k = case['count']
            with lock:
                self.assertTrue(all(not n or i == k for i, n in active.items()))
                self.assertLess(active.get(k, 0), 2)
                active[k] = active.get(k, 0) + 1
                seen.append(k)
                pair = seen.count(k) <= 2
            if pair:
                barrier.wait()
            with lock:
                active[k] -= 1
            return case['seed']

        got = list(panel.concurrent_cases(cases, run))
        self.assertEqual(seen, [case['count'] for case in cases])
        self.assertCountEqual([seed for _, seed in got], [case['seed'] for case in cases])
        self.assertTrue(all(case['seed'] == seed for case, seed in got))

    # test_three_and_four_worker_batches 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_three_and_four_worker_batches(self):
        for limit in (3, 4):
            barrier = threading.Barrier(limit, timeout=5)

            # one 함수는 KN_Yeon 담당 (Git 이력 기준)
            def one(case):
                barrier.wait()
                return case['seed']

            cases = [dict(count=k, seed=i) for k in (1, 3, 5) for i in range(limit)]
            data = list(panel.concurrent_cases(cases, one, limit))
            self.assertEqual(len(data), 3*limit)
            self.assertTrue(all(case['seed'] == seed for case, seed in data))

    # test_failure_preserves_running_peer_and_stops_submission 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_failure_preserves_running_peer_and_stops_submission(self):
        started = []
        done = []
        gate = threading.Barrier(2, timeout=5)
        release = threading.Event()
        real_wait = panel.wait

        # wait_for_completion 함수는 KN_Yeon 담당 (Git 이력 기준)
        def wait_for_completion(jobs, **kwargs):
            completed = real_wait(jobs, **kwargs)
            release.set()
            return completed

        # run 함수는 KN_Yeon 담당 (Git 이력 기준)
        def run(case):
            started.append(case['seed'])
            gate.wait()
            if case['seed'] == 0:
                raise ValueError('incomplete race')
            self.assertTrue(release.wait(timeout=3))
            done.append(case['seed'])

        cases = [dict(count=k, seed=i) for k in (1, 3) for i in range(5)]
        with patch.object(panel, 'wait', side_effect=wait_for_completion):
            with self.assertRaisesRegex(ValueError, 'incomplete race'):
                list(panel.concurrent_cases(cases, run))
        self.assertCountEqual(started, [0, 1])
        self.assertEqual(done, [1])

    # test_parallel_stage_does_not_continue_after_failed_mean 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_parallel_stage_does_not_continue_after_failed_mean(self):
        with patch.object(panel, 'check_inputs'), patch.object(panel, 'drive', return_value={}) as drive, \
             patch.object(panel, 'stage', side_effect=[True, False, True]) as stage:
            with self.assertRaisesRegex(ValueError, 'did not pass'):
                panel.run(None, None, False, 10, jobs=2)
            self.assertEqual(drive.call_count, 27)
            self.assertEqual(stage.call_count, 3)
        with self.assertRaises(ValueError):
            panel.run(None, None, False, 3, jobs=5)

    # test_verify_is_serial_even_when_parallel_was_used 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_verify_is_serial_even_when_parallel_was_used(self):
        with patch.object(panel, 'check_inputs'), patch.object(panel, 'drive', return_value={}) as drive, \
             patch.object(panel, 'stage', return_value=True), patch.object(panel, 'concurrent_cases') as jobs:
            panel.run(None, None, True, 3, jobs=2)
            self.assertEqual(drive.call_count, 27)
            jobs.assert_not_called()


if __name__ == '__main__':
    unittest.main()
