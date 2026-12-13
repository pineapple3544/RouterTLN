"""An optional repeat keeps every original result, its seed and its image."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'experiments/berlin-official'))
import lidar_panel as panel
import stability_report as report


class RetryTest(unittest.TestCase):
    # setUp 함수는 KN_Yeon 담당 (Git 이력 기준)
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.case = dict(mode='official', count=3, seed=55)
        self.first = dict(count=3, seed=55, completed=False, laps=[11.0, 12.0],
                          actual_counts=[3, 3], session=1, reason='duration', best_lap_s=11.0,
                          compute_ms=1.5, compute_sum_ms=150.0, cycles=100, over_25_ms=0,
                          collisions=0, teleports=0, noisy_frames=125, fresh_fits=10, runtime=dict(image='same'),
                          race_sha256='first', telemetry_sha256='scan1', settings_sha256='fixed')
        self.second = dict(self.first, completed=True, laps=[11.1]*10, actual_counts=[3]*10,
                           reason='ten_laps', best_lap_s=11.1, race_sha256='second', telemetry_sha256='scan2')
        self.base = self.root/'official/3/run-3-55'

    # test_only_one_retry_and_separate_evidence 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_only_one_retry_and_separate_evidence(self):
        demo = object()
        with patch.object(panel, 'record_attempt', side_effect=[self.first, self.second]) as record, \
             patch.object(panel.p, 'summarize', return_value=dict(lap_s=11.1)):
            result = panel.drive(self.root, 10, self.case, demo, False, True)
        self.assertEqual(record.call_count, 2)
        original, repeat = (c.args for c in record.call_args_list)
        self.assertEqual(original[:-2], repeat[:-2])
        self.assertEqual(original[-2:], (self.base, 1))
        self.assertEqual(repeat[-2:], (self.base.with_name('run-3-55-retry'), 2))
        self.assertEqual(panel.p.selected_folder(self.base, result), repeat[-2])
        self.assertEqual(result['first_attempt'], self.first)
        self.assertEqual(result['laps'], self.second['laps'])

    # test_stop_after_second_failure_or_when_disabled 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_stop_after_second_failure_or_when_disabled(self):
        for enabled in (False, True):
            with patch.object(panel, 'record_attempt', return_value=self.first) as record:
                with self.assertRaisesRegex(ValueError, 'Both attempts failed' if enabled else 'Failed'):
                    panel.drive(self.root, 10, self.case, None, False, enabled)
                self.assertEqual(record.call_count, 1 + int(enabled))

    # test_clean_trial_cannot_be_replaced 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_clean_trial_cannot_be_replaced(self):
        self.base.parent.mkdir(parents=True)
        panel.p.retry_folder(self.base).mkdir()
        with patch.object(panel, 'record_attempt', return_value=self.second):
            with self.assertRaisesRegex(ValueError, 'Unexpected retry'):
                panel.drive(self.root, 10, self.case, None, False, True)

    # test_bad_evidence_is_not_a_driving_failure 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_bad_evidence_is_not_a_driving_failure(self):
        with patch.object(panel, 'record_attempt', side_effect=ValueError('changed image')) as record:
            with self.assertRaisesRegex(ValueError, 'changed image'):
                panel.drive(self.root, 10, self.case, None, False, True)
            self.assertEqual(record.call_count, 1)

    # test_audit_rejects_changed_inputs_or_a_hidden_third_attempt 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_audit_rejects_changed_inputs_or_a_hidden_third_attempt(self):
        for change in [dict(seed=60), dict(count=5), dict(runtime={'image': 'other'}),
                       dict(settings_sha256='other'), dict(first_attempt={}),
                       dict(completed=True), dict(race_sha256='second'), dict(laps=[7.0])]:
            with self.subTest(change=change):
                with self.assertRaises(ValueError):
                    list(report.attempts_for(dict(self.second, first_attempt=dict(self.first, **change))))

    # test_export_uses_the_attempt_columns_and_round_trips 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_export_uses_the_attempt_columns_and_round_trips(self):
        for mode in panel.MODES:
            d = self.root/mode
            d.mkdir()
            (d/'deployment.json').write_text('{}')
        (self.root/'settings.json').write_text('{}')
        info = dict(obstacle_size_source='noisy_lidar_silhouette', controller_model=None, files={})
        summary = [dict(mode='regular', stage=10, requested_obstacles=3)]
        audit = [dict(attempt=1, clean_laps=2), dict(attempt=2, clean_laps=10)]
        with patch.object(report.stress, 'read', return_value=info), \
             patch.object(report, 'panel_records', return_value=summary), \
             patch.object(report, 'check_deployment'), \
             patch.object(report, 'include_attempts', return_value=audit):
            report.export(self.root, False)
            self.assertEqual((self.root/'attempts.csv').read_text(), 'attempt,clean_laps\n1,2\n2,10\n')
            report.export(self.root, True)
            (self.root/'attempts.csv').write_text('only successful trials')
            with self.assertRaisesRegex(ValueError, 'Changed summary'):
                report.export(self.root, True)

    # test_first_rate_and_selection 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_first_rate_and_selection(self):
        entry = dict(mode='official', stage=10, requested_obstacles=3)
        trials = [dict(self.second, seed=i) for i in range(9)]
        trials.append(dict(self.second, first_attempt=self.first))
        with patch.object(report.stress, 'read', return_value=dict(rows=trials)):
            rows = report.include_attempts(self.root, [entry])
        self.assertEqual(len(rows), 11)
        self.assertEqual(entry['first_completion_pct'], 90)
        self.assertFalse(entry['first_completion_passed'])
        self.assertEqual(entry['retry_count'], 1)
        self.assertEqual(entry['first_valid_laps'], 92)
        self.assertEqual([r['selected'] for r in rows[-2:]], [False, True])
        self.assertEqual([r['clean_laps'] for r in rows[-2:]], [2, 10])


if __name__ == '__main__':
    unittest.main()
