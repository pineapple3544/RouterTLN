"""Offline regression checks for the two fixed high-difficulty panels."""
import contextlib
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'experiments/berlin-official'))
import final_panel as p
import final_timing
import stress_panel as stress
import lidar_panel


# passing 함수는 KN_Yeon 담당 (Git 이력 기준)
def passing(mode, n, *, full_pool=False):
    return [dict(count=t['count'], seed=t['seed'], completed=True, laps=[11.90]*10,
                 actual_counts=[t['count']]*10, session=1, highest_lap_count=10,
                 best_lap_s=11.90, settings_sha256='same', cycles=100, compute_ms=15.,
                 compute_sum_ms=1500., over_25_ms=0, collisions=0, teleports=0,
                 verified_layouts=10, noisy_frames=5) for t in stress.cases(mode, n, full_pool=full_pool)]


class StressPanel(unittest.TestCase):
    # test_population_deviation_matches_stored_precision 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_population_deviation_matches_stored_precision(self):
        # Python 3.10 originally rounded the variance before the square root.
        self.assertEqual(stress.lap_deviation([10.0, 10.1, 11.0]), 0.4496912521077348)
        self.assertEqual(stress.lap_deviation([10.25] * 3), 0.0)

    # test_fixed_blind_expansions 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_fixed_blind_expansions(self):
        seeds = {seed for n in (3, 5, 10) for _, seed in p.cases(n)}
        first = set()
        for mode in ('official', 'continuous'):
            for n in (3, 5, 10):
                cases = stress.cases(mode, n)
                self.assertEqual([c['count'] for c in cases], ([3, 5] if n == 10 else [1, 3, 5])*n)
                for t in cases:
                    self.assertNotIn(t['seed'], seeds)
                    seeds.add(t['seed'])
                    if n == 3:
                        first.add(t['seed'])
                    self.assertEqual(len(t['draws']), 10)
                    for recipe, ids in t['draws']:
                        self.assertEqual(len(set(ids)), t['count'])
                        if mode == 'continuous':
                            self.assertIn(recipe, stress.PLAN['continuous'][str(t['count'])])
                        for box in ids:
                            self.assertEqual(len(stress.PLAN['layouts'][box]), 3)
        self.assertEqual(len(seeds), 142)
        self.assertEqual(len(first), 18)
        self.assertTrue({1894222359, 2045979221, 821778098, 35516859} <= first)
        with self.assertRaises(ValueError):
            stress.cases('continuous', 4)

    # test_last_hard_panel_keeps_one_obstacle_at_five 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_last_hard_panel_keeps_one_obstacle_at_five(self):
        import csv
        for mode in stress.MODES:
            stages = [(n, passing(mode, n)) for n in stress.STAGES]
            self.assertEqual([len(r) for _, r in stages], [9, 15, 20])
            self.assertEqual([t['count'] for t in stress.cases(mode, 10)], [3, 5]*10)
            self.assertEqual(len(stress.cases(mode, 10, full_pool=True)), 30)
            stats = stress.report(mode, 10, stages[2][1])
            self.assertTrue(stats['passed'])
            self.assertEqual(set(stats['by_count']), {'3', '5'})
            final = stress.final_rows(stages)
            self.assertEqual(len(final), 25)
            self.assertEqual([r for r in final if r['count'] == 1],
                             [r for r in stages[1][1] if r['count'] == 1])
            self.assertEqual([r for r in final if r['count'] != 1], stages[2][1])
            self.assertEqual(len(list(csv.DictReader(io.StringIO(p.lap_csv(stages, 1))))), 80)
            with self.assertRaises(ValueError):
                stress.report(mode, 10, [stages[1][1][0], *stages[2][1]])
            with tempfile.TemporaryDirectory() as d:
                p.export_laps(Path(d), stages, final=final)
                text = (Path(d)/'final-summary.csv').read_text()
                self.assertEqual([int(r['runs']) for r in csv.DictReader(io.StringIO(text))], [5, 10, 10])
        self.assertEqual([count for count, _ in p.cases(10)], [1, 3, 5]*10)

    # test_resume_rechecks_completed_races_and_preserves_failed_results 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_resume_rechecks_completed_races_and_preserves_failed_results(self):
        mode = 'official'
        successes = passing(mode, 3)
        results = {r['seed']: r for r in successes}
        first = successes[0]
        first['completed'] = False
        visited = []
        # replay 함수는 KN_Yeon 담당 (Git 이력 기준)
        def replay(root, case, verify, demo):
            visited.append((case['seed'], verify))
            return results[case['seed']]
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()), \
                patch.object(stress, 'manifest', return_value={}), \
                patch.object(stress, 'drive', side_effect=replay):
            root = Path(d)
            marker = root/'1'/f"run-1-{first['seed']}.json"
            marker.parent.mkdir()
            stress.save(marker, first)
            self.assertFalse(stress.process(root, mode, {}, resume=True))
            self.assertEqual(visited, [(r['seed'], i == 0) for i, r in enumerate(successes)])
            self.assertFalse(stress.read(root/'stage3.json')['passed'])
            self.assertFalse((root/'stage5.json').exists())
            self.assertEqual(stress.read(marker), first)

    # test_hard_five_only 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_hard_five_only(self):
        self.assertEqual(p.LAP_LIMIT_S, {1: 12., 3: 12., 5: 12.3})
        for mode in stress.MODES:
            for count, value, ok in [(5, 12.499, True), (5, 12.5, False),
                                     (1, 12., False), (3, 12., False)]:
                rows = passing(mode, 3)
                for row in rows:
                    if row['count'] == count:
                        row.update(laps=[value]*10, best_lap_s=value)
                self.assertEqual(stress.report(mode, 3, rows)['passed'], ok)
        self.assertEqual(p.LAP_LIMIT_S, {1: 12., 3: 12., 5: 12.3})

    # test_lidar_schedule_preserves_independent_draws 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_lidar_schedule_preserves_independent_draws(self):
        all_seeds = set()
        for n in stress.STAGES:
            ordered = list(lidar_panel.schedule(n))
            expected = [(k, mode) for k in stress.COUNTS for mode in lidar_panel.MODES
                        for _ in range(n)]
            self.assertEqual([(c['count'], c['mode']) for c in ordered], expected)
            for c in ordered:
                self.assertNotIn(c['seed'], all_seeds)
                all_seeds.add(c['seed'])
        self.assertEqual(len(all_seeds), 162)

    # test_lidar_does_not_promote_past_failed_mode 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_lidar_does_not_promote_past_failed_mode(self):
        with patch.object(lidar_panel, 'check_inputs'), \
             patch.object(lidar_panel, 'drive', return_value={}) as drive, \
             patch.object(lidar_panel, 'stage', side_effect=[True, False, True]) as stage, \
             contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, 'Stage 3 did not pass'):
                lidar_panel.run(None, None, False, 10)
            self.assertEqual(drive.call_count, 27)
            self.assertEqual(stage.call_count, 3)

    # test_full_lidar_pool_inclusive_gate_per_count 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_full_lidar_pool_inclusive_gate_per_count(self):
        for mode in stress.MODES:
            for n in stress.STAGES:
                rows = passing(mode, n, full_pool=True)
                self.assertEqual(len(rows), n * 3)
                for k in stress.COUNTS:
                    for row in rows:
                        value = 12.5 if row['count'] == k else 10.
                        row.update(laps=[value]*10, best_lap_s=value)
                    self.assertTrue(stress.report(mode, n, rows, full_pool=True)['passed'])
                    next(row for row in rows if row['count'] == k)['laps'][-1] += .001
                    self.assertFalse(stress.report(mode, n, rows, full_pool=True)['passed'])
            with self.assertRaises(ValueError):
                stress.report(mode, 10, passing(mode, 10), full_pool=True)

    # test_promote_only_verified_runs 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_promote_only_verified_runs(self):
        for mode in ('official', 'continuous'):
            rows = passing(mode, 3)
            self.assertTrue(stress.report(mode, 3, rows)['passed'])
            for changes in [dict(verified_layouts=9), dict(actual_counts=[0]*10),
                            dict(completed=False), dict(noisy_frames=0), dict(teleports=1),
                            dict(laps=[12.]*10), dict(laps=[10.]*9), dict(collisions=1),
                            dict(settings_sha256='different'), dict(compute_sum_ms=1501.)]:
                altered = [dict(rows[0], **changes), *rows[1:]]
                if 'laps' in changes and len(changes['laps']) == 10:
                    for i in (3, 6):
                        altered[i] = dict(rows[i], **changes)
                self.assertFalse(stress.report(mode, 3, altered)['passed'], changes)
            with self.assertRaises(ValueError):
                stress.report(mode, 3, list(reversed(rows)))

    # test_repeated_pose_then_changed_location 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_repeated_pose_then_changed_location(self):
        box, other = list(stress.PLAN['layouts'])[:2]
        # pose 함수는 KN_Yeon 담당 (Git 이력 기준)
        def pose(name):
            x, y, angle = stress.PLAN['layouts'][name]
            return [x, y, math.sin(angle/2), math.cos(angle/2)]

        case = dict(draws=[['test', [box]], ['test', [box]], ['test', [other]]])
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root/'drive').mkdir()
            (root/'race-manager.log').write_text(''.join(
                f'lap {i} [test]: 1 obstacles {k}[x]\n' for i, k in enumerate([box, box, other])))
            obs = root/'drive/observations.json'
            layouts = [{'boxes': [pose(b)]} for b in (box, other)]
            obs.write_text(json.dumps(dict(layouts=layouts)))
            self.assertEqual(stress.inspect_layout(root, case), 3)
            layouts[-1]['boxes'][0][0] += .10
            obs.write_text(json.dumps(dict(layouts=layouts)))
            with self.assertRaises(ValueError):
                stress.inspect_layout(root, case)

    # test_changed_pose_array_may_omit_consecutive_repeats 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_changed_pose_array_may_omit_consecutive_repeats(self):
        obs = {'layouts': [{'boxes': ['one']}, {'boxes': ['one']}]}
        row = dict(actual_counts=[1]*10, count=1, verified_layouts=10)
        self.assertEqual(final_timing.deployed_counts(obs, row, True), [1]*10)
        with self.assertRaises(ValueError):
            final_timing.deployed_counts(obs, row, False)
        with self.assertRaises(ValueError):
            final_timing.deployed_counts(obs, dict(row, verified_layouts=9), True)
        obs['layouts'][1]['boxes'].append('two')
        with self.assertRaises(ValueError):
            final_timing.deployed_counts(obs, row, True)

    # test_full_verification_rejects_trailing_lap_rows 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_full_verification_rejects_trailing_lap_rows(self):
        mode = 'continuous'
        stages = [(n, passing(mode, n)) for n in stress.STAGES]
        rows = {row['seed']: row for _, group in stages for row in group}
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()), \
                patch.object(stress, 'manifest', return_value={}), \
                patch.object(stress, 'drive', side_effect=lambda _, t, __, ___: rows[t['seed']]):
            root = Path(d)
            for n, group in stages:
                stress.save(root/f'stage{n}.json', stress.report(mode, n, group))
            p.export_laps(root, stages, final=stress.final_rows(stages))
            self.assertTrue(stress.process(root, mode, {}, verify=True, through=5))
            self.assertTrue(stress.process(root, mode, {}, verify=True))
            with (root/'laps-5.csv').open('ab') as stream:
                stream.write(b'unverified extra lap\n')
            with self.assertRaisesRegex(ValueError, 'Changed lap records'):
                stress.process(root, mode, {}, verify=True)

    # test_stability_table_preserves_group_tails 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_stability_table_preserves_group_tails(self):
        import stability_report
        rows = passing('continuous', 10)
        rows[1]['laps'] = [10., 11., 11., 11., 13., 13., 13., 13., 13., 14.]
        profile = dict(by_count={})
        for k in (3, 5):
            seconds = [x for row in rows if row['count'] == k for x in row['laps']]
            profile['by_count'][str(k)] = dict(
                laps=len(seconds), lap_s=final_timing.distribution(seconds),
                exact_count_laps=100, exact_count_mean_s=sum(seconds)/100,
                compute_ms={'mean': 15., 'p99': 23.}, drive_interval_ms={'mean': 11., 'p95': 18.},
                scan_to_decision_ms={'mean': 10.}, gpu_kernel_ms_per_request={'mean': 9.})
        table = list(stability_report.records('continuous', 10, rows, profile))
        self.assertEqual([int(r['requested_obstacles']) for r in table], [3, 5])
        self.assertEqual(float(table[0]['stdev_lap_s']), 0.)
        last = table[1]
        self.assertEqual(float(last['fastest_lap_s']), 10.)
        self.assertEqual(float(last['slowest_lap_s']), 14.)
        self.assertEqual(float(last['p95_lap_s']), 13.)
        self.assertAlmostEqual(float(last['mean_lap_s']), (90*11.9+122)/100)
        self.assertEqual(int(last['slowest_seed']), rows[1]['seed'])
        self.assertEqual(int(last['slowest_lap_index']), 10)
        self.assertEqual(float(last['mean_drive_interval_ms']), 11.)
        self.assertEqual(float(last['p99_compute_ms']), 23.)
        self.assertEqual(float(last['p95_drive_interval_ms']), 18.)
        profile['by_count']['5']['lap_s']['maximum'] = 13.9
        with self.assertRaises(ValueError):
            list(stability_report.records('continuous', 10, rows, profile))

    # test_compact_report_checks_telemetry_and_official_session 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_compact_report_checks_telemetry_and_official_session(self):
        import stability_report
        rows = [dict(t, reason='ten_laps') for t in passing('continuous', 3)]
        profile = dict(runs=9, laps=90, cycles=900, noisy_frames=45, over_25_ms=0,
                       lap_s=11.9, longest_lap_s=11.9, compute_ms={'mean': 15.0},
                       deployed_by_request={'1->1': 30, '3->3': 30, '5->5': 30})
        stability_report.check_sessions(rows, profile)
        for changes in (dict(session=2), dict(highest_lap_count=9), dict(best_lap_s=10.),
                        dict(compute_ms=1.), dict(noisy_frames=0), dict(over_25_ms=1),
                        dict(actual_counts=[3]*10), dict(reason='timeout')):
            with self.assertRaises(ValueError):
                stability_report.check_sessions([dict(rows[0], **changes), *rows[1:]], profile)
        for extra in (dict(longest_lap_s=20.), dict(lap_s=9.), dict(cycles=1),
                      dict(noisy_frames=0), dict(deployed_by_request={'5->5': 90})):
            with self.assertRaises(ValueError):
                stability_report.check_sessions(rows, dict(profile, **extra))

    # test_compact_report_matches_fixed_seeds_and_inputs 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_compact_report_matches_fixed_seeds_and_inputs(self):
        import stability_report as report
        base = dict(controller='f'*64, lidar_noise=True, archive=p.ARCHIVE_SHA,
                    simulator=p.panel.image, max_speed_mps=p.SPEED, obstacle_size_source='noisy_lidar_silhouette',
                    stages=p.as_json({n: p.cases(n) for n in stress.STAGES}),
                    settings={k: 'a'*64 for k in p.MOUNTS}, noise_script='b'*64,
                    invocation='c'*64, waypoints='d'*64)
        report.check_input(base, base, 'regular')
        staged = {str(n): [t['seed'] for t in stress.cases('continuous', n)
                           if t['count'] == 3] for n in stress.STAGES}
        cfg = {**base['settings'], stress.CFG: 'e'*64}
        modified = dict(base, settings=cfg, stages=staged)
        report.check_input(modified, base, 'continuous', 3)
        for change in (dict(stages=base['stages']), dict(waypoints='0'*64),
                       dict(settings=base['settings']), dict(noise_script='0'*64),
                       dict(settings={**cfg, next(iter(p.MOUNTS)): '0'*64})):
            with self.assertRaises(ValueError):
                report.check_input(dict(modified, **change), base, 'continuous', 3)
        with self.assertRaises(ValueError):
            report.check_input(dict(base, stages={}), base, 'regular')
        staged = {str(n): [t['seed'] for t in stress.cases('official', n)
                           if t['count'] == 3] for n in stress.STAGES}
        report.check_input(dict(base, stages=staged), base, 'official', 3)
        with self.assertRaises(ValueError):
            report.check_input(dict(modified, stages=staged), base, 'official', 3)

    # test_deployment_matches_track_noise_and_evaluated_files 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_deployment_matches_track_noise_and_evaluated_files(self):
        import stability_report as report
        base = dict(controller='f'*64, settings={k: 'a'*64 for k in p.MOUNTS},
                    noise_script='b'*64, invocation='c'*64, waypoints='d'*64)
        files = {**{k: 'a'*64 for k in p.MOUNTS.values()},
                 '/workspace/scripts/official_berlin_trial.py': 'c'*64,
                 '/workspace/experiments/berlin-official/noisy_scan.py': 'b'*64,
                 '/workspace/maps/berlin/global_waypoints.json': 'd'*64,
                 '/build/el_controller': 'f'*64}
        report.check_deployment(files, base)
        for key in files:
            with self.assertRaises(ValueError):
                report.check_deployment({**files, key: '0'*64}, base)

    # test_recipes_only 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_recipes_only(self):
        src = b'params:\n    recipes:\n      - old\n\nscorer:\n  time_limit: 180\n'
        self.assertEqual(stress.adapt(src, 'official', 5), src)
        changed = stress.adapt(src, 'continuous', 5)
        self.assertIn(b'chicane', changed)
        self.assertEqual(src.split(b'\nscorer:')[1], changed.split(b'\nscorer:')[1])


if __name__ == '__main__':
    unittest.main()
