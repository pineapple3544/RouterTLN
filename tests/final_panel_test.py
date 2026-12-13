"""Offline checks for benchmark aggregation and promotion rules."""
import csv
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import patch
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'experiments/berlin-official'))
import final_panel as panel
import final_timing
from berlin_graph_fixture import scan_observations, display_observations


# passing_rows 함수는 KN_Yeon 담당 (Git 이력 기준)
def passing_rows(n):
    return [dict(count=k, seed=seed, completed=True, laps=[11.9] * 10, actual_counts=[k] * 10,
                 session=1, highest_lap_count=10, best_lap_s=11.9, settings_sha256='same',
                 cycles=100, compute_ms=15., compute_sum_ms=1500., over_25_ms=0, collisions=0, teleports=0)
            for k, seed in panel.cases(n)]


class FinalPanel(unittest.TestCase):
    # test_disjoint_balanced_panels 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_disjoint_balanced_panels(self):
        seeds = set()
        for n in (3, 5, 10):
            cases = panel.cases(n)
            for k in (1, 3, 5):
                self.assertEqual(sum(c == k for c, _ in cases), n)
            for _, seed in cases:
                self.assertNotIn(seed, seeds)
                seeds.add(seed)

    # test_decision_timing_includes_stops_and_checks_the_logs 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_decision_timing_includes_stops_and_checks_the_logs(self):
        header = "step,stamp,compute_ms,scan_source_age_ms,valid,target_speed,reason\n"
        log = header + "0,10.00,1,4,1,5.0,track\n1,10.01,3,6,0,0,brake\n"
        states = ("step,stamp,residual_evaluated,race_learned_speed\n"
                  "0,10.00,0,-1\n1,10.01,0,-1\n")

        # parse 함수는 KN_Yeon 담당 (Git 이력 기준)
        def parse(a, b):
            return list(final_timing.decisions(StringIO(a), StringIO(b)))

        first, second = parse(log, states)
        self.assertEqual(first, (1., 4., None, None, False))
        self.assertAlmostEqual(second[2], 12.)
        self.assertEqual(second[3], 'brake')
        self.assertEqual(final_timing.distribution([first[0], second[0]])['mean'], 2.)
        self.assertEqual(final_timing.distribution(range(1, 101))['p99'], 99)
        self.assertTrue(parse(log, states.replace('0,-1', '0,4', 1))[0][-1])
        for bad in (states.replace('10.01', '10.02'), states.split('1,10.01')[0]):
            with self.assertRaisesRegex(ValueError, 'out of sync'):
                parse(log, bad)
        with self.assertRaisesRegex(ValueError, 'Rejected command'):
            parse(log.replace('0,brake', '2,brake'), states)
        with self.assertRaisesRegex(ValueError, 'timing'):
            parse(log.replace(',3,6,', ',3,nan,'), states)
        with self.assertRaisesRegex(ValueError, 'residual'):
            parse(log, states.replace('0,-1', '1,-1'))

    # test_async_gpu_work_includes_refinements_and_optional_batches 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_async_gpu_work_includes_refinements_and_optional_batches(self):
        # parse 함수는 KN_Yeon 담당 (Git 이력 기준)
        def parse(lines):
            src = StringIO("generation,optional,candidates,kernel_ms\n" + lines)
            return list(final_timing.gpu_requests(src))

        rows = "1,0,1875,7\n1,0,1875,3.5\n1,1,7500,0.5\n4,0,1875,8\n"
        self.assertEqual(parse(rows), [(11., 3, 1), (8., 1, 0)])
        for invalid in ("", "1,1,1875,4\n", rows+"3,0,1,4\n", rows+"4,1,1,nan\n",
                        "1,0,1875,-3\n", "1,0,0,3\n"):
            with self.assertRaisesRegex(ValueError, "GPU"):
                parse(invalid)

    # test_external_intervals_are_bounded_by_the_lap_events 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_external_intervals_are_bounded_by_the_lap_events(self):
        observations = dict(lap_events=[dict(lap=i, monotonic_s=10+i) for i in range(11)])
        arrivals = [(ns, 0, speed) for ns, speed in [
            (9_000_000_000, 0), (10_000_000_000, 3), (10_010_000_000, 0),
            (10_022_000_000, 3), (21_000_000_000, 0)]]
        self.assertEqual(list(final_timing.drive_intervals(observations, arrivals)), [10., 12.])
        with self.assertRaisesRegex(ValueError, 'backwards'):
            list(final_timing.drive_intervals(observations, arrivals[::-1]))
        observations['lap_events'].pop()
        with self.assertRaisesRegex(ValueError, 'finish line'):
            list(final_timing.drive_intervals(observations, arrivals))

    # test_summary_is_lap_weighted_and_retains_extremes_and_layouts 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_summary_is_lap_weighted_and_retains_extremes_and_layouts(self):
        rows = passing_rows(10)
        group = [row for row in rows if row['count'] == 5]
        group[0].update(laps=[13.5, 10.5, 14.1], actual_counts=[5, 4, 5], completed=False)
        group[1].update(laps=[10.5, 11.1, 12., 14.2], actual_counts=[5, 5, 5, 5])
        for row in group[2:]:
            row.update(laps=[], actual_counts=[], completed=False)
        summary = list(csv.DictReader(StringIO(panel.final_summary_csv(rows))))
        self.assertEqual([r['requested_obstacles'] for r in summary], ['1', '3', '5'])
        item = summary[2]
        self.assertEqual(int(item['valid_laps']), 7)
        self.assertEqual(float(item['fastest_lap_s']), 10.5)
        self.assertEqual(float(item['slowest_lap_s']), 14.2)
        self.assertAlmostEqual(float(item['mean_lap_s']), 85.9/7)
        self.assertEqual(item['fastest_seed'], str(group[0]['seed']))
        self.assertEqual(item['fastest_run_index'], '1')
        self.assertEqual(item['fastest_lap_index'], '2')
        self.assertEqual(item['fastest_actual_obstacles'], '4')
        self.assertEqual(item['slowest_seed'], str(group[1]['seed']))
        self.assertEqual(item['slowest_run_index'], '2')
        self.assertEqual(item['slowest_lap_index'], '4')
        self.assertEqual(int(item['exact_count_laps']), 6)
        self.assertAlmostEqual(float(item['exact_count_mean_lap_s']), 75.4/6)
        self.assertEqual(float(summary[0]['mean_lap_s']), 11.9)
        items = list(csv.DictReader(StringIO(panel.lap_csv([(10, rows)], 5))))
        self.assertEqual(len(items), 7)
        self.assertEqual(float(items[2]['run_fastest_lap_s']), 10.5)
        self.assertAlmostEqual(float(items[2]['run_mean_lap_s']), 12.7)
        self.assertEqual(float(items[2]['run_slowest_lap_s']), 14.1)
        self.assertEqual(float(items[3]['run_slowest_lap_s']), 14.2)

    # test_export_distinguishes_missing_laps_from_zero 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_export_distinguishes_missing_laps_from_zero(self):
        rows = passing_rows(10)
        for row in rows:
            if row['count'] == 3:
                row.update(laps=[], actual_counts=[], completed=False)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            panel.export_laps(output, [(3, passing_rows(3))])
            self.assertFalse((output/'final-summary.csv').exists())
            panel.export_laps(output, [(10, rows)])
            summary = list(csv.DictReader(StringIO((output/'final-summary.csv').read_text())))
            self.assertEqual(summary[1]['valid_laps'], '0')
            for key in ('fastest_lap_s', 'mean_lap_s', 'slowest_lap_s', 'fastest_seed',
                        'slowest_lap_index', 'exact_count_mean_lap_s',
                        'fastest_run_index', 'slowest_run_index'):
                self.assertEqual(summary[1][key], '')

    # test_run_csv_separates_extremes_from_the_official_session 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_run_csv_separates_extremes_from_the_official_session(self):
        rows = passing_rows(10)
        rows[0].update(laps=[9., 12., 15., 12.], actual_counts=[1]*4, session=2,
                       highest_lap_count=3, best_lap_s=12., completed=False)
        items = list(csv.DictReader(StringIO(panel.final_runs_csv(rows))))
        self.assertEqual(len(items), 30)
        first = items[0]
        self.assertEqual([item['requested_obstacles'] for item in items], ['1']*10+['3']*10+['5']*10)
        self.assertEqual([first[k] for k in ('fastest_lap_s', 'mean_lap_s', 'slowest_lap_s')],
                         ['9.0', '12.0', '15.0'])
        self.assertEqual([first[k] for k in ('fastest_lap_index', 'slowest_lap_index')], ['1', '3'])
        self.assertEqual([first[k] for k in ('selected_session', 'consecutive_laps', 'session_best_lap_s')],
                         ['2', '3', '12.0'])

    # test_recorded_noise_panels 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_recorded_noise_panels(self):
        """Recompute the committed summaries and CSVs offline, without simulation logs."""
        folder = panel.HERE/'final-noise'
        manifest = json.loads((folder/'manifest.json').read_text())
        timing = json.loads((folder/'timing.json').read_text())
        settings_sha = panel.digest(folder/'settings.json')
        self.assertTrue(manifest['lidar_noise'])
        self.assertEqual(manifest['archive'], panel.ARCHIVE_SHA)
        self.assertEqual(manifest['max_speed_mps'], panel.ARCHIVED_SPEED)
        self.assertEqual([t['n'] for t in timing], [3, 5, 10])
        stages = []
        settings = set()
        for t in timing:
            n = t['n']
            self.assertEqual(t['controller'], manifest['controller'])
            self.assertEqual(t['settings'], settings_sha)
            self.assertEqual(t['tln_invocations'], 0)
            self.assertEqual(manifest['stages'][str(n)], panel.as_json(panel.cases(n)))
            report = json.loads((folder/f'stage{n}.json').read_text())
            self.assertTrue(report['passed'])
            rows = report['rows']
            self.assertEqual(report, panel.as_json(panel.stage_report(rows, n)))
            self.assertEqual(t['cycles'], report['summary']['cycles'])
            self.assertAlmostEqual(t['compute_ms']['mean'], report['summary']['compute_ms'])
            for row in rows:
                self.assertEqual(len(row['laps']), 10)
                self.assertEqual(row['highest_lap_count'], 10)
                self.assertEqual(row['best_lap_s'], min(row['laps']))
                self.assertGreater(row['noisy_frames'], 0)
                self.assertEqual(row['collisions'], 0)
                self.assertEqual(row['teleports'], 0)
                self.assertEqual(row['settings_sha256'], t['settings'])
                self.assertTrue(all(0 <= k <= row['count'] for k in row['actual_counts']))
                settings.add(row['settings_sha256'])
            for k, group in report['by_count'].items():
                self.assertEqual(group['laps'], 10*n)
                deployed = [lap for row in rows if row['count'] == int(k)
                            for lap, actual in zip(row['laps'], row['actual_counts'], strict=True)
                            if actual == int(k)]
                self.assertEqual(len(deployed), t['by_count'][k]['exact_count_laps'])
                self.assertEqual(panel.statistics.mean(deployed), t['by_count'][k]['exact_count_mean_s'])
                self.assertEqual(group['lap_s'], t['by_count'][k]['lap_s']['mean'])
                self.assertGreater(t['by_count'][k]['gpu_requests'], 0)
                self.assertGreaterEqual(t['by_count'][k]['gpu_batches'],
                                        t['by_count'][k]['gpu_requests'] + t['by_count'][k]['gpu_optional_batches'])
                self.assertGreater(t['by_count'][k]['gpu_kernel_ms_per_request']['mean'], 0.)
                self.assertAlmostEqual(group['compute_ms'], t['by_count'][k]['compute_ms']['mean'])
            stages.append((n, rows))
        self.assertEqual(len(settings), 1)
        self.assertEqual((folder/'final-runs.csv').read_text(), panel.final_runs_csv(stages[-1][1]))
        self.assertEqual((folder/'final-summary.csv').read_text(), panel.final_summary_csv(stages[-1][1]))
        for k in (1, 3, 5):
            self.assertEqual((folder/f'laps-{k}.csv').read_text(), panel.lap_csv(stages, k))

    # test_promote_only_full_panel 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_promote_only_full_panel(self):
        for n in (3, 5, 10):
            rows = passing_rows(n)
            self.assertTrue(panel.passed(rows, n))
            self.assertFalse(panel.passed(rows[:-1], n))
            self.assertFalse(panel.passed(rows[1:] + rows[-1:], n))
            rows[0]['completed'] = False
            self.assertFalse(panel.passed(rows, n))

    # test_score_matches_longest_session_and_breaks_ties_by_time 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_score_matches_longest_session_and_breaks_ties_by_time(self):
        race = dict(laps=[], sessions=[])
        for i, times in enumerate(([9.1], [12.2, 11.9], [11.8, 11.6]), 1):
            race['sessions'].append(dict(id=i, lap_count=len(times), best_lap=min(times)))
            for t in times:
                race['laps'].append(dict(session=i, time=t, partial=False, total=0))
        clean, best = panel.session_score(race)
        self.assertEqual(len(clean), 5)
        self.assertEqual((best['id'], best['lap_count'], best['best_lap']), (3, 2, 11.6))
        self.assertIsNone(panel.session_score(dict(laps=[], sessions=[]))[1])
        race['sessions'][-1]['best_lap'] = 9.1
        with self.assertRaises(ValueError):
            panel.session_score(race)

    # test_reject_changed_settings 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_reject_changed_settings(self):
        rows = passing_rows(3)
        rows[-1]['settings_sha256'] = 'different'
        self.assertFalse(panel.passed(rows, 3))

    # test_runner_gates_and_rechecks_raw_data 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_runner_gates_and_rechecks_raw_data(self):
        # setup 함수는 KN_Yeon 담당 (Git 이력 기준)
        def setup(archive, folder):
            for name in panel.MOUNTS:
                target = folder/name
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(b'official')

        rows = {r['seed']: r for n in (3, 5, 10) for r in passing_rows(n)}
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(StringIO()), \
                patch.object(panel, 'unpack_settings', setup), \
                patch.object(panel, 'trial') as trial, \
                patch.object(panel, 'result', lambda folder, k, seed: rows[seed]):
            # A full run over 12 s for five obstacles is eligible below 12.3 s.
            for row in rows.values():
                if row['count'] == 5:
                    row.update(laps=[12.21] * 10, best_lap_s=12.21)
            exe = Path(tmp)/'controller'
            exe.write_bytes(b'one fixed build')
            output = Path(tmp)/'valid'
            command = ['final_panel.py', str(output), '--binary', str(exe)]
            with patch.object(sys, 'argv', command):
                panel.main()
            self.assertEqual(trial.call_count, 54)
            panel.verify(output)
            for k in (1, 3, 5):
                csv_rows = (output/f'laps-{k}.csv').read_text().splitlines()
                self.assertEqual(len(csv_rows), 1 + (3 + 5 + 10)*10)
                self.assertEqual({row.split(',')[1] for row in csv_rows[1:]}, {str(k)})

            panel.verify(output, 3)
            summary_file = output/'final-summary.csv'
            saved = summary_file.read_text()
            summary_file.write_text(saved.replace('12.21', '12.20', 1))
            with self.assertRaisesRegex(ValueError, 'summary export'):
                panel.verify(output)
            summary_file.write_text(saved)
            runs_file = output/'final-runs.csv'
            saved_runs = runs_file.read_text()
            runs_file.write_text(saved_runs.replace('12.21', '12.20', 1))
            with self.assertRaisesRegex(ValueError, 'run export'):
                panel.verify(output)
            runs_file.write_text(saved_runs)
            csv_file = output/'laps-5.csv'
            original = csv_file.read_text()
            csv_file.write_text(original.replace('12.21', '12.20', 1))
            with self.assertRaisesRegex(ValueError, 'lap export'):
                panel.verify(output)
            csv_file.write_text(original)
            # Scores cannot be repaired by editing a summary after driving.
            (output/'stage5.json').write_text('{}')
            with self.assertRaises(ValueError):
                panel.verify(output)
            trial.reset_mock()
            command[1] = str(Path(tmp)/'failed')
            rows[panel.cases(5)[0][1]]['completed'] = False
            with patch.object(sys, 'argv', command):
                panel.main()
            self.assertEqual(trial.call_count, 9+15)
            self.assertFalse((Path(command[1])/'stage10.json').exists())

            trial.reset_mock()
            command[1] = str(Path(tmp)/'limit')
            for row in rows.values():
                row['completed'] = True
            for k, seed in panel.cases(3):
                if k == 5:
                    rows[seed].update(laps=[12.3] * 10, best_lap_s=12.3)
            with patch.object(sys, 'argv', command):
                panel.main()
            self.assertEqual(trial.call_count, 9)
            self.assertFalse((Path(command[1])/'stage5.json').exists())

    # test_raw_thresholds 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_raw_thresholds(self):
        expected_limits = {1: 12.0, 3: 12.0, 5: 12.3}
        self.assertEqual(panel.LAP_LIMIT_S, expected_limits)
        for n in (3, 5, 10):
            for k, limit in expected_limits.items():
                rows = passing_rows(n)
                group = [row for row in rows if row['count'] == k]
                for row in rows:
                    row['laps'] = [limit if row['count'] == k else 10.5] * 10
                self.assertLess(panel.summarize(rows)['lap_s'], 12.)
                self.assertFalse(panel.passed(rows, n))
                group[0]['laps'][0] -= .001
                self.assertTrue(panel.passed(rows, n))
                group[0]['laps'][0] += .002
                self.assertFalse(panel.passed(rows, n))
        rows = passing_rows(3)
        rows[-1]['compute_sum_ms'] += .001
        self.assertFalse(panel.passed(rows, 3))

    # test_only_five_obstacles_get_the_extra_time 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_only_five_obstacles_get_the_extra_time(self):
        for n in (3, 5, 10):
            for k in (1, 3, 5):
                rows = passing_rows(n)
                for row in rows:
                    if row['count'] == k:
                        row['laps'] = [12.21] * 10
                self.assertEqual(panel.passed(rows, n), k == 5)
                if k == 5:
                    rows[-1]['completed'] = False
                    self.assertFalse(panel.passed(rows, n))

    # test_slow_group_stops_expansion_even_if_combined_values_pass 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_slow_group_stops_expansion_even_if_combined_values_pass(self):
        rows = passing_rows(3)
        for r in rows:
            r['compute_sum_ms'] = 1600. if r['count'] == 5 else 500.
        self.assertLess(panel.summarize(rows)['compute_ms'], 15.)
        self.assertFalse(panel.passed(rows, 3))

    # test_include_failed_run_laps_and_weight_by_cycles 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_include_failed_run_laps_and_weight_by_cycles(self):
        a, b = passing_rows(3)[:2]
        a.update(completed=False, laps=[16.], cycles=50, compute_sum_ms=300.)
        s = panel.summarize([a, b])
        self.assertEqual(s['completed'], 1)
        self.assertEqual(s['laps'], 11)
        self.assertAlmostEqual(s['lap_s'], 135./11)
        self.assertEqual(s['compute_ms'], 12.)

    # test_submission_uses_official_scan 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_submission_uses_official_scan(self):
        obs = display_observations()
        obs.update(lidar_noise=False, noisy_scan_frames=0)
        for g in obs['ros_graph']:
            g.pop('eval_lidar_noise')
            g.update(scan_publishers=[], raw_scan_publishers=['bridge'])
            g['el_native_controller']['subscribed'] = ['/scan', '/parameter_events']
            g['external_trial_observer']['subscribed'].remove('/evaluation/scan_noise')
        panel.validate_lidar_graph(obs, require_display=True, noisy=False)
        with self.assertRaises(ValueError):
            panel.validate_lidar_graph(obs)
        with self.assertRaises(ValueError):
            panel.validate_lidar_graph(display_observations(), noisy=False)
        graph = obs['ros_graph'][1]
        for key, bad in [('scan_publishers', ['eval_lidar_noise']), ('raw_scan_publishers', []),
                         ('raw_scan_publishers', ['bridge', 'other']),
                         ('external_trial_observer', dict(subscribed=['/scan', '/drive', '/sim/lap_count', '/tf'])),
                         ('el_native_controller', dict(subscribed=['/evaluation/scan_noise'])),
                         ('el_native_controller', dict(subscribed=['/scan', '/sim/obstacles']))]:
            saved, graph[key] = graph[key], bad
            with self.assertRaises(ValueError):
                panel.validate_lidar_graph(obs, noisy=False)
            graph[key] = saved

    # test_sensor_graph_must_not_leak_truth 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_sensor_graph_must_not_leak_truth(self):
        obs = scan_observations()
        panel.validate_lidar_graph(obs)
        for name in ('external_trial_observer','el_native_controller','eval_lidar_noise'):
            for topic in ('/tf', '/tf_static', '/car_state/odom_GT', '/car_state/pose_GT', '/sim/obstacles'):
                changed = scan_observations()
                changed['ros_graph'][1][name]['subscribed'].append(topic)
                with self.assertRaises(ValueError):
                    panel.validate_lidar_graph(changed)
        with self.assertRaises(ValueError):
            panel.validate_lidar_graph(obs, require_display=True)
        for name in ('rviz', 'rviz2'):
            obs = display_observations(name)
            panel.validate_lidar_graph(obs, require_display=True)
            for node in (name, 'transform_listener_impl_1'):
                changed = display_observations(name)
                changed['ros_graph'][0][node]['subscribed'].append('/tf')
                with self.assertRaises(ValueError):
                    panel.validate_lidar_graph(changed)
            helper = dict(subscribed=['/initialpose'], published=['/rosout', '/parameter_events'])
            obs['ros_graph'][0]['manual_relocalization'] = helper
            panel.validate_lidar_graph(obs, require_display=True)
            for key, bad in [('subscribed', '/car_state/pose_GT'), ('published', '/drive')]:
                helper[key].append(bad)
                with self.assertRaises(ValueError):
                    panel.validate_lidar_graph(obs, require_display=True)
                helper[key].pop()
            obs['ros_graph'][0]['display_publishers']['/el/display_tf'].append('bridge')
            with self.assertRaises(ValueError):
                panel.validate_lidar_graph(obs)
        obs = scan_observations()
        obs['ros_graph'][2]['drive_publishers'].append('foreign')
        with self.assertRaises(ValueError):
            panel.validate_lidar_graph(obs)

    # test_no_stitching_and_no_partial_laps 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_no_stitching_and_no_partial_laps(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = root/'test'
            drive = folder/'drive'
            drive.mkdir(parents=True)
            exe = root/'el_controller'
            exe.write_bytes(b'test')
            obs = scan_observations()
            (drive/'observations.json').write_text(json.dumps(obs))
            (drive/'artifacts.json').write_text(json.dumps(
                dict(seed=1, obstacle_count=5, files={'/build/el_controller':panel.digest(exe)})))
            settings = dict(max_speed=panel.SPEED, mode='scenario', residual_checkpoint='',scenario_race_tln=False,
                            scenario_adaptive_compute=True, scenario_same_side_pairs=True,
                            scenario_smooth_entry=True, scenario_smooth_exit=True,
                            scenario_hybrid_control=True, scenario_verify_track_join=True)
            (drive/'settings.json').write_text(json.dumps(settings))
            (drive/'control.csv').write_text('compute_ms\n4\n6\n')
            (drive/'control.csv.boxes.csv').write_text(
                'age_s,side_m,fit_rms_m,fit_samples\n0,.20,.01,10\n.1,.51,.02,8\n')
            (folder/'race-manager.log').write_text('picking 5 per lap\n' +
                '\n'.join(f'lap {i} [test]: 4 obstacles' for i in range(10)))
            laps = [dict(lap=i+1, session=1+i//5, partial=False, total=0, time=11.) for i in range(10)]
            laps.append(dict(session=None, partial=True, total=0, time=.5))
            race = dict(seed=1, map='berlin', time_limit_s=180., session_max_laps=10,
                        session_restart_back_m=3., laps=laps, teleports=[{}], collisions={'total':1},
                        sessions=[dict(id=1, lap_count=5, best_lap=11., ended_by='collision'),
                                  dict(id=2, lap_count=5, best_lap=11., ended_by=None)])
            (folder/'race_result_test.json').write_text(json.dumps(race))
            row = panel.result(folder, 5, 1)
            self.assertFalse(row['completed'])
            self.assertEqual(row['highest_lap_count'], 5)
            self.assertEqual(row['laps'], [11.] * 10)
            self.assertEqual(row['actual_counts'][0], 4)
            self.assertEqual(row['compute_ms'], 5.)
            self.assertEqual(row['fresh_fits'], 1)
            self.assertEqual(row['median_side_m'], .20)
            obs['noisy_scan_frames'] = 0
            (drive/'observations.json').write_text(json.dumps(obs))
            with self.assertRaises(ValueError):
                panel.result(folder, 5, 1)


if __name__ == '__main__':
    unittest.main()
