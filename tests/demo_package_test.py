"""Submission evidence must use a single conflict-free session per condition."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'docker/final-demo'))
import demo_evidence as demo
from berlin_graph_fixture import display_observations


class DemoEvidenceTest(unittest.TestCase):
    # test_same_session_even_if_shorter_attempt_is_faster 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_same_session_even_if_shorter_attempt_is_faster(self):
        race = {'map': 'berlin', 'seed': 719, 'time_limit_s': 180, 'session_max_laps': 10,
                'sessions': [{'id': 1, 'lap_count': 1, 'best_lap': 9.7},
                             {'id': 2, 'lap_count': 2, 'best_lap': 10.5}],
                'laps': [{'session': sid, 'time': t, 'partial': False, 'total': False}
                         for sid, t in [(1, 9.7), (2, 10.5), (2, 11.1)]]}
        self.assertEqual(demo.video_score(race), (719, 2, 10.5))
        race['sessions'][-1]['best_lap'] = 9.7
        with self.assertRaises(ValueError):
            demo.video_score(race)

    # test_no_video_does_not_claim_video_scores 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_no_video_does_not_claim_video_scores(self):
        with tempfile.TemporaryDirectory() as tmp:
            text = demo.evidence(Path(tmp), None, 'candidate')
            self.assertIn('obs5_highest_lap_count', text)
            self.assertIn('미첨부', text)
            self.assertNotIn('0.000', text)

    # test_unrelated_results_do_not_describe_new_binary 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_unrelated_results_do_not_describe_new_binary(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'manifest.json').write_text(json.dumps({'controller': 'prior'}))
            (d/'stage10.json').write_text(json.dumps({'passed': True, 'rows': []}))
            self.assertIn('미측정', demo.evidence(d, None, 'candidate'))

    # test_display_uses_estimates_in_map_frame 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_display_uses_estimates_in_map_frame(self):
        import demo as runner
        text = runner.VIEW.read_text()
        self.assertIn('Value: /el/lidar_view\n', text)
        self.assertIn('Value: /map\n', text)
        for forbidden in ('/evaluation/scan_noise', '/tf', '/car_state/', '/sim/obstacles'):
            self.assertNotIn(forbidden, text)
        self.assertNotIn('Value: /scan\n', text)
        displays, _, tools = text.partition('  Tools:\n')
        self.assertNotIn('/initialpose', displays)
        self.assertIn('    - Class: rviz_default_plugins/SetInitialPose\n      Topic: /initialpose\n', tools)
        self.assertEqual(text.count('/initialpose'), 1)
        self.assertNotIn('rviz_default_plugins/SetGoal', tools)
        self.assertNotIn('Value: /goal_pose\n', text)

    # test_media_needs_matching_noisy_runs 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_media_needs_matching_noisy_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'final_demo.mp4').write_bytes(b'fixture'*500)
            for k in (1, 3, 5):
                folder = d/f'obs{k}'
                (folder/'drive').mkdir(parents=True)
                race = dict(map='berlin', seed=719, time_limit_s=180, session_max_laps=10,
                            sessions=[dict(id=1, lap_count=1, best_lap=10.54)],
                            laps=[dict(session=1, time=10.54, partial=False, total=False)])
                (folder/'race_result_demo.json').write_text(json.dumps(race))
                artifacts = dict(seed=719, obstacle_count=k, files={'/build/el_controller': 'frozen'})
                (folder/'drive/artifacts.json').write_text(json.dumps(artifacts))
                obs = dict(display_observations(), noisy_scan_frames=1424 if k != 5 else 0)
                (folder/'drive/observations.json').write_text(json.dumps(obs))
            with self.assertRaisesRegex(ValueError, 'noisy'):
                demo.evidence(d, d, 'frozen')
            (d/'obs5/drive/observations.json').write_text(json.dumps(display_observations()))
            text = demo.evidence(d, d, 'frozen')
            self.assertEqual(text.count('10.540 s'), 3)
            self.assertEqual(text.count('_highest_lap_count | 1 |'), 3)
            with self.assertRaisesRegex(ValueError, 'Mismatched'):
                demo.evidence(d, d, 'other-controller')

    # test_attach_pdf_to_an_offline_kit_without_changing_scores 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_attach_pdf_to_an_offline_kit_without_changing_scores(self):
        import add_pdf
        import hashlib
        import tarfile
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            src = Path(demo.__file__).parent
            kit, out = root/'kit', root/'submission'
            work = root/'work'
            work.mkdir()
            files = {}
            for name in ('README.md', 'package.json', 'final_demo.mp4', 'source.bundle',
                         'final_setting.tar.gz', 'el_controller'):
                files[name] = work/name
                files[name].write_bytes(('fixture '+name).encode())
            files['README.md'].write_text('영상 주행. 발표 PDF 미첨부.\nobs3_best_lap_time 10.244 s')
            binary = add_pdf.checksum(files['el_controller'])
            movie = add_pdf.checksum(files['final_demo.mp4'])
            old = dict(commit='test', controller=binary, media={'final_demo.mp4': movie})
            files['package.json'].write_text(json.dumps(old))
            header = (src/'installer.sh.in').read_bytes()
            add_pdf.write_kit(kit, work, src, header, files)
            pdf = root/'notes.pdf'
            pdf.write_bytes(b'not a PDF')
            with self.assertRaisesRegex(ValueError, 'PDF'):
                add_pdf.attach(kit, pdf, out)
            self.assertFalse(out.exists())
            pdf.write_bytes(b'%PDF-1.7\n...test fixture...\n%%EOF\n')
            add_pdf.attach(kit, pdf, out)
            self.assertIn('미첨부', (kit/'README.md').read_text())
            self.assertEqual(json.loads((kit/'package.json').read_text()), old)
            meta = json.loads((out/'package.json').read_text())
            self.assertEqual(meta['controller'], binary)
            self.assertEqual(meta['media']['final_demo.mp4'], movie)
            self.assertEqual(meta['media']['final_presentation.pdf'], add_pdf.checksum(pdf))
            text = (out/'README.md').read_text()
            self.assertIn('obs3_best_lap_time 10.244 s', text)
            self.assertNotIn('미첨부', text)
            with (out/'install_final_demo.sh').open('rb') as f:
                before, body = f.read().split(b'\n__ROUTERTLN_ARCHIVE__\n', 1)
            self.assertIn(hashlib.sha256(body).hexdigest().encode(), before)
            import io
            with tarfile.open(fileobj=io.BytesIO(body)) as tar:
                self.assertEqual(tar.extractfile('package.json').read(), (out/'package.json').read_bytes())
                self.assertEqual(tar.extractfile('README.md').read(), (out/'README.md').read_bytes())
                self.assertEqual(tar.extractfile('final_presentation.pdf').read(), pdf.read_bytes())
                self.assertEqual(tar.extractfile('el_controller').read(), files['el_controller'].read_bytes())
                self.assertEqual(tar.extractfile('final_demo.mp4').read(), files['final_demo.mp4'].read_bytes())
            with self.assertRaises(FileExistsError):
                add_pdf.attach(kit, pdf, out)
            (kit/'run.sh').write_bytes(b'edited')
            with self.assertRaisesRegex(ValueError, 'checksum'):
                add_pdf.attach(kit, pdf, root/'other')


if __name__ == '__main__':
    unittest.main()
