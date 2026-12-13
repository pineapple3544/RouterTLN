"""The installed image runs a full session without code or model mounts."""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'experiments/berlin-official'))
import final_panel as panel
import stress_panel as stress


class InstalledImage(unittest.TestCase):
    # setUp 함수는 KN_Yeon 담당 (Git 이력 기준)
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.settings = Path(self.tmp.name)
        for name in panel.MOUNTS:
            path = self.settings/name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'    recipes:\n      - original\nscorer:\n  time_limit: 180\n')
        self.expected = {f: (self.settings/f).read_bytes() for f in panel.MOUNTS}

    # test_frozen_offline_runtime 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_frozen_offline_runtime(self):
        image = 'sha256:'+'1'*64
        runtime = dict(image=image, network='none', cpuset='', cpu_quota=0, nano_cpus=0)
        panel.check_runtime(runtime, image)
        for change in (dict(image='sha256:'+'0'*64), dict(network='bridge'), dict(cpuset='0-3'),
                       dict(cpu_quota=400000), dict(nano_cpus=2000000000)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                panel.check_runtime(dict(runtime, **change), image)
        with self.assertRaises(ValueError):
            panel.check_runtime(None, image)

    # test_stock_uses_installed_files 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_stock_uses_installed_files(self):
        self.assertEqual(panel.demo_mounts(self.settings, self.expected, 5, False), [])

    # test_continuous_can_mount_only_locked_recipe 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_continuous_can_mount_only_locked_recipe(self):
        name = stress.CFG
        path = self.settings/name
        path.write_bytes(stress.adapt(path.read_bytes(), 'continuous', 5))
        with self.assertRaises(ValueError):
            panel.demo_mounts(self.settings, self.expected, 5, False)
        self.assertEqual(panel.demo_mounts(self.settings, self.expected, 5, True),
                         ['-v', f'{path}:{panel.MOUNTS[name]}:ro'])
        with self.assertRaises(ValueError):
            panel.demo_mounts(self.settings, self.expected, 1, True)
        path.write_bytes(path.read_bytes().replace(b'180', b'360'))
        with self.assertRaises(ValueError):
            panel.demo_mounts(self.settings, self.expected, 5, True)

    # test_reject_changed_race_manager 함수는 KN_Yeon 담당 (Git 이력 기준)
    def test_reject_changed_race_manager(self):
        name = next(k for k in panel.MOUNTS if k.endswith('scorer.py'))
        (self.settings/name).write_bytes(b'changed')
        with self.assertRaises(ValueError):
            panel.demo_mounts(self.settings, self.expected, 5, True)


if __name__ == '__main__':
    unittest.main()
