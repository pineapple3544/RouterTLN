"""Install the original instructor files and audit the offline deployment."""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'experiments/berlin-official'))
import final_panel as panel

HOME = Path('/home/misys')
STACK = HOME/'forza_ws/race_stack'


# paths 함수는 KN_Yeon 담당 (Git 이력 기준)
def paths(source, target):
    yield STACK/source
    yield Path(target)
    if source.endswith('/sim.yaml'):
        yield STACK/'install/stack_master/share/stack_master/config/SIM/sim.yaml'


# install 함수는 KN_Yeon 담당 (Git 이력 기준)
def install(archive):
    with tempfile.TemporaryDirectory() as tmp:
        panel.unpack_settings(archive, Path(tmp))
        for source, target in panel.MOUNTS.items():
            for dest in paths(source, target):
                if not dest.is_file() or STACK not in dest.resolve().parents:
                    raise ValueError(f'Unexpected course image path {dest}')
                shutil.copyfile(Path(tmp)/source, dest)
                if panel.digest(dest) != panel.digest(Path(tmp)/source):
                    raise ValueError(f'Copy failed: {dest}')


# verify 함수는 KN_Yeon 담당 (Git 이력 기준)
def verify(complete=False):
    # git 함수는 KN_Yeon 담당 (Git 이력 기준)
    def git(*args):
        return subprocess.check_output(['git', '-C', ROOT, *args])

    release = json.loads((HOME/'.routertln-package').read_text())
    if (git('rev-parse', 'HEAD').decode().strip() != release['commit']
            or git('log', '--stat') != (HOME/'git_commit_history.txt').read_bytes()
            or git('status', '--porcelain', '--untracked-files=no')):
        raise ValueError('Source code or Git history mismatch')
    git('fsck', '--connectivity-only', '--no-dangling')
    if (release['archive'] != panel.ARCHIVE_SHA or release['files'].keys() != panel.MOUNTS.keys()
            or panel.digest(Path('/build/el_controller')) != release['controller']):
        raise ValueError('Wrong archive, controller or settings manifest')
    for src, dest in panel.MOUNTS.items():
        for path in paths(src, dest):
            if panel.digest(path) != release['files'][src]:
                raise ValueError(f'Unexpected course file: {path}')
    for name in ['install_final_demo.sh', 'run_demo.sh']:
        if not os.access(HOME/name, os.X_OK):
            raise ValueError(f'Cannot run {name}')
    text = (HOME/'README.md').read_text()
    for heading in ['레이스 스택 사용법', '변경 사항들', '내부 조사가 요구되는 파일들', '자체 평가 결과']:
        if f'[{heading}]' not in text:
            raise ValueError(f'Missing README section: {heading}')
    for k in (1, 3, 5):
        for metric in ('highest_lap_count', 'best_lap_time'):
            if f'obs{k}_{metric}' not in text:
                raise ValueError('Missing README score field')
    missing = []
    for name in ('final_demo.mp4', 'final_presentation.pdf'):
        if name not in release['media']:
            missing.append(name)
            continue
        with (HOME/name).open('rb') as f:
            sha = hashlib.sha256()
            for part in iter(lambda: f.read(1024*1024), b''):
                sha.update(part)
        if sha.hexdigest() != release['media'][name]:
            raise ValueError(f'Media mismatch: {name}')
    print(f"Verified {release['commit']} and the five course files.")
    if missing:
        print('Missing submission media:', ', '.join(missing))
        if complete:
            raise SystemExit(1)


if __name__ == '__main__':
    if sys.argv[1] in ('--check', '--check-submission'):
        verify(sys.argv[1] == '--check-submission')
    else:
        install(Path(sys.argv[1]))
