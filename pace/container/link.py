"""Switch just the home symlink after validating a private viewer deployment."""
from pathlib import Path
import os
import re
import sys
import tempfile

home = Path('/home/misys')
link = home/'run_demo.sh'
original = home/'RouterTLN/docker/final-demo/run_demo.sh'
entry = Path('container/run_demo.sh')
op = sys.argv[1]


def private(path):
    if (path.parent != home or not re.fullmatch(r'\.geopilot-view-[A-Za-z0-9]{8}', path.name)
            or path.is_symlink() or not path.is_dir() or path.stat().st_uid != os.getuid()):
        raise SystemExit('Unrecognized viewer directory')
    return path


def retire(root):
    # Leave any unexpected files untouched, including user-added logs.
    auth = Path('/dev/shm')/root.name
    if auth.is_dir() and not auth.is_symlink() and auth.stat().st_uid == os.getuid():
        for name in ('authority', 'display'):
            (auth/name).unlink(missing_ok=True)
        if not any(auth.iterdir()):
            auth.rmdir()
    files = [entry, Path('pace/viewer.sh'), Path('scripts/official_berlin_trial.py')]
    files.extend(Path('docker/final-demo')/name for name in
                 ('demo.py', 'manager_view.py', 'demo_evidence.py', 'berlin.rviz', 'manual_reset.py'))
    files.extend(Path('experiments/berlin-official')/name for name in
                 ('final_panel.py', 'pristine_panel.py'))
    for name in files:
        path = root/name
        if path.parent.resolve() == path.parent and (path.is_file() or path.is_symlink()):
            path.unlink()
    for folder in ('container', 'pace', 'scripts', 'docker/final-demo', 'docker',
                   'experiments/berlin-official', 'experiments', '.'):
        path = root/folder
        if path.resolve() == path and path.is_dir() and not any(path.iterdir()):
            path.rmdir()


if not link.is_symlink() or not original.is_file():
    raise SystemExit('Expected the original Pace launcher symlink. No changes made.')
current = Path(os.readlink(link))
if op == 'discard':
    stage = private(Path(sys.argv[2]))
    if current != stage/entry:
        retire(stage)
    sys.exit(0)
old = None
if current != original:
    if current != current.parent.parent/entry:
        raise SystemExit('Custom launcher detected. No changes made.')
    old = private(current.parent.parent)
if op == 'check':
    sys.exit(0)
if op == 'restore':
    target = original
elif op == 'install':
    target = private(Path(sys.argv[2]))/entry
    if not target.is_file() or not os.access(target, os.X_OK):
        raise SystemExit('Viewer is incomplete')
else:
    raise SystemExit('Unknown operation')
if current != target:
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        new = Path(tmp)/'run_demo.sh'
        new.symlink_to(target)
        if os.readlink(link) != str(current):
            raise SystemExit('Launcher changed during installation. Retry.')
        os.replace(new, link)
    if old:
        retire(old)
if op == 'restore':
    print('Original /home/misys/run_demo.sh symlink restored.')
