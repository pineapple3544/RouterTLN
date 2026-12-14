"""Build the self-contained installer using this clone's Git objects, offline."""
from __future__ import annotations

import hashlib
import json
import lzma
from pathlib import Path
import shutil
import subprocess as sp
import sys
import tarfile
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path(sp.check_output(['git', '-C', HERE, 'rev-parse', '--show-toplevel'], text=True).strip())
PAYLOAD = HERE / 'payload'


# digest 함수는 KN_Yeon 담당
def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            value.update(block)
    return value.hexdigest()


# git 함수는 KN_Yeon 담당
def git(directory, *args):
    return sp.check_output(['git', '-C', directory, *args], text=True).strip()


# assemble 함수는 KN_Yeon 담당
def assemble(folder):
    release = json.loads((PAYLOAD / 'package.json').read_text())
    commit = release['commit']
    if git(ROOT, 'rev-parse', '--is-shallow-repository') != 'false':
        raise SystemExit('Use a full Git clone. In a shallow clone run git fetch --unshallow origin first.')
    if git(ROOT, 'rev-parse', '--verify', commit + '^{commit}') != commit:
        raise SystemExit('Missing the benchmarked source revision.')
    git(ROOT, 'merge-base', '--is-ancestor', commit, 'HEAD')
    if digest(PAYLOAD / 'final_setting.tar.gz') != release['archive']:
        raise SystemExit('Course settings do not match package.json.')
    if digest(PAYLOAD / 'final_demo.mp4') != release['media']['final_demo.mp4']:
        raise SystemExit('Demonstration video checksum mismatch.')
    folder.mkdir(exist_ok=False)
    with tempfile.TemporaryDirectory(prefix='pace-assembly-', dir=folder) as scratch:
        work = Path(scratch)
        with lzma.open(PAYLOAD / 'el_controller.xz', 'rb') as src, (work / 'el_controller').open('xb') as dst:
            shutil.copyfileobj(src, dst)
        if digest(work / 'el_controller') != release['controller']:
            raise SystemExit('Controller checksum mismatch.')
        # Pin HEAD in a temporary local mirror. Leave the checkout and every ref in it alone.
        mirror = work / 'local.git'
        git(ROOT, 'clone', '--quiet', '--bare', '--shared', '--no-tags', str(ROOT), str(mirror))
        git(mirror, 'update-ref', '--no-deref', 'HEAD', commit)
        git(mirror, '-c', 'pack.threads=2', 'bundle', 'create', str(work / 'source.bundle'), 'HEAD')
        if git(mirror, 'bundle', 'list-heads', str(work / 'source.bundle'), 'HEAD') != commit + ' HEAD':
            raise SystemExit('Git bundle points at the wrong revision.')
        header = sp.check_output(['git', '-C', ROOT, 'show', commit + ':docker/final-demo/installer.sh.in'])
        if header.count(b'@PAYLOAD_SHA256@') != 1:
            raise SystemExit('Unknown installation script.')
        tar_path = work / 'package.tar'
        with tarfile.open(tar_path, 'x') as data:
            for name in ('README.md', 'el_controller', 'final_setting.tar.gz', 'package.json', 'source.bundle', 'final_demo.mp4'):
                source = work if name in ('el_controller', 'source.bundle') else PAYLOAD
                data.add(source / name, arcname=name, recursive=False)
        installer = folder / 'install_final_demo.sh'
        with installer.open('xb') as out, tar_path.open('rb') as data:
            out.write(header.replace(b'@PAYLOAD_SHA256@', digest(tar_path).encode()))
            shutil.copyfileobj(data, out)
        installer.chmod(0o755)
    shutil.copy2(HERE / 'Dockerfile', folder / 'Dockerfile')
    print(f'Prepared {commit} at {folder}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('Usage: python3 assemble.py EMPTY_OUTPUT_PATH')
    assemble(Path(sys.argv[1]).resolve())
