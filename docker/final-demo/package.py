"""Build a self-contained offline installation kit from a clean Git commit."""
import argparse
import hashlib
import re
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from add_pdf import checksum, write_kit
from demo_evidence import ROOT, evidence, panel

HERE = Path(__file__).resolve().parent
MEDIA = ('final_demo.mp4', 'final_presentation.pdf')


# git 함수는 KN_Yeon 담당 (Git 이력 기준)
def git(*args):
    return subprocess.check_output(['git', '-C', ROOT, *args]).decode().strip()


# sources 함수는 KN_Yeon 담당 (Git 이력 기준)
def sources():
    paths = git('ls-files', 'CMakeLists.txt', 'include', 'src').splitlines()
    return ''.join(f'{checksum(ROOT/name)}  {name}\n' for name in sorted(paths))


# verified_sources 함수는 KN_Yeon 담당 (Git 이력 기준)
def verified_sources(manifest, annotated_from=None):
    if not annotated_from:
        return manifest == sources()
    # Keep the exact controller measured in the video. Permit only whole-line
    # author annotations added to the original tracked files, byte for byte.
    base = git('rev-parse', '--verify', annotated_from + '^{commit}')
    git('merge-base', '--is-ancestor', base, 'HEAD')
    paths = ['CMakeLists.txt', 'include', 'src']
    names = sorted(git('ls-files', *paths).splitlines())
    if names != sorted(git('ls-tree', '-r', '--name-only', base, '--', *paths).splitlines()):
        return False
    original = []
    label = re.compile(r'^[ \t]*// [^\r\n\\]+ 함수는 [^\r\n\\]+ 담당 \(Git 이력 기준\)\n'.encode(), re.M)
    for name in names:
        data = subprocess.check_output(['git', '-C', ROOT, 'show', f'{base}:{name}'])
        if label.sub(b'', (ROOT/name).read_bytes()) != data:
            return False
        original.append(f'{hashlib.sha256(data).hexdigest()}  {name}\n')
    return manifest == ''.join(original)


# compile_tracker 함수는 KN_Yeon 담당 (Git 이력 기준)
def compile_tracker(build):
    build.mkdir()
    subprocess.run(['docker', 'run', '--rm', '--network', 'none', '--pull=never', '--gpus', 'all',
                    '--user', f'{os.getuid()}:{os.getgid()}', '-e', 'HOME=/tmp',
                    '--tmpfs', '/tmp:mode=1777', '-v', f'{ROOT}:/workspace:ro',
                    '-v', f'{build}:/build', '--entrypoint', 'bash', 'misys:forza_full',
                    '/workspace/docker/final-demo/compile.sh'], check=True)
    (build/'source.sha256').write_text(sources())
    return build/'el_controller'


# package 함수는 KN_Yeon 담당 (Git 이력 기준)
def package(output, settings, binary, media, annotated_from=None):
    if git('status', '--porcelain', '--untracked-files=normal'):
        raise SystemExit('Package from a clean Git checkout so code and history match.')
    commit = git('rev-parse', 'HEAD')
    if output.exists():
        raise SystemExit(f'Choose an empty destination path. Already exists: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent.resolve()) as tmp:
        work = Path(tmp)
        files = work/'files'
        files.mkdir()
        panel.unpack_settings(settings, work/'original')
        binary = binary or compile_tracker(work/'build')
        if not verified_sources((binary.parent/'source.sha256').read_text(), annotated_from):
            raise ValueError('The selected controller was built from different source files')
        shutil.copyfile(binary, files/'el_controller')
        sha = checksum(files/'el_controller')
        release = dict(commit=commit, controller=sha, archive=panel.ARCHIVE_SHA,
                       files={name: checksum(work/'original'/name) for name in panel.MOUNTS},
                       media={})
        if media:
            if not media.is_dir() or not any((media/n).is_file() for n in MEDIA):
                raise ValueError('Expected final_demo.mp4 or final_presentation.pdf in the media folder')
            for name in MEDIA:
                if (media/name).is_file():
                    release['media'][name] = checksum(media/name)
        scores = evidence(panel.HERE/'lidar-only/regular', media, sha)
        home = (HERE/'HOME.md').read_text().rstrip()+'\n\n'+scores
        home += f'\n소스 커밋 `{commit}`\n\n실행 파일 SHA-256 `{sha}`\n'
        (files/'README.md').write_text(home)
        (files/'package.json').write_text(json.dumps(release, indent=2)+'\n')
        shutil.copyfile(settings, files/'final_setting.tar.gz')
        git('bundle', 'create', str(files/'source.bundle'), 'HEAD')
        if git('rev-parse', 'HEAD') != commit or git('status', '--porcelain'):
            raise RuntimeError('Source changed while preparing the kit')
        payload = {path.name: path for path in files.iterdir()}
        payload.update({name: media/name for name in release['media']})
        write_kit(output, work, HERE, (HERE/'installer.sh.in').read_bytes(), payload)
    print(f'Prepared {output} from {commit}, controller {sha}')
    print(f'Install the image with bash {output}/build.sh')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='new folder, e.g. runs/berlin-kit')
    parser.add_argument('--settings', type=Path, default=ROOT.parent/'final_setting.tar.gz')
    parser.add_argument('--binary', type=Path, help='frozen tracker with adjacent source.sha256')
    parser.add_argument('--media', type=Path, help='submission files and corresponding raw race logs')
    parser.add_argument('--annotated-from', help='verify a pre-annotation controller against its Git source commit')
    args = parser.parse_args()
    if args.annotated_from and not args.binary:
        parser.error('--annotated-from requires --binary')
    package(args.output.resolve(), args.settings.resolve(), args.binary, args.media, args.annotated_from)
