"""Attach a presentation to a portable kit without the course archive or a new build."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import tarfile
import tempfile

HOME_FILES = ('README.md', 'package.json')
TOOLS = ('Dockerfile', 'Dockerfile.dockerignore', 'build.sh', 'run.sh', 'run_berlin_rviz.sh', 'add_pdf.py')
INSTALLER = 'install_final_demo.sh'
PDF = 'final_presentation.pdf'
CORE = {'final_setting.tar.gz', 'source.bundle', 'el_controller', *HOME_FILES}
MARKER = b'__ROUTERTLN_ARCHIVE__\n'
DIGEST = b'@PAYLOAD_SHA256@'


# checksum 함수는 KN_Yeon 담당 (Git 이력 기준)
def checksum(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda: f.read(1024*1024), b''):
            h.update(data)
    return h.hexdigest()


# manifest 함수는 KN_Yeon 담당 (Git 이력 기준)
def manifest(folder):
    names = sorted((*TOOLS, *HOME_FILES, INSTALLER))
    return ''.join(f'{checksum(folder/name)}  {name}\n' for name in names)


# write_kit 함수는 KN_Yeon 담당 (Git 이력 기준)
def write_kit(output, work, source, header, files):
    if output.exists():
        raise FileExistsError(output)
    if header.count(DIGEST) != 1 or not header.endswith(b'\n'+MARKER):
        raise ValueError('Unexpected installer format')
    payload = work/'payload.tar'
    with tarfile.open(payload, 'x') as tar:
        for name, path in sorted(files.items()):
            tar.add(path.resolve(), arcname=name, recursive=False)
    kit = work/'assembled'
    kit.mkdir()
    with (kit/INSTALLER).open('xb') as f:
        f.write(header.replace(DIGEST, checksum(payload).encode()))
        with payload.open('rb') as tail:
            shutil.copyfileobj(tail, f)
    (kit/INSTALLER).chmod(0o755)
    for name in TOOLS:
        tool = source/name
        if name == 'run_berlin_rviz.sh' and not tool.is_file():
            tool = source.parents[1]/'scripts'/name
        shutil.copy2(tool, kit/name)
    for name in HOME_FILES:
        shutil.copyfile(files[name], kit/name)
    (kit/'SHA256SUMS').write_text(manifest(kit))
    kit.rename(output)


# unpack 함수는 KN_Yeon 담당 (Git 이력 기준)
def unpack(kit, work):
    if manifest(kit) != (kit/'SHA256SUMS').read_text():
        raise ValueError('Kit checksum mismatch')
    files = {}
    with (kit/INSTALLER).open('rb') as stream:
        header = bytearray()
        while not header.endswith(b'\n'+MARKER):
            line = stream.readline(4096)
            if not line or len(header) > 65536:
                raise ValueError('Missing installer marker')
            header.extend(line)
        header, n = re.subn(rb'[a-f0-9]{64}(?=  \$work/archive)', DIGEST, bytes(header))
        if n != 1:
            raise ValueError('Invalid payload digest')
        with tarfile.open(fileobj=stream, mode='r|') as tar:
            for member in tar:
                name = member.name
                if name not in CORE | {PDF, 'final_demo.mp4'} or name in files or not member.isfile():
                    raise ValueError('Unexpected payload entry')
                files[name] = work/name
                with tar.extractfile(member) as f, files[name].open('xb') as dest:
                    shutil.copyfileobj(f, dest)
    if not CORE.issubset(files) or any(checksum(files[n]) != checksum(kit/n) for n in HOME_FILES):
        raise ValueError('Inconsistent payload')
    return header, files


# attach 함수는 KN_Yeon 담당 (Git 이력 기준)
def attach(kit, pdf, output):
    if output.exists():
        raise FileExistsError(output)
    with pdf.open('rb') as f:
        if f.read(5) != b'%PDF-':
            raise ValueError('Expected presentation notes in PDF format')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        work = Path(tmp)
        header, files = unpack(kit, work)
        release = json.loads(files['package.json'].read_text())
        release['media'][PDF] = checksum(pdf)
        files[PDF] = pdf
        files['package.json'].write_text(json.dumps(release, indent=2)+'\n')
        doc = files['README.md']
        doc.write_text(doc.read_text().replace(' 발표 PDF 미첨부.', ''))
        write_kit(output, work, kit, header, files)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pdf', type=Path)
    parser.add_argument('output', type=Path, help='a new kit directory')
    args = parser.parse_args()
    attach(Path(__file__).resolve().parent, args.pdf.resolve(), args.output.resolve())
    print(f'Run bash "{args.output}/build.sh" to install the updated kit.')
