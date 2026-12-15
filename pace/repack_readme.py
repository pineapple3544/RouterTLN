"""Pack the guide and optionally the updated Git bundle into the course installer."""
from pathlib import Path
import hashlib
import io
import json
import sys
import tarfile
import tempfile

home = Path('/home/misys')
readme = sys.stdin.buffer.read()
original = (home / 'README.md').read_bytes()
installer = home / 'install_final_demo.sh'
binary = hashlib.sha256(Path('/build/el_controller').read_bytes()).hexdigest()
if binary == 'd57614d6e8d339a9b3bc852ff314ec5f96898acd359e27462a05c8f376cebeb6':
    # Keep the installed Berlin build's own code references, media and lap times.
    marker = '## [변경 사항들]'.encode()
    guide = readme.split(marker, 1)[0]
    guide = guide.replace(b'GeoPilot Pace', b'GeoPilot')
    readme = guide + marker + original.split(marker, 1)[1]
elif binary != '2543a72cd58ce244b4213300f74dc467e145ef2ccf5aa5bd2ab5a906c24d467e':
    raise SystemExit('Unsupported controller. Image unchanged.')
if binary.encode() not in readme or len(readme) < 4096:
    raise SystemExit('README does not match the controller.')

def digest(data):
    h = hashlib.sha256()
    for chunk in iter(lambda: data.read(2**20), b''):
        h.update(chunk)
    return h.hexdigest().encode()

def member(name, size, mode):
    obj = tarfile.TarInfo(name)
    obj.size, obj.mode = size, mode
    return obj

updates = {}
docs = ()
history = sys.argv[1:] == ['--history']
if history:
    docs = ('git_commit_history_branches.txt',)
if sys.argv[1:] == ['--presentation']:
    manifest = home / '.routertln-package'
    package = json.loads(manifest.read_text())
    docs = ('final_presentation.pdf', 'final_presentation.pptx', 'presentation.sha256')
    for name in docs[:2]:
        with (home / name).open('rb') as stream:
            package['media'][name] = digest(stream).decode()
    manifest.write_text(json.dumps(package, indent=2) + chr(10))
    updates['package.json'] = manifest
if sys.argv[1:] == ['--session']:
    manifest = home / '.routertln-package'
    package = json.loads(Path('/tmp/session-package.json').read_text())
    installed = json.loads(manifest.read_text())
    for name in ('final_presentation.pdf', 'final_presentation.pptx'):
        if name in installed.get('media', {}):
            with (home / name).open('rb') as stream:
                actual = digest(stream).decode()
            if actual != installed['media'][name]:
                raise ValueError(f'Media mismatch: {name}')
            package['media'][name] = actual
    manifest.write_text(json.dumps(package, indent=2) + chr(10))
    updates = {'source.bundle': Path('/tmp/session-source.bundle'), 'package.json': manifest}

with installer.open('rb') as src, tempfile.TemporaryFile() as archive:
    header = b''
    for line in src:
        header += line
        if line == b'__ROUTERTLN_ARCHIVE__\n':
            break
        if len(header) > 65536:
            raise ValueError('Unexpected installer format')
    pos = src.tell()
    old_hash = digest(src)
    if header.count(old_hash) != 1:
        raise ValueError('Bad embedded installer checksum')
    if history:
        anchor = b'git -C "$repo" log --stat > "$home/git_commit_history.txt"'
        install = b'install -m644 "$work/git_commit_history_branches.txt" "$home/git_commit_history_branches.txt"'
        if header.count(anchor) != 1:
            raise ValueError('Unknown Git installation step')
        if install not in header:
            header = header.replace(anchor, anchor + b'\n' + install)
    elif docs:
        old = b'for file in final_demo.mp4 final_presentation.pdf; do'
        new = b'for file in final_demo.mp4 final_presentation.pdf final_presentation.pptx presentation.sha256; do'
        header = header.replace(old, new)
        if header.count(new) != 1:
            raise ValueError('Unknown media installation loop')
    src.seek(pos)
    seen = 0
    with tarfile.open(fileobj=src, mode='r|', bufsize=2**20) as inp, tarfile.open(fileobj=archive, mode='w') as out:
        for entry in inp:
            if entry.name in docs:
                continue
            if entry.name == 'README.md':
                entry.size = len(readme)
                out.addfile(entry, io.BytesIO(readme))
                seen += 1
            elif entry.name == 'final_demo.mp4' and sys.argv[1:] == ['--session']:
                # A session-to-session upgrade already has the demo. Add it once below.
                if digest(inp.extractfile(entry)).decode() != package['media']['final_demo.mp4']:
                    raise ValueError('Unexpected video in the old installer')
                continue
            elif entry.name in updates:
                source = updates.pop(entry.name)
                entry.size = source.stat().st_size
                with source.open('rb') as stream:
                    out.addfile(entry, stream)
            else:
                out.addfile(entry, inp.extractfile(entry) if entry.isfile() else None)
        for name in docs:
            out.add(home / name, arcname=name, recursive=False)
        if sys.argv[1:] == ['--session']:
            out.add(home / 'final_demo.mp4', arcname='final_demo.mp4', recursive=False)
    if updates:
        raise ValueError('Missing source bundle or manifest in installer')
    if seen != 1:
        raise ValueError('Installer does not have a unique README')
    size = archive.tell()
    archive.seek(0)
    header = header.replace(old_hash, digest(archive))
    archive.seek(0)
    with tempfile.TemporaryFile() as result:
        result.write(header)
        for block in iter(lambda: archive.read(2**20), b''):
            result.write(block)
        result.seek(0)
        with tarfile.open(fileobj=sys.stdout.buffer, mode='w|', bufsize=2**20) as output:
            if not history:
                output.addfile(member('README.md', len(readme), 0o644), io.BytesIO(readme))
            output.addfile(member(installer.name, len(header)+size, 0o755), result)
