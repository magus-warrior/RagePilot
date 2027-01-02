"""Only allowlisted, hash-checked assets enter a release. No package or model discovery at runtime."""

import hashlib
import json
import os
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path, PurePosixPath

from tools.convert_cpu import run as convert

ROOT = Path(__file__).resolve().parents[1]
LOCK = ROOT / 'installer/assets.json'
CACHE = Path.home() / '.cache/ragepilot-apex/assets'


def sha(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'Expected a regular file: {path.name}')
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def specifications():
    pins = json.loads(LOCK.read_text())
    if any(Path(item['name']).name != item['name'] for item in pins):
        raise ValueError('Invalid asset name')
    return pins


def group(backend):
    return [
        p
        for p in specifications()
        if p['group'] in (('web',) if backend == 'web' else ('web', 'common', backend))
    ]


def choose(cache, backend):
    if backend != 'auto':
        return backend
    return 'int8' if (cache / 'librknnrt.so').is_file() else 'cpu'


def validate(path, pin):
    if not path.exists() or path.stat().st_size != pin['size'] or sha(path) != pin['sha256']:
        raise ValueError('Missing or changed asset: ' + path.name)


def cached(cache, item, offline, source=None):
    dst = cache / item['name']
    if dst.exists() or dst.is_symlink():
        validate(dst, item)
        return dst
    if source is None and (offline or not item['url']):
        raise FileNotFoundError('Offline asset missing: ' + dst.name)
    with tempfile.TemporaryDirectory(dir=cache) as tmp:
        part = Path(tmp) / item['name']
        if source is None:
            print('Fetching pinned', dst.name, flush=True)
            subprocess.run(
                [
                    '/usr/bin/curl',
                    '--proto',
                    '=https',
                    '--proto-redir',
                    '=https',
                    '--fail',
                    '--location',
                    '--silent',
                    '--show-error',
                    '--max-filesize',
                    str(item['size']),
                    '--retry',
                    '2',
                    '--max-time',
                    '180',
                    '--output',
                    str(part),
                    item['url'],
                ],
                check=True,
            )
        else:
            validate(source, item)
            shutil.copyfile(source, part)
        validate(part, item)
        part.chmod(0o400)
        os.link(part, dst)
    return dst


def ensure(cache, backend, offline):
    cache.mkdir(mode=0o700, parents=True, exist_ok=True)
    if cache.is_symlink() or cache.stat().st_uid != os.geteuid() or cache.stat().st_mode & 0o022:
        raise ValueError('Use a private asset directory owned by the current user')
    selected = group(backend)
    derived = [item for item in selected if item['name'].startswith('model.ncnn.')]
    if any(not (cache / item['name']).exists() for item in derived) and not offline:
        wheel, model = sorted(
            (cached(cache, item, offline) for item in specifications() if item['group'] == 'build'),
            key=lambda f: f.suffix != '.whl',
        )
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            dest = Path(tmp) / 'converted'
            convert(model, wheel, dest)
            for item in derived:
                cached(cache, item, True, dest / item['name'])
    return [(item, cached(cache, item, offline)) for item in selected]


def wheel_files(path, web):
    with zipfile.ZipFile(path) as archive:
        for info in archive.infolist():
            p = PurePosixPath(info.filename)
            if info.is_dir():
                continue
            if (
                p.is_absolute()
                or '..' in p.parts
                or p.as_posix() != info.filename
                or (info.external_attr >> 16) & 0o170000 == 0o120000
            ):
                raise ValueError('Unsafe archive data')
            if any(
                t in p.parts for t in ('tests', 'test', 'benchmarks', '__pycache__', 'include', 'model_zoo')
            ):
                continue
            if p.parts[0].endswith('.dist-info'):
                if (
                    p.name in ('METADATA', 'WHEEL')
                    or 'license' in p.as_posix().lower()
                    or 'notice' in p.name.lower()
                ):
                    yield 'notices/' + p.as_posix(), archive.read(info)
                continue
            if p.parts[0].endswith('.data') or p.suffix in ('.pyc', '.pyi', '.h', '.a', '.pxd', '.pyx', '.c'):
                continue
            if not web and p.parts[0] not in (
                'numpy',
                'numpy.libs',
                'PIL',
                'pillow.libs',
                'ncnn',
                'ncnn.libs',
            ):
                raise ValueError('Unexpected wheel path')
            if p.parts[0] == 'ncnn' and len(p.parts) > 2:
                continue
            yield ('web/' if web else 'runtime/') + p.as_posix(), archive.read(info)


def expand(cache, backend, offline):
    for pin, source in ensure(cache, backend, offline):
        if source.suffix == '.whl':
            yield from wheel_files(source, pin['group'] == 'web')
        elif pin['group'] == 'int8':
            name = {'librknnrt.so': 'rk/librknnrt.so', 'RKNN-LICENSE': 'notices/RKNN-LICENSE'}.get(
                source.name, 'rk/graph.rknn'
            )
            yield name, source.read_bytes()
        elif pin['group'] == 'cpu':
            yield 'models/yolox-s-cpu/' + source.name, source.read_bytes()
        else:
            yield 'fixtures/' + source.name, source.read_bytes()


def seed(cache):
    """Developer kit preparation, never called by the installer."""
    cache.mkdir(mode=0o700, parents=True, exist_ok=True)
    for item in specifications():
        name = item['name']
        if item['group'] == 'web':
            source = ROOT / '.wheels' / name
        elif name == 'yolox_s.onnx':
            source = ROOT.parent / 'vision-handoff/models' / name
        elif name in ('bus.jpg', 'coco_80_labels_list.txt'):
            source = ROOT / 'fixtures' / name
        elif name.startswith('model.ncnn.'):
            source = ROOT / 'models/yolox-s-cpu' / name
        elif item['group'] == 'int8' or name.startswith('pillow-'):
            folder = ROOT / 'baseline/sdk'
            if name.endswith('.whl'):
                source = folder / 'wheels' / name
            elif name.endswith('.rknn'):
                source = folder / 'exports' / name
            else:
                source = folder / ('LICENSE' if name == 'RKNN-LICENSE' else name)
        else:
            source = ROOT / 'baseline/ncnn/wheels' / name
        if item['group'] != 'build':
            cached(cache, item, True, source)
    print('Verified local cache at', cache)


if __name__ == '__main__':
    seed(CACHE)
