"""Create a private, reproducible restore kit from signed releases and pinned files only."""

import argparse
import gzip
import hashlib
import io
import os
import tarfile
import tempfile
from pathlib import Path

from installer.assets import CACHE, ROOT, group, sha, validate
from installer.layout import release, source_list

# Never walk the checkout, a home directory, the developer SDK or an installed tree.
FILES = (
    'README.md',
    'DEVELOPMENT.md',
    'VALIDATION.md',
    'NETWORK_TESTS.md',
    'partner/README.md',
    'install.sh',
    'appliance',
    'installer/__init__.py',
    'installer/main.py',
    'installer/assets.json',
    'installer/assets.py',
    'installer/layout.py',
    'tools/__init__.py',
    'tools/convert_cpu.py',
    'releases/builder.pub',
)
PREFIX = 'apex-vision'


def contents(cache, local_int8):
    sources = set(FILES)
    assets = {}
    variants = ['cpu', 'web'] + (['int8'] if local_int8 else [])
    for backend in variants:
        release(backend)
        sources.update(source_list(backend))
        sources.update(f'releases/{backend}.{suffix}' for suffix in ('json', 'sig'))
        for item in group(backend):
            assets[item['name']] = item
    for name in sorted(sources):
        path = ROOT / name
        if path.resolve() != path or not path.is_file():
            raise ValueError('Missing source or invalid link: ' + name)
        yield (
            name,
            0o700 if name in ('appliance', 'install.sh', 'claim', 'apex', 'watch-code') else 0o600,
            path.read_bytes(),
        )
    for name, item in sorted(assets.items()):
        path = cache / name
        validate(path, item)
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != item['sha256']:
            raise ValueError('Changed while reading: ' + name)
        yield 'offline/' + name, 0o400, data


def create(dest, cache, local_int8=False):
    if os.path.lexists(dest):
        raise FileExistsError('Choose a new output filename')
    folders = set()
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        out = Path(tmp) / 'restore'
        with (
            out.open('xb') as sink,
            gzip.GzipFile(filename='', fileobj=sink, mode='wb', compresslevel=1, mtime=0) as stream,
            tarfile.open(fileobj=stream, mode='w|', format=tarfile.USTAR_FORMAT) as archive,
        ):
            out.chmod(0o600)
            for name, mode, data in contents(cache, local_int8):
                full = Path(PREFIX) / name
                for d in reversed(full.parents):
                    if d == Path('.') or d in folders:
                        continue
                    folder = tarfile.TarInfo(str(d))
                    folder.type = tarfile.DIRTYPE
                    folder.mode = 0o700
                    archive.addfile(folder)
                    folders.add(d)
                entry = tarfile.TarInfo(str(full))
                entry.size = len(data)
                entry.mode = mode
                archive.addfile(entry, io.BytesIO(data))
        with out.open('rb') as f:
            os.fsync(f.fileno())
        os.link(out, dest)
        print(sha(dest), dest)


if __name__ == '__main__':
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--assets', type=Path, default=CACHE)
    parser.add_argument(
        '--with-local-int8', action='store_true', help='Private restore for this authorized board only'
    )
    args = parser.parse_args()
    create(args.output, args.assets, args.with_local_int8)
