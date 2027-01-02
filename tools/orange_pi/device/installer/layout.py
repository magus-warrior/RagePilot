"""Release file layout, integrity calculation and verification using the trusted checkout key."""

import base64
import hashlib
import json
import os
import stat

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

from .assets import LOCK, ROOT, expand, sha

RELEASES = ROOT / 'releases'
VERSION = '0.6.1-dev'
VARIANTS = ('int8', 'cpu', 'web')
CONTROL = {'manifest.json', 'manifest.sig'}
BASE = (
    'apex',
    'claim',
    'status.py',
    'tools/__init__.py',
    'tools/stability.py',
    'units/ragepilot-setup.service',
    'units/ragepilot-status.service',
    'static/app.js',
    'static/style.css',
    'static/index.html',
)
VISION = (
    'detect.py',
    'partner/__init__.py',
    'watch-code',
    'partner/clip.py',
    'partner/player.py',
    'partner/player.html',
    'partner/player.css',
    'partner/player.js',
    'partner/client.py',
    'partner/dashboard.py',
    'partner/simulation.py',
    'partner/demo.py',
    'partner/demo.html',
    'partner/demo.css',
    'partner/demo.js',
    'partner/apex-vision.js',
    'tests/__init__.py',
    'tests/fixture.py',
    'tests/service.py',
    'tests/stream_lab.py',
    'tests/road_packets.py',
    'tools/benchmark.py',
    'units/ragepilot-apex.service',
)


def source_list(backend):
    yield from BASE
    for name in (
        '__init__',
        'boot',
        'client',
        'identity',
        'links',
        'nmclient',
        'server',
        'settings',
        'verify',
    ):
        yield 'setup/' + name + '.py'
    if backend != 'web':
        yield from VISION
        for name in (
            '__init__',
            'child',
            'daemon',
            'decoder',
            'fast',
            'ipc',
            'mailbox',
            'results',
            'return_link',
            'replay_worker',
            'spec',
            'supervisor',
            'thermal',
            'tracking',
            'transport',
            'worker',
        ):
            yield 'vision/' + name + '.py'
        if backend == 'int8':
            yield 'vision/rockchip.py'


def source_hash(backend):
    return hash_entries((path, sha(ROOT / path)) for path in source_list(backend))


def hash_entries(items):
    return hashlib.sha256(json.dumps(sorted(items), separators=(',', ':')).encode()).hexdigest()


def mode(path):
    return 0o500 if path in ('claim', 'apex', 'watch-code') else 0o400


def assemble(folder, cache, backend, offline=True):
    def put(name, data):
        dest = folder / name
        parent = folder
        for part in dest.parent.relative_to(folder).parts:
            parent = parent / part
            parent.mkdir(mode=0o700, exist_ok=True)
        with dest.open('xb') as f:
            f.write(data)
        dest.chmod(mode(name))

    for name in source_list(backend):
        put(name, (ROOT / name).read_bytes())
    if backend != 'web':
        put('inference.conf', ('BACKEND=' + backend + '\n').encode())
    for name, data in expand(cache, backend, offline):
        put(name, data)


def tree_hash(folder):
    items = []
    for path in folder.rglob('*'):
        name = path.relative_to(folder).as_posix()
        st = path.lstat()
        if st.st_uid != os.getuid() or path.is_symlink():
            raise ValueError('Unexpected owner or symlink in ' + name)
        if path.is_dir():
            if st.st_mode & 0o077:
                raise ValueError('Non-private directory in release')
            items.append((name + '/', 'dir'))
            continue
        if not stat.S_ISREG(st.st_mode) or st.st_nlink != 1 or stat.S_IMODE(st.st_mode) != mode(name):
            raise ValueError('Unexpected file or permissions in ' + name)
        if name not in CONTROL:
            items.append((name, sha(path)))
    return hash_entries(items)


def manifest(folder, backend):
    return dict(
        version=VERSION,
        format=1,
        backend=backend,
        source=source_hash(backend),
        assets=sha(LOCK),
        tree=tree_hash(folder),
    )


def read_signed(document, sig):
    public = Ed25519PublicKey.from_public_bytes(bytes.fromhex((RELEASES / 'builder.pub').read_text().strip()))
    public.verify(base64.b64decode(sig.strip(), validate=True), document)
    meta = json.loads(document)
    if meta.get('format') != 1 or meta.get('backend') not in VARIANTS:
        raise ValueError('Unsupported release')
    return meta


def release(backend):
    doc = (RELEASES / f'{backend}.json').read_bytes()
    sig = (RELEASES / f'{backend}.sig').read_bytes()
    meta = read_signed(doc, sig)
    if meta['backend'] != backend or meta['source'] != source_hash(backend) or meta['assets'] != sha(LOCK):
        raise ValueError('Source or lock file differs from this signed build')
    return meta, doc, sig


def installed(folder):
    if (
        folder.is_symlink()
        or not folder.is_dir()
        or folder.stat().st_uid != os.getuid()
        or folder.stat().st_mode & 0o077
    ):
        raise ValueError('Expected private release directory')
    doc = (folder / 'manifest.json').read_bytes()
    signature = (folder / 'manifest.sig').read_bytes()
    data = read_signed(doc, signature)
    if tree_hash(folder) != data['tree']:
        raise ValueError('Release integrity check failed')
    return data
