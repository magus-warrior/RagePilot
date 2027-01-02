"""Install a signed, versioned developer release. Never provision or replace USB pairing."""

import argparse
import fcntl
import hashlib
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from cryptography.exceptions import InvalidSignature

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from installer.assets import CACHE, ROOT, choose, group, validate
from installer.layout import VARIANTS, assemble, installed, release

HOME = Path.home()
PREFIX = HOME / '.local/share/ragepilot-apex'
UNITS = HOME / '.config/systemd/user'
SETUP = ('ragepilot-status.service', 'ragepilot-setup.service')
ID = re.compile('versions/[0-9a-f]{20}')


def command(*args, check=True):
    return subprocess.run(args, check=check, text=True, timeout=20, stdin=subprocess.DEVNULL)


def services(*args, check=True):
    return command('systemctl', '--user', *args, check=check)


def provision_check(backend):
    if platform.machine() != 'aarch64' or sys.version_info[:2] != (3, 11):
        raise ValueError('Requires the tested ARM64 Python 3.11 userspace')
    import gi

    gi.require_version('NM', '1.0')
    from gi.repository import NM

    if not NM.Client:
        raise ValueError('Requires libnm')
    if backend == 'web':
        return
    gi.require_version('Gst', '1.0')
    gi.require_version('GstVideo', '1.0')
    from gi.repository import Gst

    for tool in ('bwrap', 'openssl', 'ffmpeg', 'ffprobe', 'ip'):
        if not shutil.which(tool):
            raise ValueError('Required program missing: ' + tool)
    Gst.init(None)
    for element in ('h264parse', 'h265parse', 'mppvideodec', 'appsrc', 'appsink'):
        if not Gst.ElementFactory.find(element):
            raise ValueError('Missing GStreamer element: ' + element)
    if not Path('/usr/lib/libyuv.so').is_file():
        raise ValueError('Missing libyuv')
    devices = [
        'mpp_service',
        'rga',
        'dri/renderD128',
        'dma_heap/system-dma32',
        'dma_heap/system-uncached',
        'dma_heap/system-uncached-dma32',
    ]
    if backend == 'int8':
        devices += ['dri/renderD129', 'dri/card1']
    for item in devices:
        path = Path('/dev') / item
        if not path.is_char_device() or not os.access(path, os.R_OK | os.W_OK):
            raise PermissionError('Missing device access: ' + item)


def probe(folder, full=False):
    args = ['/usr/bin/python3', '-EsB', '-m', 'setup.verify']
    if full:
        args.append('--full')
    subprocess.run(args, cwd=folder, timeout=70, stdin=subprocess.DEVNULL, check=True)


def read_link(prefix, name):
    path = prefix / name
    if not os.path.lexists(path):
        return None
    if not path.is_symlink():
        raise ValueError('Unmanaged selector ' + str(path))
    value = os.readlink(path)
    if not ID.fullmatch(value):
        raise ValueError('Unexpected selector target')
    return value


def sync_dir(directory):
    fd = os.open(directory, os.O_DIRECTORY | os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def replace_link(path, value):
    if value is None:
        if path.is_symlink():
            path.unlink()
    else:
        with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
            stage = Path(tmp) / 'link'
            stage.symlink_to(value)
            os.replace(stage, path)
    sync_dir(path.parent)


def safe_dir(path):
    path.mkdir(parents=True, mode=0o700, exist_ok=True)
    if (
        path.is_symlink()
        or not path.is_dir()
        or path.stat().st_uid != os.geteuid()
        or path.stat().st_mode & 0o077
    ):
        raise ValueError('Expected a private directory owned by the installer user: ' + str(path))


def verify_selected(prefix, target):
    if not target:
        raise ValueError('No such installed version')
    folder = prefix / target
    data = installed(folder)
    if target != 'versions/' + hashlib.sha256((folder / 'manifest.json').read_bytes()).hexdigest()[:20]:
        raise ValueError('Version selector does not match manifest')
    return data


def stage(prefix, cache, backend, offline, doc, sig):
    target = 'versions/' + hashlib.sha256(doc).hexdigest()[:20]
    folder = prefix / target
    if not os.path.lexists(folder):
        with tempfile.TemporaryDirectory(dir=prefix) as tmp:
            tree = Path(tmp) / 'stage'
            tree.mkdir(mode=0o700)
            assemble(tree, cache, backend, offline)
            for name, content in (('manifest.json', doc), ('manifest.sig', sig)):
                p = tree / name
                p.write_bytes(content)
                p.chmod(0o400)
            installed(tree)
            # Complete and sync the private tree before publishing its immutable name.
            for p in tree.rglob('*'):
                if p.is_file():
                    with p.open('rb') as f:
                        os.fsync(f.fileno())
                elif p.is_dir():
                    sync_dir(p)
            sync_dir(tree)
            tree.rename(folder)
            sync_dir(folder.parent)
    verify_selected(prefix, target)
    return target


def manage_web(prefix, adopt):
    """Only take over an explicitly selected, known prototype link."""
    UNITS.mkdir(mode=0o700, parents=True, exist_ok=True)
    safe_dir(HOME / '.local/state/ragepilot-setup')
    todo = []
    wants = UNITS / 'default.target.wants'
    wants.mkdir(mode=0o700, exist_ok=True)
    if wants.is_symlink() or UNITS.is_symlink():
        raise ValueError('Refusing an unexpected service directory link')
    for name in SETUP:
        unit = UNITS / name
        desired = prefix / 'current/units' / name
        existing = os.readlink(unit) if unit.is_symlink() else None
        if existing != str(desired) and os.path.lexists(unit):
            if not adopt or existing != str(HOME / 'vision-pi' / name):
                print('Preserving existing', name)
                continue
        enabled = wants / name
        old_want = os.readlink(enabled) if enabled.is_symlink() else None
        if os.path.lexists(enabled) and (
            not old_want
            or old_want not in (str(HOME / 'vision-pi' / name), str(desired), str(unit), '../' + name)
        ):
            raise ValueError('Unexpected service enablement: ' + name)
        todo.append((unit, existing, desired, enabled, old_want))
    return todo


def set_units(todo):
    if not todo:
        return
    before = []
    try:
        for unit, existing, desired, enabled, old_want in todo:
            before.append((unit, existing, enabled, old_want))
            replace_link(unit, desired)
            replace_link(enabled, '../' + unit.name)
        services('daemon-reload')
        for path, _, _, _ in before:
            services('is-enabled', '--quiet', path.name)
            services('restart', path.name)
        since = time.monotonic()
        while True:
            if time.monotonic() - since >= 1 and all(
                services('is-active', '--quiet', p.name, check=False).returncode == 0 for p, _, _, _ in before
            ):
                if (
                    not any(p.name == 'ragepilot-setup.service' for p, _, _, _ in before)
                    or Path(f'/run/user/{os.getuid()}/ragepilot-setup/claim.sock').is_socket()
                ):
                    break
            if time.monotonic() - since > 10:
                raise RuntimeError('Management service failed readiness checks')
            time.sleep(0.25)
    except BaseException:
        for path, existing, enabled, old_want in reversed(before):
            if existing is None:
                services('stop', path.name, check=False)
            replace_link(enabled, old_want)
            replace_link(path, existing)
        services('daemon-reload', check=False)
        raise


def select(prefix, target, activate, recover=False):
    """Test before switching and restore both selectors if service activation fails."""
    old = read_link(prefix, 'current')
    previous = read_link(prefix, 'previous')
    valid_old = old
    if old:
        try:
            verify_selected(prefix, old)
        except (InvalidSignature, ValueError, OSError):
            if not recover or target != previous:
                raise
            valid_old = None
    verify_selected(prefix, target)
    probe(prefix / target)
    try:
        if old != target:
            if old:
                replace_link(prefix / 'previous', valid_old)
            replace_link(prefix / 'current', target)
        activate()
    except BaseException:
        if old != target:
            replace_link(prefix / 'current', old)
            replace_link(prefix / 'previous', previous)
        raise


def main():
    os.umask(0o077)
    parser = argparse.ArgumentParser(prog='./install.sh', description=__doc__)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--dry-run', action='store_true', help='Check signed sources, cache and hardware')
    action.add_argument(
        '--check', action='store_true', help='Verify current release and test with loopback video'
    )
    action.add_argument('--rollback', action='store_true', help='Recheck and select the last working release')
    parser.add_argument('--backend', choices=('auto', *VARIANTS), default='auto')
    parser.add_argument('--assets', type=Path, help='Directory of pinned offline files')
    parser.add_argument(
        '--offline', action='store_true', help='Fail instead of fetching a missing CPU or web dependency'
    )
    parser.add_argument('--prefix', type=Path, default=PREFIX, help='Test destination, implies --stage-only')
    parser.add_argument(
        '--stage-only', action='store_true', help='Install and test files without touching any unit'
    )
    parser.add_argument(
        '--adopt-web', action='store_true', help='Migrate only the two known linked prototype pages'
    )
    args = parser.parse_args()
    if os.geteuid() == 0:
        parser.error('Run ./install.sh as the device owner, without sudo.')
    prefix = args.prefix.absolute()
    staging = args.stage_only or prefix != PREFIX
    cache = (args.assets or (ROOT / 'offline' if (ROOT / 'offline').is_dir() else CACHE)).absolute()
    backend = choose(cache, args.backend)
    if not args.check and not args.rollback:
        meta, doc, sig = release(backend)
        provision_check(backend)
        print(f'Apex Vision {meta["version"]} · {backend} · {prefix}', flush=True)
        missing = []
        for item in group(backend):
            path = cache / item['name']
            if path.exists():
                validate(path, item)
            else:
                missing.append(path.name)
                if args.offline or (item['url'] is None and backend == 'int8'):
                    raise FileNotFoundError('Offline file missing: ' + path.name)
        if args.dry_run:
            print('Verified source and preflight. Missing cache entries:', len(missing))
            print('No changes. Existing receiver and USB pairing are preserved.')
            return
    if args.check or args.rollback:
        if not prefix.is_dir():
            raise ValueError('Install a version first')
    safe_dir(prefix)
    safe_dir(prefix / 'versions')
    fd = os.open(prefix, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = read_link(prefix, 'current')
        if args.check:
            selected = verify_selected(prefix, old)
            provision_check(selected['backend'])
            probe(prefix / old, True)
            return
        if args.rollback:
            target = read_link(prefix, 'previous')
            verify_selected(prefix, target)
        else:
            target = stage(prefix, cache, backend, args.offline, doc, sig)
        todo = [] if staging else manage_web(prefix, args.adopt_web)

        def activate():
            if staging:
                return
            needs = [
                row
                for row in todo
                if old != target
                or row[1] != str(row[2])
                or row[4] is None
                or services('is-active', '--quiet', row[0].name, check=False).returncode
            ]
            set_units(needs)

        try:
            select(prefix, target, activate, recover=args.rollback)
        except BaseException:
            if todo:
                services('daemon-reload', check=False)
                for path, existing, _, _, _ in todo:
                    if existing:
                        services('restart', path.name, check=False)
            raise
        print('Selected', target, 'in', prefix)
        print('USB service untouched. No pairing, OS target or network changes.')
    finally:
        os.close(fd)


if __name__ == '__main__':
    try:
        main()
    except InvalidSignature:
        raise SystemExit('Installation refused: invalid release signature') from None
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as err:
        raise SystemExit('Installation stopped: ' + str(err)) from None
