"""Exercise the staged systemd restrictions on loopback. This never opens the USB address."""

import argparse
import asyncio
import configparser
import json
import os
import secrets
import tempfile
from pathlib import Path

from installer.main import PREFIX, read_link, verify_selected
from tests.fixture import fixture, keys
from tests.service import Lab, probe


def sandbox(root, folder):
    cfg = configparser.ConfigParser(interpolation=None, strict=True)
    cfg.optionxform = str
    data = (root / 'units/ragepilot-apex.service').read_text()
    cfg.read_string(data[data.index('[Service]') :])
    props = []
    for key, value in cfg['Service'].items():
        if key in ('WorkingDirectory', 'EnvironmentFile', 'ExecStart', 'Restart', 'RestartSec'):
            continue
        if key == 'BindReadOnlyPaths':
            value = f'{root} {folder}'
        props.extend(['--property', key + '=' + value])
    return props


async def exercise(prefix):
    target = read_link(prefix, 'current')
    selected = verify_selected(prefix, target)
    backend = selected['backend']
    if backend not in ('cpu', 'int8'):
        raise ValueError('A vision release is required')
    root = prefix / 'current'
    name = 'apex-loopback-' + secrets.token_hex(6) + '.service'
    packets = [
        await asyncio.to_thread(lambda full=full: list(fixture(full, 20, root=root)))
        for full in (False, True)
    ]
    # /tmp changes inside PrivateTmp. Mount only the generated server identity.
    with tempfile.TemporaryDirectory(dir=prefix) as tmp:
        pi, source, stranger = keys(tmp)
        proc = await asyncio.create_subprocess_exec(
            '/usr/bin/systemd-run',
            '--user',
            '--wait',
            '--pipe',
            '--quiet',
            '--collect',
            '--unit',
            name,
            '--working-directory',
            str(root),
            *sandbox(root, pi),
            '/usr/bin/python3',
            '-EsB',
            '-m',
            'vision.daemon',
            '--lab',
            '--warm',
            '--backend',
            backend,
            '--keys',
            str(pi),
            stdout=asyncio.subprocess.PIPE,
            stdin=asyncio.subprocess.DEVNULL,
        )
        try:
            ports = json.loads(await asyncio.wait_for(proc.stdout.readline(), 6))
            if ports['mode'] != 'loopback':
                raise ValueError('Expected lab ports')
            lab = Lab(proc, source, stranger, ports)
            await lab.status('ready')
            for name_, data in zip(('AVC', 'HEVC'), packets, strict=True):
                _, seen, maximum = await probe(lab, data)
                print(
                    'Systemd sandbox',
                    backend,
                    name_,
                    seen,
                    'observations, max receipt ms',
                    round(maximum, 1),
                    flush=True,
                )
        finally:
            if proc.returncode is None:
                stop = await asyncio.create_subprocess_exec('/usr/bin/systemctl', '--user', 'stop', name)
                await asyncio.wait_for(stop.wait(), 18)
            await asyncio.wait_for(proc.communicate(), 8)
            if proc.returncode:
                raise RuntimeError(f'Staged unit failed on shutdown with {proc.returncode}')


if __name__ == '__main__':
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', type=Path, default=PREFIX)
    args = parser.parse_args()
    asyncio.run(exercise(args.prefix.absolute()))
