"""Build a per-unit staging tree. Never write to live /etc or enable services."""

import hashlib
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gi.repository import GLib

from setup.direct import keyfiles
from setup.links import NM, get_device, network_client

MODULES = ('__init__', 'helper', 'links', 'nm', 'nmclient', 'settings', 'trials')


def validate(content):
    keyfile = GLib.KeyFile()
    keyfile.load_from_data(content, len(content), GLib.KeyFileFlags.NONE)
    connection = NM.keyfile_read(keyfile, '/', NM.KeyfileHandlerFlags.NONE)
    if not connection.verify():
        raise ValueError('Invalid management profile')
    c = network_client()
    wired = get_device(c, 'ethernet')
    if not wired.connection_compatible(connection):
        raise ValueError('Profile not compatible with physical Ethernet')
    for dev in c.get_devices():
        if dev.get_iface() != wired.get_iface():
            try:
                if dev.connection_compatible(connection):
                    raise ValueError('Profile also matches another interface')
            except GLib.Error:
                continue


def stage():
    if os.geteuid() == 0:
        raise SystemExit('Build as the unprivileged developer.')
    root = Path(tempfile.mkdtemp(prefix='network-', dir=ROOT / 'baseline'))
    hashes = []

    def put(relative, data, mode):
        destination = root / relative
        destination.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
        destination.write_bytes(data)
        destination.chmod(mode)
        hashes.append(hashlib.sha256(data).hexdigest() + '  ' + relative)

    for name in MODULES:
        file = 'setup/' + name + '.py'
        put('usr/local/lib/ragepilot-network/' + file, (ROOT / file).read_bytes(), 0o644)
    for suffix in ('socket', 'service'):
        file = 'ragepilot-network.' + suffix
        put('etc/systemd/system/' + file, (ROOT / 'units' / file).read_bytes(), 0o644)
    for filename, content in keyfiles():
        validate(content)
        put('etc/NetworkManager/system-connections/' + filename, content.encode(), 0o600)
    (root / 'SHA256SUMS').write_text('\n'.join(hashes) + '\n')
    print(root)


if __name__ == '__main__':
    stage()
