"""Maintainer-only signing command. This module is never imported during installation."""

import argparse
import base64
import json
import os
import subprocess
import tempfile
from pathlib import Path

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from .assets import CACHE
from .layout import RELEASES, VARIANTS, assemble, manifest

KEY = Path.home() / '.local/state/ragepilot-apex-builder/signing.key'


def signing_key(create):
    pub = RELEASES / 'builder.pub'
    if create:
        if pub.exists() or KEY.exists():
            raise ValueError('Existing key or trust anchor. Refusing to replace it.')
        KEY.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        secret = Ed25519PrivateKey.generate()
        with KEY.open('xb') as out:
            out.write(secret.private_bytes_raw())
        pub.write_text(secret.public_key().public_bytes_raw().hex() + '\n')
    if not KEY.is_file() or KEY.is_symlink() or KEY.stat().st_mode & 0o077:
        raise PermissionError('Expected a private signing key')
    secret = Ed25519PrivateKey.from_private_bytes(KEY.read_bytes())
    if secret.public_key().public_bytes_raw().hex() != pub.read_text().strip():
        raise ValueError('Signer does not match the trusted public key')
    return secret


def main():
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--init', action='store_true')
    parser.add_argument('--assets', type=Path, default=CACHE)
    args = parser.parse_args()
    private = signing_key(args.init)
    ready = {}
    for name in VARIANTS:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            assemble(folder, args.assets, name)
            doc = (json.dumps(manifest(folder, name), sort_keys=True, indent=2) + '\n').encode()
            (folder / 'manifest.json').write_bytes(doc)
            subprocess.run(
                ['/usr/bin/python3', '-EsB', '-m', 'setup.verify'],
                cwd=folder,
                check=True,
                timeout=50,
                stdin=subprocess.DEVNULL,
            )
            ready[name] = (doc, base64.b64encode(private.sign(doc)) + b'\n')
    for name, (doc, sig) in ready.items():
        (RELEASES / f'{name}.json').write_bytes(doc)
        (RELEASES / f'{name}.sig').write_bytes(sig)
    print('Signed verified local variants:', ', '.join(ready))


if __name__ == '__main__':
    main()
