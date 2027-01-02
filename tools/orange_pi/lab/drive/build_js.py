"""Combine the current WebGL source and the replay controls without reverting a newer player."""
import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile
from hashlib import sha256

root = Path(__file__).resolve().parent

def write_bundle(directory, check=False):
    path = directory / 'drive.js'
    script = b''.join((directory / part).read_bytes() for part in ('scene3d.js', 'player.js'))
    current = path.read_bytes() if path.exists() else None
    if current != script:
        if check:
            raise SystemExit('drive.js differs from source')
        if path.is_symlink() or (current is not None and sha256(current).hexdigest() !=
                                 (directory / 'drive.sha').read_text().split()[0]):
            raise SystemExit('The published player changed. Review it before rebuilding.')
        with NamedTemporaryFile(dir=directory, delete=False) as f:
            f.write(script)
        Path(f.name).replace(path)
    digest = sha256(script).hexdigest()
    if check:
        if digest != (directory / 'drive.sha').read_text().split()[0]:
            raise SystemExit('drive.sha differs from the published bundle')
    else:
        (directory / 'drive.sha').write_text(f'{digest}  drive.js\n')
    print('WebGL player', digest)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    write_bundle(root, parser.parse_args().check)
