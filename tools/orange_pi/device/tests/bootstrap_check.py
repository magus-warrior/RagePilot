"""Isolated device identities and optional offline install. No service changes."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

repo = Path(__file__).resolve().parents[1]
keys = Path('.local/share/ragepilot-vision/keys')


def enroll(home, data=b'', ok=True):
    result = subprocess.run([repo / 'bootstrap/enroll'], env=dict(os.environ, HOME=str(home)), input=data)
    assert (result.returncode == 0) == ok


with tempfile.TemporaryDirectory() as tmp:
    pi, comma, other = [Path(tmp) / name for name in ('pi', 'comma', 'other')]
    for device in (pi, comma, other):
        enroll(device)
    key = (pi / keys / 'local.key').read_bytes()
    peer = (comma / keys / 'local.pem').read_bytes()
    enroll(pi, peer)
    enroll(pi, peer)
    enroll(pi, (other / keys / 'local.pem').read_bytes(), False)
    enroll(pi, (other / keys / 'local.key').read_bytes(), False)
    assert (pi / keys / 'local.key').read_bytes() == key
    assert (pi / keys / 'peer.pem').read_bytes() == peer
    print('Enrollment checks passed', flush=True)
    empty = other / 'empty'
    empty.mkdir()
    bootstrap = [repo / 'bootstrap.sh', '--dry-run', '--assets']
    missing = subprocess.run([*bootstrap, empty], env=dict(os.environ, HOME=str(other)),
                             capture_output=True, text=True)
    assert missing.returncode != 0 and 'int8' in missing.stdout and 'Offline file missing' in missing.stderr, missing
    assert not (other / '.local/share/ragepilot-apex').exists()
    print('Empty paired install refused', flush=True)
    if '--offline' in sys.argv:
        cache = Path.home() / '.cache/ragepilot-apex/assets'
        env = dict(os.environ, HOME=str(pi), BACKEND='int8')
        subprocess.run([*bootstrap, cache, '--offline'], env=env, check=True)
        subprocess.run([repo / 'install.sh', '--backend', 'int8', '--stage-only', '--offline', '--assets', cache],
                       env=env, check=True)
        current = pi / '.local/share/ragepilot-apex/current'
        assert (current / 'inference.conf').read_bytes() == b'BACKEND=int8\n'
        for backend in ('cpu', 'web', None):
            bad_env = env.copy()
            if backend is None:
                del bad_env['BACKEND']
            else:
                bad_env['BACKEND'] = backend
            refused = subprocess.run([sys.executable, '-EsB', repo / 'bootstrap/pi_apex.py'], cwd=current,
                                     env=bad_env, text=True, capture_output=True, timeout=5)
            assert refused.returncode != 0 and 'requires BACKEND=int8' in refused.stderr, refused
        print('Incompatible and missing backends refused before pairing', flush=True)
        subprocess.run([repo / 'install.sh', '--stage-only', '--check'], env=env, check=True)
        subprocess.run([sys.executable, '-EsB', '-c', 'import runpy,sys; runpy.run_path(sys.argv[1])',
                        repo / 'bootstrap/pi_apex.py'], cwd=pi / '.local/share/ragepilot-apex/current',
                       env=env, check=True)
