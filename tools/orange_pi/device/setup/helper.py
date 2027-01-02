"""Socket-activated NetworkManager helper. Never run the HTTPS process as root."""

import json
import os
import pwd
import socket
import struct
import time

from .nm import Manager
from .settings import Invalid
from .trials import Trials


def unique(pairs):
    value = dict(pairs)
    if len(value) != len(pairs):
        raise Invalid('Repeated request field.')
    return value


def handle(conn, uid, trials):
    conn.settimeout(2)
    _, peer, _ = struct.unpack('3i', conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    if peer != uid:
        return
    try:
        raw = conn.makefile('rb').readline(4097)
        if len(raw) > 4096 or not raw.endswith(b'\n'):
            raise Invalid('Request too long.')
        message = json.loads(raw.decode('utf8'), object_pairs_hook=unique)
        result = trials.dispatch(message)
    except Invalid as exc:
        result = {'error': str(exc)}
    except Exception:
        result = {'error': 'Network operation failed. Check the adapter or wait for automatic rollback.'}
    conn.sendall(json.dumps(result, ensure_ascii=False, allow_nan=False).encode() + b'\n')


def main():
    if (
        os.geteuid() != 0
        or os.environ.get('LISTEN_PID') != str(os.getpid())
        or os.environ.get('LISTEN_FDS') != '1'
    ):
        raise SystemExit('Requires the dedicated system socket.')
    uid = pwd.getpwnam('magus').pw_uid
    service = socket.socket(fileno=3)
    if service.family != socket.AF_UNIX or service.getsockname() != '/run/ragepilot-network.sock':
        raise SystemExit('Unexpected socket.')
    service.settimeout(1)
    trials = Trials(Manager())
    idle = time.monotonic()
    while trials.pending or time.monotonic() - idle < 90:
        trials.expire()
        try:
            conn, _ = service.accept()
            with conn:
                handle(conn, uid, trials)
            idle = time.monotonic()
        except OSError:
            pass


if __name__ == '__main__':
    main()
