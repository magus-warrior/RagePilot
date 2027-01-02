"""A bounded service endurance probe for the prototype. Uses the public certificate for trust."""

import argparse
import json
import os
import socket
import ssl
import stat
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from soak import check, command, sample


def service(name):
    pid = int(command('systemctl', '--user', 'show', name, '-p', 'MainPID', '--value'))
    return (pid, len(list(Path(f'/proc/{pid}/fd').iterdir())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--disconnected', action='store_true')
    parser.add_argument('--seconds', type=int, default=2100)
    args = parser.parse_args()
    duration = args.seconds
    if not 1 <= duration <= 3600:
        parser.error('Use 1 to 3600 seconds')
    start = time.monotonic()
    first = previous = None
    durable = stat.S_ISREG(os.fstat(sys.stdout.fileno()).st_mode)
    samples = 0
    problems = Counter()
    while True:
        try:
            row = sample()
            address = (
                command('ip', '-4', '-o', 'addr', 'show', 'dev', 'end1', 'scope', 'global')
                .split()[3]
                .split('/')[0]
            )
            # This endpoint supplies only the locked static page. The pinned,
            # authenticated claim path is exercised separately with a test pair.
            ctx = ssl.create_default_context(
                cafile=str(Path.home() / '.local/state/ragepilot-setup/setup.pem')
            )
            with socket.create_connection((address, 8443), timeout=3) as sock:
                with ctx.wrap_socket(sock, server_hostname='vision-pi.local') as tls:
                    tls.sendall(
                        f'GET / HTTP/1.1\r\nHost: {address}:8443\r\nConnection: close\r\n\r\n'.encode()
                    )
                    if not tls.recv(1024).startswith(b'HTTP/1.1 200'):
                        problems['HTTPS unavailable'] += 1
            row.update(setup=service('ragepilot-setup'), status=service('ragepilot-status'))
            first = first or row
            for item in check(first, previous, row, not args.disconnected):
                if item != 'headless':
                    problems[item] += 1
            for key in ('setup', 'status'):
                if row[key][0] != first[key][0] or row[key][1] > first[key][1] + 8:
                    problems[key] += 1
            if row['max_c'] >= 70:
                problems['thermal'] += 1
            samples += 1
            print(json.dumps(row), flush=True)
            if durable:
                os.fsync(sys.stdout.fileno())
            previous = row
        except Exception as e:
            problems[type(e).__name__] += 1
        left = duration - (time.monotonic() - start)
        if left <= 0:
            break
        time.sleep(min(left, 15))
    print(json.dumps({'duration': duration, 'samples': samples, 'problems': dict(problems)}), flush=True)
    if problems:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
