"""Read-only stability sampling. Never logs packets, SSIDs or peer identities."""

import argparse
import json
import re
import subprocess
import time
from pathlib import Path
from urllib.request import urlopen


def command(*args):
    return subprocess.check_output(args, text=True, timeout=5).strip()


def sample():
    details = command('ss', '-Htin', 'state', 'established', '( sport = :48751 )')
    peer = '10.77.5.2:48751' in details and '10.77.5.1:' in details
    traffic = re.search(r'bytes_received:(\d+)', details)
    unit = command(
        'systemctl',
        '--user',
        'show',
        'ragepilot-vision',
        '-p',
        'MainPID',
        '-p',
        'ControlPID',
        '-p',
        'ActiveState',
        '-p',
        'SubState',
        '-p',
        'NRestarts',
        '-p',
        'MemoryCurrent',
    )
    stats = dict(row.split('=', 1) for row in unit.splitlines())
    waiting = (
        stats['ActiveState'] == 'activating'
        and stats['SubState'] == 'start-pre'
        and int(stats['ControlPID']) > 0
        and int(stats['MainPID']) == 0
        and 'inet 10.77.5.2/30 ' not in command('ip', '-4', '-o', 'addr', 'show')
    )
    with urlopen('http://127.0.0.1:8443/', timeout=4) as response:
        status = b'RagePilot' in response.read(65536)
    temperatures = [int(p.read_text()) / 1000 for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')]
    mem = Path('/proc/meminfo').read_text()
    awake = time.monotonic()
    return dict(
        elapsed=round(awake, 2),
        suspended=round(time.clock_gettime(time.CLOCK_BOOTTIME) - awake, 2),
        headless=command('systemctl', 'show', 'gdm', '-p', 'ActiveState', '--value') == 'inactive',
        carrier=Path('/sys/class/net/end1/carrier').read_text().strip() == '1',
        ethernet=bool(command('ip', '-4', '-o', 'addr', 'show', 'dev', 'end1', 'scope', 'global')),
        ssh=command('systemctl', 'is-active', 'sshd') == 'active',
        management=status,
        connected=peer,
        rx=int(traffic[1]) if traffic else 0,
        max_c=max(temperatures),
        pid=int(stats['MainPID']),
        waiting_pid=int(stats['ControlPID']) if waiting else 0,
        restarts=int(stats['NRestarts']),
        receiver_mib=round(int(stats['MemoryCurrent']) / 2**20, 1),
        available_mib=int(re.search(r'MemAvailable:\s+(\d+)', mem)[1]) // 1024,
    )


def check(first, previous, row, paired):
    failures = [key for key in ('headless', 'carrier', 'ethernet', 'ssh', 'management') if not row[key]]
    if not row['pid'] and (paired or not row['waiting_pid']):
        failures.append('receiver unavailable')
    if abs(row['suspended'] - first['suspended']) > 0.2:
        failures.append('suspend')
    if any(row[key] != first[key] for key in ('pid', 'waiting_pid', 'restarts')):
        failures.append('restart')
    if row['connected'] != paired:
        failures.append('USB connection')
    if paired and previous and row['rx'] <= previous['rx']:
        failures.append('stalled or reconnected TCP')
    return failures


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('state', choices=['connected', 'disconnected', 'snapshot'])
    parser.add_argument('--seconds', type=int, default=2100)
    args = parser.parse_args()
    first = previous = None
    problems = set()
    while True:
        row = sample()
        print(json.dumps(row), flush=True)
        if args.state == 'snapshot':
            break
        first = first or row
        problems.update(check(first, previous, row, args.state == 'connected'))
        previous = row
        left = args.seconds - (row['elapsed'] - first['elapsed'])
        if left <= 0:
            if problems:
                raise SystemExit('Failed: ' + ', '.join(sorted(problems)))
            print('Sampling passed. Check temperatures, inhibitors and journal separately.')
            break
        time.sleep(min(15, left))
