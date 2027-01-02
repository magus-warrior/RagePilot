#!/usr/bin/env python3
"""Read-only Orange Pi lab check. A quiet window is not a reservation."""
import datetime
import json
from pathlib import Path
import subprocess
import sys
import time

UNIT = 'ragepilot-dual.service'


def observe(root):
    def read(key):
        return (root / ('runtime_' + key)).read_text().strip()
    return read('status'), int(read('active_time')), int(read('suspended_time'))


def quiet(samples, elapsed_ms):
    return (len(samples) >= 2 and elapsed_ms >= 1900 and
            all(s[0] == 'suspended' and s[1] == samples[0][1] for s in samples) and
            samples[-1][2] - samples[0][2] >= .9 * elapsed_ms)


def read_command(*args):
    return subprocess.check_output(args, text=True, timeout=4).strip()


def receiver_idle(event, pid, now):
    age = now - int(event['__MONOTONIC_TIMESTAMP']) / 1e6
    return (pid > 0 and int(event['_PID']) == pid and 0 <= age <= 35 and
            event['MESSAGE'].startswith('health idle ')), age


def main():
    root, = Path('/sys/class/devfreq').glob('*npu*/device/power')
    start = time.monotonic()
    samples = [observe(root)]
    for _ in range(8):
        time.sleep(.25)
        samples.append(observe(root))
    ms = round((time.monotonic() - start) * 1000)
    pid = int(read_command('systemctl', '--user', 'show', UNIT, '-p', 'MainPID', '--value'))
    event = json.loads(read_command('journalctl', '--user', '-u', UNIT, '-b',
                                    '-o', 'json', '-n', '1', '--no-pager'))
    idle, age = receiver_idle(event, pid, time.monotonic())
    ok = quiet(samples, ms) and idle
    print(datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
          'QUIET' if ok else 'BUSY OR UNKNOWN',
          f'sampled_ms={ms} active_ms={samples[0][1]}..{samples[-1][1]}',
          f'suspended_delta_ms={samples[-1][2]-samples[0][2]}',
          f'receiver={pid} recent_idle={idle} log_age_s={age:.1f}')
    return 0 if ok else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (KeyError, ValueError, OSError, subprocess.SubprocessError) as exc:
        print('UNKNOWN', exc, file=sys.stderr)
        sys.exit(2)
