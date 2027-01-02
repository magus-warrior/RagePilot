"""A bounded diagnostic trace for a test run. No daemon, network inputs or credentials."""

import argparse
import hashlib
import json
import os
import time
from pathlib import Path

FOLDER = Path.home() / '.local/state/ragepilot-apex/diagnostics'
SAMPLES = 256
EVENTS = ('rk806_vb_low', 'rk805_pwrkey_fall', 'rockchip_thermal')


def boot_label():
    return hashlib.sha256(Path('/proc/sys/kernel/random/boot_id').read_bytes()).hexdigest()[:12]


def counters(data):
    result = {}
    for line in data.splitlines():
        label = line.split()[-1:] or ['']
        if label[0] in EVENTS and ':' in line:
            count = 0
            for token in line.split(':', 1)[1].split():
                if not token.isdecimal():
                    break
                count += int(token)
            result[label[0]] = count
    return result


def status():
    values = Path('/proc/meminfo').read_text().splitlines()
    memory = {
        line.split(':')[0]: int(line.split()[1])
        for line in values
        if line.startswith(('MemAvailable:', 'SwapFree:', 'SwapTotal:'))
    }
    temps = {p.parent.name: int(p.read_text()) for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')}
    return {
        'boot': boot_label(),
        'utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
        'uptime_s': round(time.clock_gettime(time.CLOCK_BOOTTIME), 2),
        'sleep_s': round(max(0.0, time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic()), 2),
        'max_c': max(temps.values()) / 1000 if temps else None,
        'free_mib': memory['MemAvailable'] // 1024,
        'swap_mib': (memory['SwapTotal'] - memory['SwapFree']) // 1024,
        'events': counters(Path('/proc/interrupts').read_text()),
    }


def record(seconds, interval, folder=FOLDER):
    # Append to a new private file only. Each sample reaches stable storage before
    # waiting. A torn last line cannot destroy earlier observations.
    folder.mkdir(parents=True, exist_ok=True, mode=0o700)
    st = folder.stat()
    if folder.is_symlink() or st.st_uid != os.getuid() or st.st_mode & 0o077:
        raise ValueError('Private diagnostics directory required')
    name = f'{int(time.time())}-{boot_label()}-{os.getpid()}.jsonl'
    with (folder / name).open('xb') as log:
        os.fchmod(log.fileno(), 0o600)
        fd = os.open(folder, os.O_DIRECTORY | os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
        print('Monitoring this test in', folder / name, flush=True)
        start = time.monotonic()
        first = None
        peak = None
        for _ in range(SAMPLES):
            row = status()
            finish = time.monotonic() - start >= seconds
            if finish:
                row['completed'] = True
            log.write((json.dumps(row, separators=(',', ':')) + '\n').encode())
            log.flush()
            os.fsync(log.fileno())
            first = first or row
            if row['max_c'] is not None:
                peak = max(peak or row['max_c'], row['max_c'])
            if finish:
                break
            time.sleep(min(interval, max(0, start + seconds - time.monotonic())))
        else:
            raise RuntimeError('Duration exceeds sample budget')
    print(
        'Completed', seconds, 's, max C', peak, 'sleep delta s', round(row['sleep_s'] - first['sleep_s'], 2)
    )
    print('IRQ counters at start and end', first['events'], row['events'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=2100)
    parser.add_argument('--interval', type=int, default=15)
    parser.add_argument('--snapshot', action='store_true')
    args = parser.parse_args()
    if args.snapshot:
        print(json.dumps(status()))
        return
    if not 1 <= args.interval <= 60 or not 1 <= args.seconds <= min(3600, (SAMPLES - 2) * args.interval):
        parser.error('Use 1 to 60 second intervals and at most 254 intervals in one hour')
    os.umask(0o077)
    record(args.seconds, args.interval)


if __name__ == '__main__':
    main()
