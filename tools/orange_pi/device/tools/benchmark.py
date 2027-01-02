"""Run the selected release at 20 fps with disposable loopback peers. No USB or camera access."""

import argparse
import asyncio
import json
import os
from pathlib import Path

from tests.service import ROOT
from tests.stream_lab import measure


def report(data):
    total = data['frames']
    print(f'{data["backend"]} · {data["codec"]} · {data["mbps"]:.2f} Mbps compressed payload')
    print(f'Decoded {data["worker"]["decoded"]}/{total} at {data["fps"]:.2f} fps')
    print(
        f'Fresh results {data["delivered"]}/{total} · visible observations {data["observations_fps"]:.2f}/s'
    )
    print(
        f'Process tree CPU {data["cpu_cores"]:.2f} of {os.cpu_count()} cores ({data["cpu_vision_pct"]:.1f}%)'
    )
    print(f'Whole Pi CPU including the test sender {data["cpu_system_pct"]:.1f}%')
    print(f'Peak sampled process RSS {data["max_rss_mib"]:.1f} of {data["memory_total_mib"]} MiB')
    print(
        f'Minimum system memory available {data["memory_min_available_mib"]} MiB, process swap {data["max_swap_mib"]:.1f} MiB'
    )
    if data['npu_core_pct'] is not None:
        print(
            f'SDK run time {data["npu_mean_ms"]:.2f} ms average, {data["npu_core_pct"]:.1f}% of one NPU core'
        )
    print(f'Peak sampled temperature {data["max_temp_c"]:.1f} C')
    if data['first_observation_ms'] is not None:
        print(f'First visible observation after warm-up {data["first_observation_ms"]:.1f} ms')
    print('Receipt RTT p50/p95/p99 ms', *data['receipt_ms'])
    print('Simulated send to fresh result p50/p95/p99 ms', *data['capture_to_return_ms'])
    print('Local test only. USB, camera capture, comma load and phone display are outside these timings.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path, nargs='?', help='Optional local 1928x1208 HEVC recording')
    parser.add_argument('--frames', type=int, default=1200, help='Multiple of 40 between 40 and 1200')
    parser.add_argument(
        '--full', action='store_true', help='Generate a full-size HEVC sample in place of AVC'
    )
    parser.add_argument('--json', action='store_true', help='Print the full machine-readable result')
    args = parser.parse_args()
    if args.frames % 40 or not 40 <= args.frames <= 1200:
        parser.error('Choose 40 to 1200 frames in multiples of 40')
    backend = json.loads((ROOT / 'manifest.json').read_bytes())['backend']
    if not args.json:
        print(f'Running {args.frames / 20:g} seconds of local playback after warm-up', flush=True)
    path = Path(os.environ.get('APEX_INVOKED_FROM', '.')) / args.file if args.file else None
    try:
        result = asyncio.run(
            measure(ROOT, bool(path) or args.full, args.frames, backend, path, verbose=args.json)
        )
    except (ValueError, OSError, RuntimeError) as exc:
        parser.exit(1, f'Benchmark stopped. {exc}\n')
    if not args.json:
        report(result)


if __name__ == '__main__':
    os.umask(0o077)
    main()
