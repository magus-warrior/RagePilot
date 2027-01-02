"""Measure the actual isolated daemon with exact, generated source identity on both formats."""

import argparse
import asyncio
import json
import math
import os
import signal
import time
from collections import Counter, OrderedDict
from pathlib import Path

from partner.clip import CLASSES
from tests.fixture import fixture
from tests.service import ROOT, laboratory, send
from vision.results import Display, decode
from vision.return_link import read_result
from vision.thermal import peak_temp
from vision.transport import HEADER, HEVC, PING, Source


def quantiles(values):
    v = sorted(values)
    return [round(v[math.ceil(len(v) * q) - 1], 3) for q in (0.5, 0.95, 0.99)] if v else []


def npu_irqs():
    # Shared driver lines are a workload cross-check, never a utilization percentage.
    try:
        lines = Path('/proc/interrupts').read_text().splitlines()
        cpus = len(lines[0].split())
        return [sum(map(int, line.split()[1 : cpus + 1])) for line in lines if 'fdab0000.npu' in line]
    except (OSError, ValueError, IndexError):
        return []


def cpu_sample():
    ticks = [int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
    return sum(ticks), ticks[3] + ticks[4]


def memory_sample():
    values = dict(line.partition(':')[::2] for line in Path('/proc/meminfo').read_text().splitlines())
    return tuple(int(values[k].split()[0]) // 1024 for k in ['MemTotal', 'MemAvailable'])


def usage(pid):
    queue = [pid]
    result = Counter()
    for child in queue:
        root = Path('/proc') / str(child)
        try:
            stat = (root / 'stat').read_text().split(') ')[1].split()
            result['cpu_ticks'] += int(stat[11]) + int(stat[12])
            for line in (root / 'status').read_text().splitlines():
                if line.startswith(('VmRSS:', 'VmSwap:', 'Threads:')):
                    key, n, *_ = line.split()
                    result[key[:-1]] += int(n)
            queue.extend(map(int, (root / f'task/{child}/children').read_text().split()))
        except OSError:
            continue
    return result


async def measure(root, full, frames, backend, file=None, *, verbose=True):
    if file is not None:
        from partner.clip import protect
        from tests.road_packets import recording

        protect()
        packets = await asyncio.to_thread(recording, root, backend, file, frames)
    else:
        packets = await asyncio.to_thread(lambda: list(fixture(full, 40, root=root)))
    expected = OrderedDict()
    receipts = []
    latencies = []
    local = []
    temp = []
    rss = []
    swap = []
    available = []
    total = observations = late = 0
    rejected_ms = []
    first_observation_ms = None
    offset = 2**57 - time.monotonic_ns()
    display = Display()
    started = time.monotonic()
    async with laboratory(root, backend=backend) as lab:
        ready = time.monotonic() - started
        async with lab.link() as (sid, rx, tx, reader, _):
            display.bind(sid)

            async def collect():
                nonlocal late, observations, first_observation_ms
                while True:
                    blob = await read_result(reader)
                    result = decode(blob)
                    original = expected[result['encode_id']]
                    now = time.monotonic_ns() + offset
                    size = (1928, 1208) if full else (526, 330)
                    if not display.accept(blob, original, size, now):
                        late += 1
                        rejected_ms.append((now - original.eof_ns) / 1e6)
                        continue
                    latencies.append((now - original.eof_ns) / 1e6)
                    local.append(result['processing_us'] / 1000)
                    tracks = display.visible(original, now)
                    visible = any(
                        t['score'] >= 0.25 and (t['class'] in CLASSES if file else t['class'] == 5)
                        for t in tracks
                    )
                    if visible and first_observation_ms is None:
                        first_observation_ms = round((time.monotonic() - start) * 1000, 2)
                    observations += int(visible)

            consumer = asyncio.create_task(collect())
            start = time.monotonic()
            p = lab.process.pid
            irq = npu_irqs()
            ticks, idle = cpu_sample()
            resource = usage(p)
            try:
                for i in range(frames):
                    if i % 20 == 0:
                        temp.append(peak_temp())
                        u = usage(p)
                        rss.append(u['VmRSS'] / 1024)
                        swap.append(u['VmSwap'] / 1024)
                        total_mib, free = memory_sample()
                        available.append(free)
                        if temp[-1] >= 70:
                            raise RuntimeError('Thermal guard')
                    flags, frame = packets[i % len(packets)]
                    if bool(flags & HEVC) != full:
                        raise ValueError('Bad fixture')
                    await asyncio.sleep(max(0, start + 0.05 * i - time.monotonic()))
                    seq = (i - 10) % 2**32
                    fid = (i + 2**32 - 100) % 2**32
                    stamp = time.monotonic_ns() + offset
                    expected[seq] = Source(sid, fid, seq, stamp, flags, 0)
                    if len(expected) > 16:
                        expected.popitem(last=False)
                    total += len(frame)
                    receipts.append(
                        await send(rx, tx, HEADER.pack(len(frame), fid, seq, stamp, flags), frame)
                    )
                    if consumer.done():
                        consumer.result()
                finished = time.monotonic_ns()
                ticks_end, idle_end = cpu_sample()
                duration = time.monotonic() - start
                await send(rx, tx, PING)
                await asyncio.sleep(0.32)
                if consumer.done():
                    consumer.result()
            finally:
                consumer.cancel()
                await asyncio.gather(consumer, return_exceptions=True)
            used = (usage(p)['cpu_ticks'] - resource['cpu_ticks']) / os.sysconf('SC_CLK_TCK')
            # A queued periodic parent report can already say idle while its last
            # one-second worker sample predates the final frames. Require a sample
            # collected after the full idle deadline, even if it reports a loss.
            await asyncio.sleep(0.35)
            async with asyncio.timeout(4):
                while True:
                    lab.process.send_signal(signal.SIGUSR1)
                    status = json.loads(await lab.process.stdout.readline())
                    sample = status.get('worker_sample_ns') or 0
                    if sample >= finished + 600_000_000 and status['stats'].get('idle', 0):
                        break
            workers = status['worker_stats']
            npu_calls = workers.get('npu_calls', 0)
            device_us = workers.get('npu_device_us', 0)
            # One selected NPU core. Include all runs (even late results) over
            # the source duration. This is time accounting, not a TOPS estimate.
            source_us = frames * 50_000
            data = dict(
                npu_core_pct=round(device_us * 100 / source_us, 2) if npu_calls else None,
                npu_mean_ms=round(device_us / npu_calls / 1000, 3) if npu_calls else None,
                cpu_system_pct=round(100 * (1 - (idle_end - idle) / (ticks_end - ticks)), 2),
                cpu_vision_pct=round(100 * used / duration / os.cpu_count(), 2),
                memory_total_mib=total_mib,
                memory_min_available_mib=min(available),
                mean_ms={
                    k: round(workers[k] / max(1, npu_calls) / 1000, 2)
                    for k in ('color_us', 'resize_us', 'detect_us', 'track_us')
                }
                if npu_calls
                else None,
                backend=backend,
                npu_irq_deltas=[b - a for a, b in zip(irq, npu_irqs(), strict=True)],
                codec='hevc' if full else 'avc',
                ready_s=round(ready, 3),
                fps=round((frames - 1) / duration, 3),
                frames=frames,
                mbps=round(total * 8 * 20 / frames / 1e6, 3),
                delivered=len(latencies),
                late=late,
                rejected_ms=quantiles(rejected_ms),
                first_observation_ms=first_observation_ms,
                test='recorded' if file else 'synthetic',
                keyframes=sum(bool(flags & 1) for flags, _ in packets) * (frames // len(packets)),
                observations=observations,
                observations_fps=round(observations / duration, 2),
                max_temp_c=max(temp),
                cpu_cores=round(used / duration, 3),
                max_rss_mib=round(max(rss), 2),
                rss_last_minus_10s_mib=round(rss[-1] - rss[min(len(rss) - 1, 10)], 2),
                max_swap_mib=max(swap),
                receipt_ms=quantiles(receipts),
                capture_to_return_ms=quantiles(latencies),
                local_ms=quantiles(local),
                parent=status['stats'],
                worker=workers,
            )
            if verbose:
                print(json.dumps(data), flush=True)
            if (
                status['packets'] != frames
                or workers['decoded'] != frames
                or workers['accepted'] != frames
                or any(workers[k] for k in ('inference_error', 'decoder_error', 'overload', 'output_error'))
                or not latencies
                or (not file and not observations)
                or status['stats'].get('worker_failed')
                or max(receipts) >= 600
                or not 19.8 < data['fps'] < 20.2
            ):
                raise RuntimeError('Timing or availability test failed')
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=1200)
    parser.add_argument('--backend', choices=['int8', 'cpu'], default='int8')
    parser.add_argument('--codec', choices=['both', 'avc', 'hevc'], default='both')
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--file', type=Path, help='Private 1928x1208 HEVC on loopback only')
    args = parser.parse_args()
    if args.file:
        if args.codec == 'avc':
            parser.error('A recording must be HEVC')
        args.codec = 'hevc'
    if args.frames < 40 or args.frames % 40:
        parser.error('Use multiples of 40')
    for full in (False, True):
        if args.codec == ('avc' if full else 'hevc'):
            continue
        asyncio.run(measure(args.root, full, args.frames, args.backend, args.file))
