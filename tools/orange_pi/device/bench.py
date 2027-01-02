"""Isolated v1 replay over loopback TLS. No vehicle, live keys, footage or network changes."""

import argparse
import asyncio
import json
import math
import resource
import tempfile
import threading
import time
from collections import defaultdict
from pathlib import Path

from detect import Detector
from tests.fixture import fixture, keys
from vision.decoder import decode_loop
from vision.fast import FastDetector
from vision.mailbox import Stream
from vision.results import Display, decode
from vision.return_link import Results, read_result, result_tls, subscribe
from vision.transport import HEADER, PING, Receiver, Source, mutual_tls
from vision.worker import inference_loop


def percentiles(values):
    ordered = sorted(values)
    return [round(ordered[math.ceil(len(ordered) * q) - 1], 2) for q in (0.50, 0.95, 0.99)] if values else []


async def connect(folder, port):
    ctx, peer = mutual_tls(folder, False)
    reader, writer = await asyncio.open_connection('127.0.0.1', port, ssl=ctx, server_hostname='')
    if writer.get_extra_info('ssl_object').getpeercert(binary_form=True) != peer:
        raise ValueError('Unexpected server')
    return reader, writer


async def run_format(pi, sender, packets, frames, detector=True, fast=False):
    stream = Stream()
    ready = threading.Event()
    expected = {}
    received = []
    timings = defaultdict(list)
    tracks = []
    layouts = []

    def observe(frame, layout):
        received.append(frame.source)
        timings['decode_ms'].append((frame.decoded_ns - frame.source.received_ns) / 1e6)
        if not layouts or layouts[-1] != layout:
            layouts.append(layout)

    def result(frame, blob, fresh, cost):
        r = decode(blob)
        timings['local_ms'].append(r['processing_us'] / 1000)
        for key, value in zip(('rgb_ms', 'detect_ms', 'track_ms'), cost):
            timings[key].append(value)
        tracks.append((frame.source, r, fresh))

    workers = [threading.Thread(target=decode_loop, args=(stream, observe), daemon=True)]
    if detector:
        workers.append(
            threading.Thread(
                target=inference_loop,
                args=(stream, ready, result, FastDetector if fast else Detector),
                daemon=True,
            )
        )
    for worker in workers:
        worker.start()
    ctx, peer = mutual_tls(pi, True)
    server = writer = result_server = subscriber = consumer = None
    display = Display()
    delivered = 0
    receiver = Receiver(stream, peer)
    try:
        if detector and (not await asyncio.to_thread(ready.wait, 10) or stream.stats['model_unavailable']):
            raise RuntimeError('Detector unavailable')
        server = await asyncio.start_server(
            receiver.receive, '127.0.0.1', 0, ssl=ctx, ssl_handshake_timeout=3
        )
        reader, writer = await connect(sender, server.sockets[0].getsockname()[1])

        async def send(header, payload=b''):
            start = time.monotonic_ns()
            writer.write(header + payload)
            await writer.drain()
            reply = await asyncio.wait_for(reader.readexactly(HEADER.size), 0.6)
            assert reply == header
            if header != PING:
                timings['receipt_ms'].append((time.monotonic_ns() - start) / 1e6)

        await send(PING)
        assert receiver.pings == 1 and receiver.session
        result_ctx, result_peer = result_tls(pi, True)
        side = Results(receiver, result_peer)
        result_server = await asyncio.start_server(side.serve, '127.0.0.1', 0, ssl=result_ctx)
        session, result_reader, subscriber = await subscribe(
            result_server.sockets[0].getsockname()[1], sender
        )
        assert session == receiver.session
        display.bind(session)
        first_eof = 2**55 + 101
        boot_offset = first_eof - time.monotonic_ns()

        async def consume():
            nonlocal delivered
            try:
                while True:
                    blob = await read_result(result_reader)
                    result = decode(blob)
                    seq = result['encode_id']
                    known_session, frame_id, eof, flags = expected[seq]
                    source = Source(known_session, frame_id, seq, eof, flags, 0)
                    now = time.monotonic_ns() + boot_offset
                    size = (1928, 1208) if flags & 2 else (526, 330)
                    if display.accept(blob, source, size, now):
                        delivered += 1
                        timings['capture_to_result_ms'].append((now - eof) / 1e6)
                        assert display.visible(source, now) == result['tracks']
            except asyncio.IncompleteReadError:
                pass
            finally:
                display.clear()

        consumer = asyncio.create_task(consume())
        start = time.monotonic()
        nbytes = 0
        cpu_start = time.process_time()
        thermal = list(Path('/sys/class/thermal').glob('thermal_zone*/temp'))
        temps = []
        for i in range(frames):
            if i % 20 == 0:
                temps.append(max(int(p.read_text()) for p in thermal) / 1000)
                if temps[-1] >= 70:
                    raise RuntimeError('Thermal guard reached, stopping replay')
            flags, data = packets[i % len(packets)]
            await asyncio.sleep(max(0, start + i * 0.05 - time.monotonic()))
            seq = (i + 2**32 - 5) % 2**32
            frame_id = (seq + 101) % 2**32
            stamp = first_eof + i * 50_000_000
            expected[seq] = (receiver.session, frame_id, stamp, flags)
            await send(HEADER.pack(len(data), frame_id, seq, stamp, flags), data)
            nbytes += len(data)
        elapsed = time.monotonic() - start
        await send(PING)
        await asyncio.sleep(0.36)
        if consumer.done():
            consumer.result()
        stats = dict(stream.stats)
        for src in received:
            assert expected[src.seq] == (src.session, src.frame, src.eof_ns, src.flags)
        assert [s.seq for s in received] == list(expected), (len(received), frames, stats)
        assert receiver.packets == frames and receiver.pings == 2
        assert len(layouts) == 1
        persistent = None
        for src, r, fresh in tracks:
            assert (r['session'], r['frame_id'], int(r['timestamp_eof_ns']), src.flags) == expected[
                r['encode_id']
            ]
            seen = {(t['id'], t['class']) for t in r['tracks']}
            persistent = seen if persistent is None else persistent & seen
        assert not stats.get('inference_error')
        summary = dict(
            codec=received[0].codec,
            layout=layouts[0],
            frames=frames,
            max_temp_c=max(temps),
            cpu_cores=round((time.process_time() - cpu_start) / elapsed, 2),
            fps=round((frames - 1) / elapsed, 2),
            mbps=round(nbytes * 8 / frames * 20 / 1e6, 3),
            delivered=delivered,
            inferences=len(tracks),
            persistent_ids=len(persistent or ()),
            stats=stats,
            p50_p95_p99={key: percentiles(vals) for key, vals in timings.items()},
            peak_mib=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
        )
        print(json.dumps(summary), flush=True)
        if detector and fast:
            assert delivered > 0, 'No fresh result returned'
        if detector:
            assert len(tracks) >= 2 and {0, 5}.issubset({c for _, c in persistent}), (
                len(tracks),
                persistent,
                stats,
            )
        return summary
    finally:
        if writer:
            writer.close()
            await writer.wait_closed()
        if consumer:
            await asyncio.wait_for(consumer, 0.6)
            assert not display.current and not display.session
        if subscriber:
            subscriber.close()
            await subscriber.wait_closed()
        if result_server:
            result_server.close()
            await result_server.wait_closed()
        if server:
            server.close()
            await server.wait_closed()
        stream.close()
        for worker in workers:
            await asyncio.to_thread(worker.join, 3)
            assert not worker.is_alive()


async def main(args):
    with tempfile.TemporaryDirectory() as tmp:
        pi, sender, _ = keys(tmp)
        for name in ('h264', 'h265'):
            if args.codec in ('both', name):
                packets = list(fixture(name == 'h265', min(40, args.frames)))
                await run_format(pi, sender, packets, args.frames, not args.decode_only, args.fast)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=100)
    parser.add_argument('--codec', choices=('both', 'h264', 'h265'), default='both')
    parser.add_argument('--decode-only', action='store_true')
    parser.add_argument('--fast', action='store_true')
    args = parser.parse_args()
    if not 40 <= args.frames <= 12000:
        parser.error('choose 40 to 12000 frames')
    asyncio.run(main(args))
