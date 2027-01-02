"""Keep authenticated receipts available across native decoder or model failures."""

import asyncio
import contextlib
import time
from collections import OrderedDict

from .ipc import COUNTER_DATA, COUNTERS, GENERATION, INPUT, METRICS, READY, worker_command
from .mailbox import TIMEOUT_NS, Decoded, Stream
from .results import AGE_NS, decode
from .return_link import read_result
from .spec import BACKENDS
from .transport import HEVC, KEY


async def stop_worker(process):
    """Close input and drain to EOF, even if the subprocess has already exited."""
    process.stdin.close()

    async def drain():
        # wait() alone may return before the final pipe close callback if a
        # simultaneous service stop has already reaped the subprocess. Keep
        # discarding results in bounded chunks so shutdown cannot hit backpressure.
        while await process.stdout.read(65536):
            pass
        await process.wait()

    try:
        await asyncio.wait_for(drain(), 1.5)
    except TimeoutError:
        with contextlib.suppress(ProcessLookupError):
            process.kill()
        await asyncio.wait_for(drain(), 2)


class Supervisor(Stream):
    """Async process owner. Only trusted parent source metadata can be returned."""

    def __init__(self, command=None, prewarm=False, backend='cpu'):
        super().__init__()
        self.command = command
        self.backend = backend
        self.revision = BACKENDS[backend]
        self.wakeup = asyncio.Event()
        self.result_ready = asyncio.Event()
        self.state = 'idle'
        self.worker_stats = {}
        self.worker_seen_ns = None
        self.child = None
        self.last_result_ns = None
        self.recent = OrderedDict()
        self.last_input_ns = time.monotonic_ns()
        self.last_eof = 0
        if prewarm:
            self.wakeup.set()

    def _reset(self, reason):
        super()._reset(reason)
        self.result_ready.set()
        self.recent.clear()
        self.last_result_ns = None
        self.last_eof = 0
        if self.child:
            self.wakeup.set()

    def offer(self, src, data):
        self.last_input_ns = src.received_ns
        if self.state != 'ready':
            if src.flags & KEY:
                self.wakeup.set()
            self.stats['not_ready'] += 1
            return False
        accepted = super().offer(src, data)
        if accepted:
            self.wakeup.set()
        return accepted

    async def collect(self, process):
        while not self.closed:
            (gen,) = GENERATION.unpack(await process.stdout.readexactly(GENERATION.size))
            if gen == METRICS:
                raw = await asyncio.wait_for(process.stdout.readexactly(COUNTER_DATA.size), 0.5)
                values = dict(zip(COUNTERS, COUNTER_DATA.unpack(raw), strict=True))
                if any(v < self.worker_stats.get(k, 0) for k, v in values.items()):
                    raise ValueError('Invalid worker counters')
                self.worker_stats = values
                self.worker_seen_ns = time.monotonic_ns()
                continue
            packet = await read_result(process.stdout)
            if gen != self.epoch:
                self.stats['stale_worker'] += 1
                continue
            r = decode(packet)
            key = (r['session'], r['frame_id'], r['encode_id'], int(r['timestamp_eof_ns']))
            src = self.recent.pop(key, None)
            if (
                not src
                or src.eof_ns <= self.last_eof
                or r['model'] != self.revision
                or r['image'] != ([1928, 1208] if src.flags & HEVC else [526, 330])
                or r['stream'] != ('road' if src.flags & HEVC else 'qRoad')
            ):
                self.stats['unmatched'] += 1
                continue
            self.last_eof = src.eof_ns
            if self.publish_result(Decoded(self.epoch, src, None, 0), packet, AGE_NS):
                self.last_result_ns = time.monotonic_ns()
                self.result_ready.set()

    async def session(self, process):
        hello = await asyncio.wait_for(process.stdout.readexactly(len(READY)), 8)
        if hello != READY:
            raise ValueError('Worker protocol mismatch')
        self.worker_stats = {}
        self.worker_seen_ns = time.monotonic_ns()
        self.state = 'ready'
        self.last_input_ns = time.monotonic_ns()
        output = asyncio.create_task(self.collect(process))
        generation = self.epoch
        try:
            while not self.closed:
                if output.done():
                    output.result()
                    raise EOFError
                now = time.monotonic_ns()
                if now - self.worker_seen_ns > 4_000_000_000:
                    raise TimeoutError('No worker response')
                if now - self.last_input_ns > 20_000_000_000:
                    self.reset('unloaded')
                    return
                if self.last and now - self.last.received_ns > TIMEOUT_NS:
                    self.reset('idle')
                if self.epoch != generation:
                    generation = self.epoch
                    process.stdin.write(INPUT.pack(generation, bytes(16), 0, 0, 0, 0, 0, 0))
                    await asyncio.wait_for(process.stdin.drain(), 0.2)
                if not self.queue:
                    self.wakeup.clear()
                    with contextlib.suppress(TimeoutError):
                        await asyncio.wait_for(self.wakeup.wait(), 0.1)
                    continue
                pkt = self.queue.popleft()
                self.bytes -= len(pkt.data)
                src = pkt.source
                self.recent[(src.session, src.frame, src.seq, src.eof_ns)] = src
                if len(self.recent) > 12:
                    self.recent.popitem(last=False)
                process.stdin.write(
                    INPUT.pack(
                        pkt.epoch,
                        bytes.fromhex(src.session),
                        src.received_ns,
                        len(pkt.data),
                        src.frame,
                        src.seq,
                        src.eof_ns,
                        src.flags,
                    )
                )
                process.stdin.write(pkt.data)
                await asyncio.wait_for(process.stdin.drain(), 0.2)
        finally:
            output.cancel()
            await asyncio.gather(output, return_exceptions=True)

    async def run(self):
        while not self.closed:
            await self.wakeup.wait()
            self.wakeup.clear()
            if self.closed:
                break
            self.state = 'starting'
            failed = False
            try:
                self.child = await asyncio.create_subprocess_exec(
                    *(self.command or worker_command(backend=self.backend)),
                    stdin=asyncio.subprocess.PIPE,
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.DEVNULL,
                    limit=65536,
                )
                await self.session(self.child)
            except (OSError, TimeoutError, EOFError, ValueError):
                self.reset('worker_failed')
                failed = True
            finally:
                self.state = 'unavailable' if failed else 'idle'
                self.wakeup.clear()
                process, self.child = self.child, None
                if process:
                    await stop_worker(process)
            if failed and not self.closed:
                await asyncio.sleep(2)

    def close(self):
        super().close()
        self.wakeup.set()
