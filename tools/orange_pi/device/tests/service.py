"""Run the actual staged server as an unprivileged loopback-only child."""

import asyncio
import contextlib
import json
import tempfile
import time
from contextlib import asynccontextmanager
from dataclasses import dataclass
from pathlib import Path

from tests.fixture import keys
from vision.results import Display, decode
from vision.return_link import read_result, subscribe
from vision.transport import HEADER, PING, Source, mutual_tls

ROOT = Path(__file__).resolve().parents[1]


@dataclass
class Lab:
    process: asyncio.subprocess.Process
    source: Path
    stranger: Path
    ports: dict

    async def status(self, state):
        async with asyncio.timeout(12):
            while line := await self.process.stdout.readline():
                data = json.loads(line)
                if data['worker'] == state:
                    return data
        raise RuntimeError('Service stopped before ' + state)

    async def connect(self, foreign=False):
        tls, peer = mutual_tls(self.stranger if foreign else self.source, False)
        reader, writer = await asyncio.wait_for(
            asyncio.open_connection('127.0.0.1', self.ports['video'], ssl=tls, server_hostname=''), 2
        )
        if writer.get_extra_info('ssl_object').getpeercert(binary_form=True) != peer:
            writer.close()
            raise ValueError('Unexpected server identity')
        return reader, writer

    @asynccontextmanager
    async def link(self):
        rx, tx = await self.connect()
        sub = None
        try:
            await send(rx, tx, PING)
            sid, results, sub = await subscribe(self.ports['results'], self.source)
            yield sid, rx, tx, results, sub
        finally:
            for writer in (tx, sub):
                if writer is not None:
                    writer.close()
                    with contextlib.suppress(OSError, TimeoutError):
                        await asyncio.wait_for(writer.wait_closed(), 1)


@asynccontextmanager
async def laboratory(root=ROOT, warm=True, backend='cpu'):
    with tempfile.TemporaryDirectory() as folder:
        pi, source, stranger = await asyncio.to_thread(keys, folder)
        proc = await asyncio.create_subprocess_exec(
            '/usr/bin/python3',
            '-EsB',
            '-m',
            'vision.daemon',
            '--lab',
            '--backend',
            backend,
            '--keys',
            str(pi),
            *(['--warm'] if warm else []),
            cwd=root,
            stdout=asyncio.subprocess.PIPE,
            stdin=asyncio.subprocess.DEVNULL,
        )
        try:
            ports = json.loads(await asyncio.wait_for(proc.stdout.readline(), 5))
            if ports['mode'] != 'loopback' or ports['results'] == ports['video']:
                raise RuntimeError('Missing isolated laboratory endpoints')
            lab = Lab(proc, source, stranger, ports)
            if warm:
                await lab.status('ready')
            yield lab
        finally:
            if proc.returncode is None:
                proc.terminate()
            try:
                await asyncio.wait_for(proc.communicate(), 12)
            except TimeoutError:
                proc.kill()
                await proc.communicate()
                raise
            if proc.returncode:
                raise RuntimeError('Server exited with code ' + str(proc.returncode))


async def send(rx, tx, header, data=b''):
    start = time.monotonic_ns()
    tx.write(header + data)
    async with asyncio.timeout(0.6):
        await tx.drain()
        if await rx.readexactly(HEADER.size) != header:
            raise ValueError('Invalid receipt')
    return (time.monotonic_ns() - start) / 1e6


async def probe(lab, packets, frames=40):
    """Require a fresh bus observation on the correct frame, including u32 wrap."""
    expected = {}
    seen = []
    display = Display()
    times = []
    async with lab.link() as (sid, rx, tx, results, _):
        display.bind(sid)
        offset = 2**58 + 313 - time.monotonic_ns()

        async def collect():
            while True:
                packet = await read_result(results)
                data = decode(packet)
                seq = data['encode_id']
                src = expected[seq]
                size = (1928, 1208) if src.flags & 2 else (526, 330)
                if not display.accept(packet, src, size, time.monotonic_ns() + offset):
                    continue
                if any(t['class'] == 5 for t in data['tracks']):
                    seen.append(data)

        task = asyncio.create_task(collect())
        try:
            start = time.monotonic()
            for i in range(frames):
                flags, bits = packets[i % len(packets)]
                await asyncio.sleep(max(0, start + 0.05 * i - time.monotonic()))
                seq = (i - 2) % 2**32
                stamp = time.monotonic_ns() + offset
                expected[seq] = Source(sid, i + 1, seq, stamp, flags, 0)
                times.append(await send(rx, tx, HEADER.pack(len(bits), i + 1, seq, stamp, flags), bits))
            await send(rx, tx, PING)
            await asyncio.sleep(0.28)
            if task.done():
                task.result()
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        if not seen:
            raise ValueError('No fresh, matched observations')
    return sid, len(seen), max(times)
