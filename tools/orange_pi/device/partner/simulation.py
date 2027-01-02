"""Disposable lab producer shared by the local demo and browser measurements."""

import asyncio
import time

from partner.client import Subscriber, boottime_ns
from partner.dashboard import PREFIX, Preview
from tests.service import send
from vision.thermal import peak_temp
from vision.transport import HEADER, PING


async def produce(lab, packets, feed, count=400, interrupt=True, immediate=True):
    preview = Preview()
    partner = Subscriber(preview, lab.ports['results'], lab.source)
    task = tx = None
    captured = 0
    peak = 0

    def notify():
        packet = preview.observation(boottime_ns())
        if packet:
            feed.observation(packet)

    try:
        if immediate:
            partner.notify = notify
        rx, tx = await lab.connect()
        await send(rx, tx, PING)
        task = asyncio.create_task(partner.run())
        await asyncio.wait_for(partner.ready.wait(), 3)
        start = time.monotonic()
        receipt_ms = []
        for i in range(count):
            if i % 20 == 0:
                peak = max(peak, peak_temp())
                if peak >= 70:
                    raise RuntimeError('Thermal guard')
            if interrupt and i == count // 2:
                # Drop only the lab link. Independent preview frames continue.
                tx.close()
                await tx.wait_closed()
                tx = None
            if interrupt and i == count // 2 + 20:
                if partner.ready.is_set() or preview.sources:
                    raise RuntimeError('Subscriber failed to clear on loss')
                rx, tx = await lab.connect()
                await send(rx, tx, PING)
            flags, bits = packets[i % len(packets)]
            await asyncio.sleep(max(0, start + 0.05 * i - time.monotonic()))
            seq = (i - 9) % 2**32
            fid = i + 101
            stamp = boottime_ns()
            metadata = preview.metadata(fid, seq, stamp, boottime_ns())
            if metadata:
                captured += 1
            await feed.video(fid, stamp, metadata + PREFIX.pack(len(bits), fid, flags) + bits)
            if tx:
                receipt_ms.append(await send(rx, tx, HEADER.pack(len(bits), fid, seq, stamp, flags), bits))
        fps = (count - 1) / (time.monotonic() - start)
        await asyncio.sleep(0.31)
        if task.done():
            task.result()
        return fps, captured, receipt_ms, partner.stats, peak
    finally:
        if tx:
            tx.close()
        if task:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
