"""Manual hardware test. Send synthetic packets at preview and road camera rates."""
import asyncio
import math
import time

import bridge


async def run():
  ctx = bridge.tls('/data/ragepilot-vision', False)
  reader, writer = await asyncio.open_connection('10.77.5.2', bridge.PORT, ssl=ctx, server_hostname='',
                                                 local_addr=('10.77.5.1', 0))
  try:
    for size, fmt in [(1600, 0), (62500, bridge.HEVC)]:
      count = 200
      start = time.monotonic()
      delay = []
      for i in range(count):
        await asyncio.sleep(max(0, start + i * 0.05 - time.monotonic()))
        key = i % 20 == 0
        n = size * 5 if key else (size * 15 // 19)
        header = bridge.HEADER.pack(n, i, i, time.monotonic_ns(), fmt | int(key))
        packet = header + bytes([i % 256]) * n
        before = time.monotonic()
        writer.write(packet)
        await writer.drain()
        reply = await asyncio.wait_for(reader.readexactly(len(header)), 0.6)
        if reply != header:
          raise ValueError('bad receipt')
        delay.append((time.monotonic() - before) * 1000)
      delay.sort()
      print('target Mbps', size*8*20/1e6, 'receipts', len(delay), 'p50/p95/p99/max ms',
            [round(delay[math.ceil(q * count) - 1], 2) for q in (0.5, 0.95, 0.99, 1)], flush=True)
  finally:
    writer.close()
    await writer.wait_closed()


if __name__ == '__main__':
  asyncio.run(asyncio.wait_for(run(), 35))
