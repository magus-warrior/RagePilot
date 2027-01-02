"""Bench test on paired hardware. Read local Annex B + ffprobe JSON, no cereal publishers."""
import asyncio
import collections
import json
import sys
from pathlib import Path

from apex_sender import Dual, HEADER, KEYS, now


class Sample:
  def __init__(self):
    self.values = collections.defaultdict(list)
    self.step = 'warmup'

  def clear(self):
    pass

  def __call__(self, name, r):
    self.values[self.step].append((name, (now()-int(r['timestamp_eof_ns']))/1e6, r['processing_us']/1000,
                                   sum(t['score'] >= .25 for t in r['tracks'])))


async def test(path):
  raw = path.read_bytes()
  frames = json.loads(path.with_suffix('.json').read_text())['packets']
  sample = Sample()
  route = Dual(KEYS, sample)
  usb = asyncio.create_task(route.usb.run())
  lan = asyncio.create_task(route.wifi.run())
  try:
    async with asyncio.timeout(12):
      while min(route.usb.probes, route.wifi.probes) < 3:
        await asyncio.sleep(.05)
    seq = 0
    for step in ('warmup', 'usb', 'wifi', 'return'):
      if step == 'wifi':
        usb.cancel()
        await asyncio.gather(usb, return_exceptions=True)
      if step == 'return':
        usb = asyncio.create_task(route.usb.run())
      sample.step = step
      start = asyncio.get_running_loop().time()
      for index, pkt in enumerate(frames[:60 if step in ('warmup', 'return') else 160]):
        await asyncio.sleep(max(0, start + index*.05 - asyncio.get_running_loop().time()))
        pos, size = int(pkt['pos']), int(pkt['size'])
        data = raw[pos:pos+size]
        if not route.push(HEADER.pack(size, seq, seq, now(), int('K' in pkt['flags'])), data):
          print('unsent', seq)
        seq += 1
      await asyncio.sleep(.15)
      rows = sample.values[step]
      print(step, len(rows), 'links', dict(collections.Counter(r[0] for r in rows)),
            'detections', sum(r[3] for r in rows), 'dropped', route.dropped)
      if rows:
        for col in (1,2):
          vals = sorted(r[col] for r in rows)
          print(['','age_ms','pi_ms'][col], 'median', round(vals[len(rows)//2], 2),
                'p95', round(vals[int(len(rows)*.95)], 2))
    for step, link in [('usb','usb'), ('wifi','wifi'), ('return','usb')]:
      assert any(row[0] == link and row[3] for row in sample.values[step]), step
  finally:
    usb.cancel()
    lan.cancel()
    await asyncio.gather(usb, lan, return_exceptions=True)


if __name__ == '__main__':
  asyncio.run(test(Path(sys.argv[1])))
