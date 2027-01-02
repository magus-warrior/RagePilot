"""Local-only HEVC transport check using ffprobe packet boundaries and temporary keys."""
import asyncio
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import bridge as b


async def replay(path):
  packets = json.loads(subprocess.check_output([
    'ffprobe', '-loglevel', 'error', '-read_intervals', '%+#40', '-show_entries',
    'packet=pos,size,flags', '-of', 'json', path]))['packets']
  with tempfile.TemporaryDirectory() as tmp:
    pi, comma = [Path(tmp)/name for name in ('pi', 'comma')]
    for folder in (pi, comma):
      subprocess.run(['sh', Path(__file__).with_name('pair.sh'), folder], check=True)
    for local, remote in ((pi, comma), (comma, pi)):
      (local/'peer.pem').write_bytes((remote/'local.pem').read_bytes())
    received, expected = [], []
    server = await asyncio.start_server(
      lambda r, w: b.receive(r, w, lambda *args: received.append(args)),
      '127.0.0.1', 0, ssl=b.tls(pi, True))
    link = b.Link('loopback', '127.0.0.1', server.sockets[0].getsockname()[1])
    route = b.Route(link, b.Link('unused', '127.0.0.1'))
    async with server:
      task = asyncio.create_task(link.run(b.tls(comma, False)))
      try:
        while not link.ready:
          await asyncio.sleep(0.01)
        with open(path, 'rb') as f:
          for seq, packet in enumerate(packets):
            f.seek(int(packet['pos']))
            data = f.read(int(packet['size']))
            fields = (seq, seq, seq+1, b.HEVC | int('K' in packet['flags']))
            expected.append((*fields, data))
            if not route.push(b.HEADER.pack(len(data), *fields), data):
              raise ValueError(f'packet {seq} rejected')
            await asyncio.sleep(0.05)
        if len(expected) != 40 or received != expected or any(k != b.PING for k in link.pending):
          raise ValueError('incomplete or mismatched replay')
        print('Matched 40 packets,', sum(len(p[-1]) for p in received), 'bytes')
      finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)


if __name__ == '__main__':
  asyncio.run(asyncio.wait_for(replay(sys.argv[1]), 15))
