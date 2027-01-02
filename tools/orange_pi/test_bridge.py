import asyncio
import contextlib
import subprocess
import tempfile
import unittest
from pathlib import Path

import bridge as b


class TestBridge(unittest.IsolatedAsyncioTestCase):
  async def test_usb_only_requires_paired_receiver_and_new_keyframe(self):
    with tempfile.TemporaryDirectory() as tmp:
      pi, comma, other = [Path(tmp)/n for n in ('pi', 'comma', 'other')]
      for folder in (pi, comma, other):
        subprocess.run(['sh', Path(__file__).with_name('pair.sh'), folder], check=True)
      for local, remote in ((pi, comma), (comma, pi), (other, comma)):
        (local/'peer.pem').write_bytes((remote/'local.pem').read_bytes())
      received = []
      port = 0

      async def listen(keys):
        return await asyncio.start_server(
          lambda r, w: b.receive(r, w, lambda *args: received.append(args)),
          '127.0.0.1', port, ssl=b.tls(keys, True))

      async def until(check):
        for _ in range(400):
          if check():
            return
          await asyncio.sleep(0.01)
        self.fail('USB did not reach expected state')

      def packet(seq, flags):
        return b.HEADER.pack(1, seq, seq, 123, flags), b'x'

      # Client must reject the wrong server even if it accepts our certificate.
      async with await listen(other) as wrong:
        port = wrong.sockets[0].getsockname()[1]
        with self.assertRaises(b.ssl.SSLCertVerificationError):
          await asyncio.open_connection('127.0.0.1', port, ssl=b.tls(comma, False), server_hostname='')
      link = b.Link('usb', '127.0.0.1', port, source='127.0.0.1', quiet=True)
      route = b.Route(link)
      self.assertFalse(route.push(*packet(0, b.KEY)))
      async with await listen(pi):
        task = asyncio.create_task(link.run(b.tls(comma, False)))
        try:
          await until(lambda: link.ready)
          self.assertFalse(route.push(*packet(1, 0)))
          self.assertTrue(route.push(*packet(2, b.KEY)))
          await until(lambda: len(received) == 1)
          old = link.writer
          old.transport.abort()
          await until(lambda: link.ready and link.writer is not old)
          self.assertFalse(route.push(*packet(3, 0)))
          self.assertTrue(route.push(*packet(4, b.KEY)))
          await until(lambda: len(received) == 2)
          self.assertEqual([item[0] for item in received], [2, 4])
        finally:
          task.cancel()
          await asyncio.gather(task, return_exceptions=True)

  async def test_transport(self):
    with tempfile.TemporaryDirectory() as tmp:
      pi, comma = (Path(tmp)/name for name in ('pi', 'comma'))
      for folder in (pi, comma):
        subprocess.run(['sh', Path(__file__).with_name('pair.sh'), folder], check=True)
      for local, remote in ((pi, comma), (comma, pi)):
        (local/'peer.pem').write_bytes((remote/'local.pem').read_bytes())
      received = []
      async def serve():
        return await asyncio.start_server(
          lambda r, w: b.receive(r, w, lambda *args: received.append(args)),
          '127.0.0.1', 0, ssl=b.tls(pi, True))

      async def until(test):
        for _ in range(300):
          if test():
            return
          await asyncio.sleep(0.01)
        self.fail('timed out')

      def frame(seq, key=False):
        data = bytes([seq])*62500
        return b.HEADER.pack(len(data), seq, seq, 123+seq, b.HEVC | int(key)), data

      async with await serve() as usb, await serve() as wifi:
        links = [b.Link(name, '127.0.0.1', srv.sockets[0].getsockname()[1])
                 for name, srv in [('usb', usb), ('wifi', wifi)]]
        route = b.Route(*links)
        tasks = [asyncio.create_task(link.run(b.tls(comma, False))) for link in links]
        try:
          await until(lambda: all(link.ready for link in links))
          self.assertFalse(route.push(*frame(0)))
          self.assertTrue(route.push(*frame(1, True)))
          self.assertIs(route.session, route.usb.writer)
          await until(lambda: len(received) == 1)
          self.assertEqual(received[0], (1, 1, 124, 3, frame(1)[1]))
          self.assertFalse(route.push(*frame(3)))
          self.assertFalse(route.push(*frame(4)))
          route.usb.writer.transport.abort()
          await until(lambda: not route.usb.ready)
          self.assertFalse(route.push(*frame(5)))
          self.assertTrue(route.push(*frame(6, True)))
          self.assertIs(route.session, route.wifi.writer)
          await until(lambda: route.usb.probes >= 3)
          self.assertTrue(route.push(*frame(7)))
          self.assertIs(route.session, route.wifi.writer)
          self.assertTrue(route.push(*frame(8, True)))
          self.assertIs(route.session, route.usb.writer)
          await until(lambda: len(received) == 4)
          self.assertEqual(sorted(x[0] for x in received), [1, 6, 7, 8])
        finally:
          for task in tasks:
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
              await task

  def test_cereal(self):
    try:
      from cereal import log
    except ImportError as exc:
      self.skipTest(str(exc))
    for stream, flags in [('roadEncodeData', 3), ('qRoadEncodeData', 1)]:
      event = log.Event.new_message(valid=True)
      packet = event.init(stream)
      packet.idx.frameId = 982
      packet.idx.encodeId = 12
      packet.idx.flags = 8
      packet.idx.timestampEof = 456
      packet.header, packet.data = b'head', b'data'
      with log.Event.from_bytes(event.to_bytes()) as e:
        header, payload = b.video(e, stream)
        self.assertEqual(b.HEADER.unpack(header), (8, 982, 12, 456, flags))
        self.assertEqual(payload, b'headdata')
      event.valid = False
      self.assertIsNone(b.video(event, stream))


if __name__ == '__main__':
  unittest.main()
