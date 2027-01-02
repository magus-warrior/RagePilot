"""Opt-in road video transport. No vehicle publishers or network configuration."""
import argparse
import asyncio
import contextlib
import json
import ssl
import struct
import time
from pathlib import Path

# payload bytes, camera frame ID, encoder sequence, capture EOF ns, flags
HEADER = struct.Struct('!IIIQB')
KEY, HEVC = 1, 2
LIMIT = 4 * 1024 * 1024
PING = bytes(HEADER.size)
PORT = 48751


def tls(folder, server):
  folder = Path(folder)
  ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER if server else ssl.PROTOCOL_TLS_CLIENT)
  ctx.minimum_version = ssl.TLSVersion.TLSv1_2
  ctx.check_hostname = False  # Trust only the paired device's self-signed certificate.
  ctx.verify_mode = ssl.CERT_REQUIRED
  ctx.load_cert_chain(folder/'local.pem', folder/'local.key')
  ctx.load_verify_locations(cafile=str(folder/'peer.pem'))
  return ctx


def video(event, stream):
  packet = getattr(event, stream)
  idx = packet.idx
  if not event.valid or not idx.timestampEof or not packet.data:
    return None
  flags = HEVC if stream == 'roadEncodeData' else 0
  if idx.flags & 8:
    flags |= KEY
  data = (packet.header if flags & KEY else b'') + packet.data
  return HEADER.pack(len(data), idx.frameId, idx.encodeId, idx.timestampEof, flags), data


async def receive(reader, writer, sink):
  try:
    while True:
      header = await asyncio.wait_for(reader.readexactly(HEADER.size), 5)
      if header != PING:
        size, frame, seq, stamp, flags = HEADER.unpack(header)
        if not 0 < size <= LIMIT or flags & ~(KEY | HEVC) or not stamp:
          break
        data = await asyncio.wait_for(reader.readexactly(size), 2)
        sink(frame, seq, stamp, flags, data)
      writer.write(header)  # Receipt only. No inferred objects or actuator commands.
      await writer.drain()
  except (OSError, EOFError, asyncio.TimeoutError):
    pass
  finally:
    writer.close()


class Link:
  def __init__(self, name, host, port=PORT, *, source=None, quiet=False):
    self.name, self.host, self.port = name, host, port
    self.source, self.quiet = source, quiet
    self.writer = None
    self.probes = 0
    self.pending = {}

  @property
  def ready(self):
    return self.writer is not None and self.probes > 0

  def send(self, header, data=b''):
    if len(self.pending) >= 6 or header in self.pending:
      self.writer.transport.abort()
      self.probes = 0
      return False
    self.pending[header] = time.monotonic()
    self.writer.write(header + data)
    return True

  async def heartbeat(self):
    while True:
      if not self.pending:
        self.send(PING)
      await asyncio.sleep(0.2)

  async def run(self, ctx):
    last_error = None
    while True:
      heartbeat = None
      try:
        reader, self.writer = await asyncio.wait_for(
          asyncio.open_connection(self.host, self.port, ssl=ctx, server_hostname='',
                                  local_addr=(self.source, 0) if self.source else None), 3)
        heartbeat = asyncio.create_task(self.heartbeat())
        while True:
          async with asyncio.timeout(0.6):
            reply = await reader.readexactly(HEADER.size)
          start = self.pending.pop(reply, None)
          if start is None or time.monotonic() - start > 0.6:
            raise OSError('late or unknown receipt')
          if reply == PING:
            self.probes += 1
            if self.probes == 1:
              last_error = None
              print(self.name, 'paired receiver ready', flush=True)
          elif not self.quiet:
            _, frame, _, stamp, _ = HEADER.unpack(reply)
            print(json.dumps(dict(link=self.name, frame=frame, eof_ns=stamp,
                                  roundtrip_ms=round((time.monotonic()-start)*1000, 2))), flush=True)
      except (OSError, EOFError, asyncio.TimeoutError) as exc:
        if not self.quiet or last_error != type(exc):
          print(self.name, 'disconnected', repr(exc), flush=True)
        last_error = type(exc)
      finally:
        if heartbeat:
          heartbeat.cancel()
        if self.writer:
          self.writer.close()
        self.writer = None
        self.pending.clear()
        self.probes = 0
      await asyncio.sleep(1)


class Route:
  def __init__(self, usb, wifi=None):
    self.usb, self.wifi = usb, wifi
    self.session = self.last = None

  def push(self, header, data):
    size, _, seq, _, flags = HEADER.unpack(header)
    usb, wifi = self.usb, self.wifi
    link = usb if usb.ready or wifi is None else wifi
    if wifi and self.session is wifi.writer and wifi.ready and usb.probes < 3:
      link = wifi
    if not link.ready or not 0 < size == len(data) <= LIMIT:
      self.session = None
      return False
    if not flags & KEY:
      if wifi and self.session is wifi.writer and wifi.ready:
        link = wifi  # Finish the current group before returning to USB.
      if self.session is not link.writer or seq != (self.last + 1) % 2**32:
        self.session = None
        return False
    if not link.send(header, data):
      self.session = None
      return False
    self.session, self.last = link.writer, seq
    return True


async def main(args):
  if args.listen:
    def sink(frame, seq, stamp, flags, data):
      if args.quiet:
        return
      print(json.dumps(dict(frame=frame, seq=seq, eof_ns=stamp, key=bool(flags & KEY),
                            codec='hevc' if flags & HEVC else 'h264', size=len(data))), flush=True)
    server = await asyncio.start_server(lambda r, w: receive(r, w, sink), args.listen,
                                        PORT, ssl=tls(args.keys, True), ssl_handshake_timeout=4)
    async with server:
      await server.serve_forever()
    return

  import msgq
  from cereal import log
  stream = 'roadEncodeData' if args.full else 'qRoadEncodeData'
  sock = msgq.sub_sock(stream)
  ctx = tls(args.keys, False)
  route = Route(Link('usb', args.usb, source=args.usb_source, quiet=args.quiet),
                Link('wifi', args.wifi, quiet=args.quiet) if args.wifi else None)
  tasks = [asyncio.create_task(link.run(ctx)) for link in (route.usb, route.wifi) if link]
  try:
    while True:
      raw = sock.receive(non_blocking=True)
      if raw is None:
        await asyncio.sleep(0.005 if route.session else 0.025)
        continue
      with log.Event.from_bytes(raw) as event:
        packet = video(event, stream)
        if packet and 0 <= time.clock_gettime_ns(time.CLOCK_BOOTTIME) - event.logMonoTime <= 250_000_000:
          previous = route.session
          if route.push(*packet) and previous is not route.session:
            print('streaming', stream, 'via', 'usb' if route.session is route.usb.writer else 'wifi', flush=True)
        else:
          route.session = None
      await asyncio.sleep(0)
  finally:
    for task in tasks:
      task.cancel()


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--keys', required=True)
  mode = parser.add_mutually_exclusive_group(required=True)
  mode.add_argument('--listen', help='Pi bind address')
  mode.add_argument('--usb', help='Pi USB address')
  parser.add_argument('--wifi', help='Pi Wi-Fi address')
  parser.add_argument('--usb-source', help='Local IPv4 address of the comma USB interface')
  parser.add_argument('--quiet', action='store_true', help='Omit per-frame logs')
  parser.add_argument('--full', action='store_true', help='Use main road HEVC instead of preview')
  args = parser.parse_args()
  if args.usb and args.usb == args.wifi:
    parser.error('supply distinct Pi addresses for --usb and --wifi')
  if args.listen and (args.wifi or args.usb_source):
    parser.error('--wifi and --usb-source are sender options')
  with contextlib.suppress(KeyboardInterrupt):
    asyncio.run(main(args))
