"""Opt-in, display-only qRoad sender. USB wins, LAN backs it up on a keyframe."""
import asyncio
import ipaddress
import json
import os
import pathlib
import socket
import subprocess
import time
from collections import OrderedDict

from device.vision.results import Display, MAX_RESULT, PREFIX, decode
from device.vision.spec import AGE_NS, RK_REVISION
from device.vision.transport import HEADER, PING, Source, mutual_tls
from bridge import Link, Route, video

PORT = 48752
PROTOCOL = 'ragepilot-apex/1'
KEYS = pathlib.Path('/data/ragepilot-vision')
STATE = pathlib.Path('/dev/shm/ragepilot-apex')


def now():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def discover(name):
  def run(*cmd):
    return subprocess.check_output(cmd, timeout=4, text=True, stderr=subprocess.DEVNULL)
  if name == 'usb':
    host, dev = '10.77.5.2', 'usb0'
  else:
    dev = 'wlan0'
    index = str(socket.if_nametoindex(dev))
    # Resolve on Wi-Fi only. The same mDNS name may also advertise the USB IP.
    reply = json.loads(run('busctl', '--json=short', 'call', 'org.freedesktop.Avahi', '/',
                           'org.freedesktop.Avahi.Server', 'ResolveHostName', 'iisiu',
                           index, '0', 'vision-pi.local', '0', '0'))['data']
    host = str(ipaddress.IPv4Address(reply[4]))
    if str(reply[0]) != index or not ipaddress.ip_address(host).is_private:
      raise OSError('not local')
  route, = json.loads(run('ip', '-j', '-4', 'route', 'get', host))
  if route['dev'] != dev or 'gateway' in route or (name == 'usb' and route['prefsrc'] != '10.77.5.1'):
    raise OSError('wrong interface')
  return host, route['prefsrc']


class Snapshot:
  """Latest observation in private tmpfs only. Staleness checked again by readers."""
  def __init__(self, folder=STATE):
    folder.mkdir(mode=0o700, exist_ok=True)
    if folder.is_symlink() or folder.stat().st_uid != os.getuid() or folder.stat().st_mode & 0o077:
      raise PermissionError('private state directory required')
    self.path = folder/'latest'
    self.clear()

  def clear(self):
    self.path.unlink(missing_ok=True)

  def __call__(self, name, result):
    tmp = self.path.with_suffix('.tmp')
    tmp.write_text(json.dumps(dict(link=name, result=result), separators=(',', ':'), allow_nan=False))
    tmp.replace(self.path)


class Dual(Route):
  def __init__(self, keys, sink):
    self.ctx, self.peer = mutual_tls(keys, False)
    self.ctx.set_alpn_protocols([PROTOCOL])
    self.sink = sink
    self.display = Display()
    self.sources = OrderedDict()
    self.matched = self.dropped = self.sent = 0
    super().__init__(Channel('usb', self), Channel('wifi', self))

  def clear(self):
    self.session = None
    self.display.clear()
    self.sources.clear()
    self.sink.clear()

  def push(self, header, data):
    old, seq = self.session, self.last
    if not super().push(header, data):
      if old:
        self.clear()
      return False
    link = self.usb if self.session is self.usb.writer else self.wifi
    _, frame, index, stamp, flags = HEADER.unpack(header)
    if old is not self.session or index != (seq + 1) % 2**32:
      self.sink.clear()
      self.sources.clear()
      self.display.bind(link.sid)
      print('stream', link.name, flush=True)
    self.sources[str(stamp)] = Source(link.sid, frame, index, stamp, flags, 0)
    if len(self.sources) > 6:
      self.sources.popitem(last=False)
    self.sent += 1
    return True

  def result(self, link, packet):
    result = decode(packet)
    src = self.sources.get(result['timestamp_eof_ns'])
    if (not src or self.session is not link.writer or result['model'] != RK_REVISION or
        not self.display.accept(packet, src, (526, 330), now())):
      self.dropped += 1
      return
    self.matched += 1
    self.sink(link.name, self.display.current)


class Channel(Link):
  def __init__(self, name, route):
    super().__init__(name, None)
    self.route = route
    self.sid = None

  async def heartbeat(self):
    while True:
      if self.pending and time.monotonic() - min(self.pending.values()) > .55:
        self.writer.transport.abort()
        return
      if not self.pending:
        self.send(PING)
      await asyncio.sleep(.2)

  async def connect(self):
    host, source = await asyncio.to_thread(discover, self.name)
    reader, self.writer = await asyncio.wait_for(asyncio.open_connection(
      host, PORT, local_addr=(source, 0), ssl=self.route.ctx, server_hostname='',
      ssl_shutdown_timeout=.3, limit=MAX_RESULT + 4), 3)
    tls = self.writer.get_extra_info('ssl_object')
    if tls.selected_alpn_protocol() != PROTOCOL or tls.getpeercert(binary_form=True) != self.route.peer:
      raise OSError('unexpected peer')
    hello = await asyncio.wait_for(reader.readexactly(20), 1)
    if hello[:4] != b'RPV1':
      raise ValueError('bad hello')
    self.sid = hello[4:].hex()
    beat = asyncio.create_task(self.heartbeat())
    try:
      while True:
        async with asyncio.timeout(.8):
          kind = await reader.readexactly(1)
          if kind == b'R':
            prefix = await reader.readexactly(4)
            size, = PREFIX.unpack(prefix)
            if not 0 < size <= MAX_RESULT:
              raise ValueError('result size')
            self.route.result(self, prefix + await reader.readexactly(size))
          elif kind == b'A':
            reply = await reader.readexactly(HEADER.size)
            start = self.pending.pop(reply, None)
            if start is None or time.monotonic()-start > .6:
              raise ValueError('bad receipt')
            if reply == PING:
              self.probes += 1
              if self.probes == 1:
                print('paired', self.name, flush=True)
          else:
            raise ValueError('bad record')
    finally:
      beat.cancel()

  async def run(self):
    while True:
      try:
        await self.connect()
      except (ValueError, KeyError, OSError, EOFError, subprocess.SubprocessError, IndexError) as exc:
        if self.ready:
          print('lost', self.name, type(exc).__name__, flush=True)
      finally:
        if self.writer:
          if self.writer is self.route.session:
            self.route.clear()
          self.writer.close()
        self.writer = self.sid = None
        self.probes = 0
        self.pending.clear()
      await asyncio.sleep(1 if self.name == 'usb' else 3)


async def main():
  import msgq
  from cereal import log

  stream = 'qRoadEncodeData'
  sock = msgq.sub_sock(stream)
  route = Dual(KEYS, Snapshot())
  last = report = 0
  async with asyncio.TaskGroup() as tasks:
    for channel in (route.usb, route.wifi):
      tasks.create_task(channel.run())
    while True:
      current = now()
      if route.session and current - last > AGE_NS:
        route.clear()
      if route.sent and current > report:
        print('sent', route.sent, 'matched', route.matched, 'dropped', route.dropped, flush=True)
        report = current + 30_000_000_000
      raw = sock.receive(non_blocking=True)
      if raw is None:
        await asyncio.sleep(.005 if route.session else .025)
        continue
      with log.Event.from_bytes(raw) as event:
        packet = video(event, stream)
        if packet and 0 <= now() - event.qRoadEncodeData.idx.timestampEof < AGE_NS:
          if route.push(*packet):
            last = now()
        elif route.session:
          route.clear()
      await asyncio.sleep(0)


if __name__ == '__main__':
  asyncio.run(main())
