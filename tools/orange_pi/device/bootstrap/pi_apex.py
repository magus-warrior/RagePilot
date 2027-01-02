"""Paired USB and LAN adapter for the installed Apex Vision supervisor."""
import asyncio
import os
import contextlib
import ipaddress
import secrets
import signal
import socket
import sys
import time
from pathlib import Path

# Working directory is the selected, verified Pi release. Keep the add-on separate.
sys.path.insert(0, str(Path.cwd()))
from vision.daemon import network, usb_device
from vision.supervisor import Supervisor
from vision.transport import HEADER, KEY, PING, Source, mutual_tls

PORT = 48752
PROTOCOL = 'ragepilot-apex/1'
KEYS = Path.home()/'.local/share/ragepilot-vision/keys'


def interfaces():
  result = set()
  for link in network('addr', 'show', 'up'):
    dev = link['ifname']
    usb = dev.startswith('en') and (Path('/sys/class/net')/dev/'device/driver').resolve().name == 'cdc_ncm'
    if usb:
      if usb_device() != (dev, link['ifindex']):
        continue
    elif dev != 'end1' and not (Path('/sys/class/net')/dev/'wireless').exists():
      continue
    for item in link['addr_info']:
      addr = item['local']
      subnet = ipaddress.ip_interface(f"{addr}/{item['prefixlen']}").network
      if not subnet.is_private or (usb and addr != '10.77.5.2'):
        continue
      result.add((dev, link['ifindex'], addr, subnet, usb))
  return result


class Accessory:
  def __init__(self):
    # A later runtime switch must also fail before opening either listener.
    if os.environ.get('BACKEND') != 'int8':
      raise SystemExit('Paired Apex Vision requires BACKEND=int8')
    self.ctx, self.peer = mutual_tls(KEYS, True)
    self.ctx.set_alpn_protocols([PROTOCOL])
    self.stream = Supervisor(backend=os.environ['BACKEND'])
    self.owner = None
    self.clients = {}
    self.servers = {}
    self.packets = 0

  def reset(self, why):
    self.owner = None
    self.stream.reset(why)

  async def results(self):
    while True:
      await self.stream.result_ready.wait()
      self.stream.result_ready.clear()
      packet = self.stream.take_result(self.stream.epoch)
      writer = self.owner
      if writer and packet:
        try:
          writer.write(b'R' + packet)
          await asyncio.wait_for(writer.drain(), .15)
        except (TimeoutError, OSError):
          writer.close()

  async def client(self, key, reader, writer):
    dev, _, _, subnet, usb = key
    peer = writer.get_extra_info('peername')[0]
    tls = writer.get_extra_info('ssl_object')
    try:
      if (key not in self.servers or key in self.clients or ipaddress.ip_address(peer) not in subnet or
          (usb and peer != '10.77.5.1') or tls.selected_alpn_protocol() != PROTOCOL or
          tls.getpeercert(binary_form=True) != self.peer):
        return
      self.clients[key] = writer
      session = secrets.token_hex(16)
      writer.write(b'RPV1' + bytes.fromhex(session))
      print('paired', dev, flush=True)
      while key in self.servers:
        header = await asyncio.wait_for(reader.readexactly(HEADER.size), 3)
        if header != PING:
          size, frame, seq, stamp, flags = HEADER.unpack(header)
          if not 0 < size <= 1048576 or flags & ~KEY or not stamp:
            return
          data = await asyncio.wait_for(reader.readexactly(size), .6)
          if self.owner is not writer:
            if not flags & KEY:
              return
            # The sender issues one stream only. A queued old keyframe must
            # never reclaim ownership after a newer one on the other link.
            if self.stream.last and stamp <= self.stream.last.eof_ns:
              return
            self.reset('switch')
            self.owner = writer
            print('stream', dev, flush=True)
          self.stream.offer(Source(session, frame, seq, stamp, flags, time.monotonic_ns()), data)
          self.packets += 1
        writer.write(b'A' + header)
        await asyncio.wait_for(writer.drain(), .3)
    except (EOFError, OSError, TimeoutError):
      pass
    finally:
      if self.owner is writer:
        self.reset('disconnect')
      if self.clients.get(key) is writer:
        del self.clients[key]
      writer.close()

  async def listen(self, key):
    dev, _, addr, _, _ = key
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, dev.encode() + b'\0')
      sock.bind((addr, PORT))
      sock.setblocking(False)
      self.servers[key] = await asyncio.start_server(lambda r, w: self.client(key, r, w),
        sock=sock, ssl=self.ctx, ssl_handshake_timeout=3, ssl_shutdown_timeout=.5, backlog=4)
      print('listening', dev, addr, flush=True)
    except BaseException:
      sock.close()
      raise

  def close(self, key):
    self.servers.pop(key).close()
    if key in self.clients:
      self.clients[key].close()

  async def run(self):
    stop = asyncio.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
      asyncio.get_running_loop().add_signal_handler(sig, stop.set)
    worker = asyncio.create_task(self.stream.run())
    tx = asyncio.create_task(self.results())
    report = 0
    try:
      while not stop.is_set():
        if worker.done() or tx.done():
          raise RuntimeError('Apex task stopped')
        wanted = await asyncio.to_thread(interfaces)
        for key in self.servers.keys() - wanted:
          self.close(key)
        for key in wanted - self.servers.keys():
          try:
            await self.listen(key)
          except OSError as exc:
            print('bind', key[0], exc, flush=True)
        if time.monotonic() >= report:
          print('health', self.stream.state, self.packets, dict(self.stream.stats), self.stream.worker_stats, flush=True)
          report = time.monotonic() + 15
        with contextlib.suppress(TimeoutError):
          await asyncio.wait_for(stop.wait(), 1)
    finally:
      for key in list(self.servers):
        self.close(key)
      tx.cancel()
      self.stream.close()
      await asyncio.gather(tx, worker, return_exceptions=True)


if __name__ == '__main__':
  asyncio.run(Accessory().run())
