"""RagePilot v1 transport. Receipts do not report perception or drive anything."""

import asyncio
import contextlib
import secrets
import ssl
import struct
import time
from dataclasses import dataclass
from pathlib import Path

HEADER = struct.Struct('!IIIQB')
KEY, HEVC = 1, 2
PING = bytes(HEADER.size)
LIMIT = 4 * 1024 * 1024


@dataclass(frozen=True, slots=True)
class Source:
    session: str
    frame: int
    seq: int
    eof_ns: int
    flags: int
    received_ns: int

    @property
    def codec(self):
        return 'h265' if self.flags & HEVC else 'h264'


def mutual_tls(folder, server):
    folder = Path(folder)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER if server else ssl.PROTOCOL_TLS_CLIENT)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_REQUIRED
    ctx.load_cert_chain(folder / 'local.pem', folder / 'local.key')
    ctx.load_verify_locations(cafile=str(folder / 'peer.pem'))
    peer = ssl.PEM_cert_to_DER_cert((folder / 'peer.pem').read_text())
    return ctx, peer


class Receiver:
    def __init__(self, stream, peer_der):
        self.stream = stream
        self.peer = peer_der
        self.session = None
        self.last_rx_ns = None
        self.last_ping_ns = None
        self.packets = self.pings = self.rejected = 0

    async def receive(self, reader, writer):
        ssl_object = writer.get_extra_info('ssl_object')
        if self.session or not ssl_object or ssl_object.getpeercert(binary_form=True) != self.peer:
            self.rejected += 1
            writer.close()
            return
        self.session = secrets.token_hex(16)
        self.stream.reset('open')
        try:
            while True:
                header = await asyncio.wait_for(reader.readexactly(HEADER.size), 5)
                if header == PING:
                    self.last_ping_ns = time.monotonic_ns()
                    self.pings += 1
                else:
                    size, frame, seq, stamp, flags = HEADER.unpack(header)
                    if not 0 < size <= LIMIT or flags & ~(KEY | HEVC) or not stamp:
                        self.rejected += 1
                        break
                    data = await asyncio.wait_for(reader.readexactly(size), 2)
                    meta = Source(self.session, frame, seq, stamp, flags, time.monotonic_ns())
                    self.stream.offer(meta, data)
                    self.packets += 1
                self.last_rx_ns = time.monotonic_ns()
                writer.write(header)
                await asyncio.wait_for(writer.drain(), 0.5)
        except (OSError, EOFError, TimeoutError):
            pass
        finally:
            self.session = self.last_rx_ns = self.last_ping_ns = None
            self.stream.reset('disconnect')
            writer.close()
            with contextlib.suppress(OSError, TimeoutError):
                await asyncio.wait_for(writer.wait_closed(), 0.5)
