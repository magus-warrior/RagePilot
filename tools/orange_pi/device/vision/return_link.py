"""Separate result protocol for loopback experiments. No deployed comma endpoint."""

import asyncio
import contextlib
import ssl
import struct

from .results import MAX_RESULT, PREFIX, decode
from .transport import mutual_tls

PROTOCOL = 'ragepilot-vision-results/1'
HELLO = struct.Struct('!4s16s')
MAGIC = b'RPV1'


def result_tls(folder, server):
    ctx, peer = mutual_tls(folder, server)
    ctx.set_alpn_protocols([PROTOCOL])
    return ctx, peer


def authorized(writer, peer):
    tls = writer.get_extra_info('ssl_object')
    return tls and tls.selected_alpn_protocol() == PROTOCOL and tls.getpeercert(binary_form=True) == peer


class Results:
    """Never block video receipt, decoder or tracker on a slow result consumer."""

    def __init__(self, receiver, peer):
        self.receiver, self.peer = receiver, peer
        self.writer = None

    async def serve(self, reader, writer):
        transport = self.receiver
        stream = transport.stream
        session, epoch = transport.session, stream.epoch
        if not session or not authorized(writer, self.peer) or self.writer:
            writer.close()
            return
        self.writer = writer
        ready = getattr(stream, 'result_ready', None)
        remote = asyncio.create_task(reader.read(1)) if ready is not None else None
        if remote:
            remote.add_done_callback(lambda task: ready.set())
        try:
            writer.write(HELLO.pack(MAGIC, bytes.fromhex(session)))
            await asyncio.wait_for(writer.drain(), 0.1)
            # A result subscriber sends no commands. Any inbound data ends the subscription.
            while not stream.closed and epoch == stream.epoch and session == transport.session:
                if ready is not None:
                    ready.clear()
                    if remote.done():
                        break
                packet = stream.take_result(epoch)
                if packet is not None:
                    writer.write(packet)
                    await asyncio.wait_for(writer.drain(), 0.1)
                if ready is not None:
                    await ready.wait()
                    continue
                # Threaded reference bench, independent of the asynchronous supervisor.
                try:
                    await asyncio.wait_for(reader.read(1), 0.005)
                    break
                except TimeoutError:
                    pass
        except (EOFError, OSError, TimeoutError):
            pass
        finally:
            if remote:
                remote.cancel()
                await asyncio.gather(remote, return_exceptions=True)
            self.writer = None
            writer.close()
            with contextlib.suppress(OSError, TimeoutError):
                await asyncio.wait_for(writer.wait_closed(), 0.3)


async def subscribe(port, folder):
    ctx, peer = result_tls(folder, False)
    reader, writer = await asyncio.wait_for(
        asyncio.open_connection('127.0.0.1', port, ssl=ctx, server_hostname='', limit=MAX_RESULT + 4), 2
    )
    try:
        if not authorized(writer, peer):
            raise ssl.SSLError('Unexpected result peer or protocol')
        magic, session = HELLO.unpack(await asyncio.wait_for(reader.readexactly(HELLO.size), 0.6))
        if magic != MAGIC:
            raise ValueError('Unexpected result version')
        return session.hex(), reader, writer
    except BaseException:
        writer.close()
        raise


async def read_result(reader):
    header = await reader.readexactly(PREFIX.size)
    (length,) = PREFIX.unpack(header)
    if not 0 < length <= MAX_RESULT:
        raise ValueError('Invalid result size')
    packet = header + await asyncio.wait_for(reader.readexactly(length), 0.2)
    decode(packet)
    return packet
