"""Client for the optional local helper. No network privilege in the web server."""

import asyncio
import hashlib
import json
import socket
import struct
from pathlib import Path

from .settings import Invalid

SOCKET = Path('/run/ragepilot-network.sock')


def available():
    return SOCKET.is_socket()


async def call(op, token, address, body):
    if not available():
        raise Invalid('Network changes are not enabled on this device.')
    request = {
        'op': op,
        'owner': hashlib.sha256(token.encode()).hexdigest(),
        'address': address,
        'body': body,
    }
    reader, writer = await asyncio.open_unix_connection(SOCKET, limit=32768)
    try:
        _, uid, _ = struct.unpack(
            '3i', writer.get_extra_info('socket').getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
        )
        if uid != 0:
            raise Invalid('Cannot verify the network helper.')
        data = json.dumps(request, ensure_ascii=False, allow_nan=False).encode() + b'\n'
        if len(data) > 4096:
            raise Invalid('Settings too long.')
        writer.write(data)
        await writer.drain()
        reply = json.loads(await reader.readline())
        if 'error' in reply:
            raise Invalid(reply['error'])
        return reply
    finally:
        writer.close()
