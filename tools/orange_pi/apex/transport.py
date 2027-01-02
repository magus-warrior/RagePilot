"""RagePilot v1 transport. Receipts do not report perception or drive anything."""

import ssl
import struct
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


