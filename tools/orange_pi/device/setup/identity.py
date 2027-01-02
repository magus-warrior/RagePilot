"""Setup TLS identity and one-use local claim, separate from the USB pair."""

import datetime as dt
import hashlib
import hmac
import os
import secrets
import ssl
import time
from pathlib import Path

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

STATE = Path.home() / '.local/state/ragepilot-setup'
RUNTIME = Path('/run/user') / str(os.getuid()) / 'ragepilot-setup'
COOKIE = '__Host-rp_setup'


def tls_context(folder, host, addresses):
    """Keep the leaf stable through lease renewals. Use the .local name after a move."""
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    if folder.stat().st_uid != os.getuid() or folder.stat().st_mode & 0o077:
        raise PermissionError('Setup identity directory must be private')
    pem = folder / 'setup.pem'
    if not pem.exists():
        key = ec.generate_private_key(ec.SECP256R1())
        now = dt.datetime.now(dt.timezone.utc)
        name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, host)])
        cert = (
            x509.CertificateBuilder()
            .issuer_name(name)
            .subject_name(name)
            .public_key(key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - dt.timedelta(minutes=10))
            .not_valid_after(now + dt.timedelta(days=365))
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
            .add_extension(
                x509.SubjectAlternativeName(
                    [x509.DNSName(host)] + [x509.IPAddress(addr) for addr in addresses]
                ),
                critical=False,
            )
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
            .sign(key, hashes.SHA256())
        )
        data = cert.public_bytes(serialization.Encoding.PEM) + key.private_bytes(
            serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()
        )
        tmp = folder / ('.new-' + secrets.token_hex(8))
        with os.fdopen(os.open(tmp, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600), 'wb') as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, pem)
    if pem.is_symlink() or pem.stat().st_uid != os.getuid() or pem.stat().st_mode & 0o077:
        raise PermissionError('Insecure setup identity file')
    cert = x509.load_pem_x509_certificate(pem.read_bytes())
    if dt.datetime.now(dt.timezone.utc) >= cert.not_valid_after_utc:
        raise ValueError('Setup certificate expired, renew locally')
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(pem)
    return ctx, cert.fingerprint(hashes.SHA256()).hex(':').upper()


class Claims:
    """One owner at a time. Only a local Unix socket can open a claim window."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.proof = self.token = self.csrf = None
        self.claim_until = self.until = self.left = 0

    def open(self):
        code = secrets.token_hex(10)
        self.proof = hashlib.sha256(code.encode()).digest()
        self.left = 5
        self.claim_until = self.clock() + 180
        return code

    def exchange(self, code):
        if not self.proof or not self.left or self.clock() >= self.claim_until:
            return None
        self.left -= 1
        if not isinstance(code, str) or not hmac.compare_digest(
            self.proof, hashlib.sha256(code.encode()).digest()
        ):
            return None
        self.proof = None
        self.token = secrets.token_urlsafe(32)
        self.csrf = secrets.token_urlsafe(32)
        self.until = self.clock() + 600
        return self.token

    def valid(self, cookie):
        return bool(
            self.token
            and self.clock() < self.until
            and cookie
            and cookie.isascii()
            and hmac.compare_digest(cookie, self.token)
        )

    def logout(self):
        self.token = self.csrf = None
        self.until = 0
