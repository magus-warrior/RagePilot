"""HTTPS onboarding service. No authority to configure system networks."""

import asyncio
import hmac
import json
import logging
import os
import re
import signal
import socket
import struct
import time
from ipaddress import ip_address
from pathlib import Path

from aiohttp import web

from . import client
from .identity import COOKIE, RUNTIME, STATE, Claims, tls_context
from .links import inventory, listeners, local_address
from .settings import Invalid, checked

PORT = 8443
STATIC = Path(__file__).resolve().parent.parent / 'static'
HEADERS = {
    'Cache-Control': 'no-store',
    'Referrer-Policy': 'no-referrer',
    'X-Content-Type-Options': 'nosniff',
    'X-Frame-Options': 'DENY',
    'Content-Security-Policy': "default-src 'none'; script-src 'self'; style-src 'self'; "
    "connect-src 'self'; frame-ancestors 'none'; form-action 'none'; base-uri 'none'",
    'Cross-Origin-Resource-Policy': 'same-origin',
    'Permissions-Policy': 'camera=(), microphone=(), geolocation=()',
}
ASSETS = {
    '/': ('index.html', 'text/html'),
    '/app.js': ('app.js', 'text/javascript'),
    '/style.css': ('style.css', 'text/css'),
}


def strict_object(items):
    result = dict(items)
    if len(result) != len(items):
        raise ValueError('Duplicate key')
    return result


def response(payload, status=200):
    return web.json_response(payload, status=status, headers=HEADERS)


def denied(status=403):
    return response({'error': 'Request refused.'}, status)


class Setup:
    def __init__(self, hostname, port=PORT):
        self.host = hostname
        self.port = port
        self.claims = Claims()
        self.active = {}
        self.cache = None
        self.cached_at = 0
        self.lock = asyncio.Lock()
        self.assets = {url: ((STATIC / file).read_bytes(), mime) for url, (file, mime) in ASSETS.items()}

    def context(self, req):
        if not req.secure or not req.transport:
            return None
        local = ip_address(req.transport.get_extra_info('sockname')[0])
        peer = ip_address(req.transport.get_extra_info('peername')[0])
        if local not in self.active:
            return None
        address, name = self.active[local]
        if peer not in address.network or not local_address(peer):
            return None
        numeric = f'[{local}]' if local.version == 6 else str(local)
        hosts = req.headers.getall('Host', [])
        if len(hosts) != 1 or hosts[0] not in (f'{self.host}:{self.port}', f'{numeric}:{self.port}'):
            return None
        return {'interface': name, 'address': str(local), 'origin': 'https://' + hosts[0]}

    async def status(self):
        async with self.lock:
            if self.cache is None or time.monotonic() - self.cached_at > 2:
                self.cache = await asyncio.to_thread(inventory)
                self.cached_at = time.monotonic()
            return self.cache

    async def handle(self, req):
        try:
            async with asyncio.timeout(6):
                return await self.route(req)
        except Invalid as exc:
            return response({'error': str(exc)}, 409)
        except (ValueError, TypeError, UnicodeError, RecursionError, web.HTTPException):
            return denied(400)
        except Exception:
            # Neither submitted credentials nor exception text go to the journal.
            return response({'error': 'Service unavailable. Check the connection and retry.'}, 503)

    async def route(self, req):
        context = self.context(req)
        if not context or req.raw_path != req.path or 'Content-Encoding' in req.headers:
            return denied()
        path = req.path
        if req.method == 'GET':
            if req.can_read_body:
                return denied(400)
            if path in self.assets:
                body, mime = self.assets[path]
                return web.Response(body=body, content_type=mime, charset='utf-8', headers=HEADERS)
        elif req.method == 'POST':
            if req.headers.getall('Origin', []) != [context['origin']]:
                return denied()
            if req.content_type != 'application/json' or not req.content_length or req.content_length > 2048:
                return denied(413)
            body = json.loads((await req.read()).decode('utf-8'), object_pairs_hook=strict_object)
            if not isinstance(body, dict):
                return denied(400)
            if path == '/api/claim' and set(body) == {'code'}:
                token = self.claims.exchange(body['code'])
                if not token:
                    return response(
                        {'error': 'Code unavailable or incorrect. Request another code on the Pi.'}, 401
                    )
                result = response({'ok': True})
                result.set_cookie(
                    COOKIE, token, secure=True, httponly=True, samesite='Strict', path='/', max_age=600
                )
                return result
        else:
            return denied(405)
        if not self.claims.valid(req.cookies.get(COOKIE)):
            return denied(401)
        if req.method == 'GET' and path == '/api/status':
            snapshot = await self.status()
            if not self.claims.valid(req.cookies.get(COOKIE)):
                return denied(401)
            return response(
                {
                    **snapshot,
                    'browser': context,
                    'csrf': self.claims.csrf,
                    'name': self.host,
                    'remaining': max(0, int(self.claims.until - self.claims.clock())),
                    'changes': client.available(),
                    'named': req.host == f'{self.host}:{self.port}',
                }
            )

        async def operation(op, params):
            token = req.cookies.get(COOKIE)
            payload = await client.call(op, token, context['address'], params)
            if not self.claims.valid(token):
                return denied(401)
            self.cache = None
            return response(payload)

        if req.method == 'GET' and path in ('/api/networks', '/api/pending'):
            return await operation(path.split('/')[-1], {})
        if req.method == 'POST':
            csrf = req.headers.get('X-Setup-CSRF', '')
            if not csrf.isascii() or not hmac.compare_digest(self.claims.csrf, csrf):
                return denied()
            if path == '/api/plan':
                config = checked(body)
                if config['kind'] != 'ethernet':
                    return denied(400)
                return response(
                    {'url': 'https://' + config.get('ip', self.host) + ':' + str(self.port) + '/'}
                )
            if path == '/api/scan' and not body:
                return await operation('scan', {})
            if path == '/api/saved':
                return await operation('saved', body)
            if path == '/api/changes':
                if req.host != f'{self.host}:{self.port}':
                    raise Invalid('Use the device .local name for a connection test.')
                if self.claims.until - self.claims.clock() < 70:
                    raise Invalid('Unlock the device again before starting a network trial.')
                return await operation('start', checked(body))
            match = re.fullmatch('/api/changes/([0-9a-f]{32})/(confirm|revert)', path)
            if match and not body:
                return await operation(match[2], {'id': match[1]})
            if path == '/api/logout' and not body:
                self.claims.logout()
                result = response({'ok': True})
                result.del_cookie(COOKIE, path='/', secure=True, httponly=True, samesite='Strict')
                return result
        return denied(404)

    async def local_claim(self, reader, writer):
        try:
            _, uid, _ = struct.unpack(
                '3i', writer.get_extra_info('socket').getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
            )
            if uid == os.getuid() and self.active:
                packet = {
                    'name': self.host,
                    'fingerprint': self.fingerprint,
                    'code': self.claims.open(),
                    'urls': [f'https://{addr}:{self.port}/' for addr in self.active if addr.version == 4],
                }
                writer.write(json.dumps(packet).encode() + b'\n')
                await writer.drain()
        finally:
            writer.close()

    def runner(self):
        app = web.Application(client_max_size=2048)
        app.router.add_route('*', '/{tail:.*}', self.handle)
        return web.AppRunner(
            app,
            access_log=None,
            auto_decompress=False,
            keepalive_timeout=4,
            max_line_size=1024,
            max_field_size=2048,
            max_headers=32,
            read_bufsize=8192,
            shutdown_timeout=2,
        )


def bound_socket(interface, ip, port):
    family = socket.AF_INET6 if ip.version == 6 else socket.AF_INET
    s = socket.socket(family, socket.SOCK_STREAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, interface.encode() + b'\0')
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if ip.version == 6:
            s.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
            s.bind((str(ip.ip), port, 0, socket.if_nametoindex(interface)))
        else:
            s.bind((str(ip.ip), port))
        s.setblocking(False)
        return s
    except BaseException:
        s.close()
        raise


async def main():
    os.umask(0o077)
    logging.getLogger('aiohttp.server').disabled = True
    stop = asyncio.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        asyncio.get_running_loop().add_signal_handler(sig, stop.set)
    setup = Setup(socket.gethostname() + '.local')
    runner = setup.runner()
    await runner.setup()
    sites = {}
    tls = None
    RUNTIME.mkdir(mode=0o700, exist_ok=True)
    path = RUNTIME / 'claim.sock'
    path.unlink(missing_ok=True)
    cli = await asyncio.start_unix_server(setup.local_claim, path)
    try:
        while not stop.is_set():
            try:
                next_links = await asyncio.to_thread(listeners)
            except Exception:
                next_links = {}
            for key in set(sites) - set(next_links):
                setup.active.pop(key[1].ip, None)
                await sites.pop(key).stop()
            if next_links and not tls:
                tls, setup.fingerprint = tls_context(STATE, setup.host, [ip.ip for _, ip in next_links])
            for key in set(next_links) - set(sites):
                dev, ip = key
                try:
                    sock = bound_socket(dev, ip, PORT)
                except OSError:
                    continue
                site = web.SockSite(runner, sock, ssl_context=tls, backlog=16)
                await site.start()
                sites[key] = site
                setup.active[ip.ip] = (ip, next_links[key])
            try:
                await asyncio.wait_for(stop.wait(), 5)
            except TimeoutError:
                pass
    finally:
        cli.close()
        await cli.wait_closed()
        await runner.cleanup()
        path.unlink(missing_ok=True)


if __name__ == '__main__':
    asyncio.run(main())
