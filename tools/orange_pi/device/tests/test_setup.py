import json
import socket
import ssl
import tempfile
import unittest
from ipaddress import ip_address, ip_interface
from pathlib import Path
from unittest.mock import patch

from aiohttp import ClientSession, TCPConnector, web

from setup.identity import COOKIE, Claims, tls_context
from setup.links import local_address
from setup.server import Setup


class Enrollment(unittest.TestCase):
    def test_lockout_rotation_expiry(self):
        now = 0
        c = Claims(lambda: now)
        code = c.open()
        for i in range(5):
            self.assertIsNone(c.exchange('x'))
        self.assertIsNone(c.exchange(code))
        code = c.open()
        now = 180
        self.assertIsNone(c.exchange(code))
        token = c.exchange(c.open())
        self.assertTrue(c.valid(token))
        self.assertFalse(c.valid('bad'))
        self.assertFalse(c.valid('É'))
        newer = c.exchange(c.open())
        self.assertFalse(c.valid(token))
        now += 600
        self.assertFalse(c.valid(newer))

    def test_network_scope(self):
        for ip in ('10.77.5.1', '10.77.5.2', '10.77.5.3', '8.8.8.8', '::1', '2001:db8::1', '127.0.0.1'):
            self.assertFalse(local_address(ip_address(ip)))
        for ip in ('192.168.1.3', 'fd00::1', 'fe80::1', '10.12.1.2', '169.254.5.80'):
            self.assertTrue(local_address(ip_address(ip)))


class Loopback:
    async def __aenter__(self):
        self.tmp = tempfile.TemporaryDirectory()
        address = ip_interface('127.0.0.1/32')
        root = Path(self.tmp.name)
        self.ctx, fp = tls_context(root, 'test.local', [address.ip])
        _, fp2 = tls_context(root, 'test.local', [address.ip])
        assert fp == fp2
        self.client_ctx = ssl.create_default_context(cafile=str(root / 'setup.pem'))
        self.mock = patch('setup.server.local_address', lambda peer: peer == address.ip)
        self.mock.start()
        sock = socket.socket()
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
        self.app = Setup('test.local', port)
        self.app.active[address.ip] = (address, 'ethernet')
        self.runner = self.app.runner()
        await self.runner.setup()
        site = web.SockSite(self.runner, sock, ssl_context=self.ctx)
        await site.start()
        self.origin = f'https://127.0.0.1:{port}'
        return self

    async def __aexit__(self, *args):
        await self.runner.cleanup()
        self.mock.stop()
        self.tmp.cleanup()


class Server(unittest.IsolatedAsyncioTestCase):
    async def test_access(self):
        async with Loopback() as test:
            origin, app = test.origin, test.app
            async with ClientSession(origin, connector=TCPConnector(ssl=test.client_ctx)) as client:
                for path in ('/', '/app.js', '/style.css'):
                    r = await client.get(path)
                    self.assertEqual(r.status, 200)
                    self.assertIn("frame-ancestors 'none'", r.headers['Content-Security-Policy'])
                    self.assertEqual(r.headers['Cache-Control'], 'no-store')
                    await r.read()
                for path in ('/api/status', '/setup.pem', '/app.js?code=bad'):
                    self.assertIn((await client.get(path)).status, (401, 403))
                self.assertEqual((await client.get('/', headers={'Host': 'other.local'})).status, 403)
                proof = app.claims.open()
                post = {'code': proof}
                ok = {'Origin': origin}
                for headers in ({}, {'Origin': 'https://other.local'}):
                    self.assertEqual(
                        (await client.post('/api/claim', json=post, headers=headers)).status, 403
                    )
                self.assertEqual(
                    (await client.post('/api/claim', json={'code': 'z' * 2100}, headers=ok)).status, 413
                )
                duplicate = await client.post(
                    '/api/claim',
                    data='{"code":"x","code":"y"}',
                    headers={**ok, 'Content-Type': 'application/json'},
                )
                self.assertEqual(duplicate.status, 400)
                r = await client.post('/api/claim', json=post, headers=ok)
                self.assertEqual(r.status, 200)
                self.assertEqual((await client.post('/api/claim', json=post, headers=ok)).status, 401)
                cookie = r.cookies[COOKIE]
                self.assertTrue(cookie['secure'] and cookie['httponly'])
                self.assertEqual(cookie['samesite'], 'Strict')
                auth = {'Cookie': f'{COOKIE}={cookie.value}'}
                status = await client.get('/api/status', headers=auth)
                data = await status.json()
                self.assertEqual(status.status, 200)
                self.assertNotIn('password', json.dumps(data))
                self.assertEqual(data['browser']['interface'], 'ethernet')
                self.assertEqual(
                    (await client.post('/api/logout', json={}, headers={**auth, **ok})).status, 403
                )
                mutate = {**auth, **ok, 'X-Setup-CSRF': data['csrf']}
                self.assertEqual((await client.post('/api/logout', json={}, headers=mutate)).status, 200)
                self.assertEqual((await client.get('/api/status', headers=auth)).status, 401)
