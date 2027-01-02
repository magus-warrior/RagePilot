"""Private replay access and resource bounds, using temporary keys and loopback only."""

import asyncio
import json
import ssl
import tempfile
import unittest
from contextlib import asynccontextmanager
from ipaddress import ip_address, ip_interface
from pathlib import Path
from unittest.mock import patch

from aiohttp import ClientSession, TCPConnector

from partner.clip import Clip, source, valid
from partner.player import COOKIE, serve

META = dict(frame=0, objects=[[1, 9, 0.31, 0.0, 0.04, 0.25, 0.5]], size=[1928, 1208], preview=[1280, 802])
HEADERS = {'X-Apex-Replay': '1'}


class Recording(unittest.TestCase):
    def test_metadata(self):
        self.assertTrue(valid(META, 0))
        self.assertFalse(valid(META, 1))
        for k, v in (
            ('frame', False),
            ('preview', [1280, 1208]),
            ('size', [1929, 1208]),
            ('objects', META['objects'] * 2),
            ('objects', [[1, 9, float('nan'), 0.0, 0.04, 0.25, 0.5]]),
            ('objects', [[2, 9, 1, 0.5, 0.04, 0.25, 0.5]]),
            ('objects', [[1, 9, 0.05, 0.1, 0.2, 0.3, 0.4]]),
            ('extra', 2),
        ):
            self.assertFalse(valid({**META, k: v}, 0))

    def test_recording_restrictions(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'empty.hevc'
            path.touch()
            with self.assertRaises(ValueError):
                source(path)
            path.write_bytes(b'fixture')
            link = Path(folder) / 'alias.hevc'
            link.symlink_to(path)
            with self.assertRaises(OSError):
                source(link)
            with source(path) as handle:
                self.assertEqual(handle.read(), b'fixture')
        for args in [('other', 0, 1), ('cpu', -1, 1), ('int8', 0, 1201), ('int8', 0, 0)]:
            with self.assertRaises(ValueError):
                Clip(*args)


@asynccontextmanager
async def trial(viewer=None, client='127.0.0.1'):
    clip = Clip('int8', 0, 2)
    clip.frames.append((META, b'fixture'))
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        with (
            patch('partner.player.presentation', return_value=('lo', ip_interface('127.0.0.1/24'))),
            patch('partner.player.STATE', root),
            patch('partner.player.RUNTIME', root),
        ):
            ready = asyncio.Future()
            server = asyncio.create_task(serve(clip, True, 0, ready, 15, viewer))
            url, done = await asyncio.wait_for(ready, 3)
            try:
                trust = ssl.create_default_context(cafile=str(root / 'setup.pem'))
                connector = TCPConnector(ssl=trust, local_addr=(client, 0))
                async with ClientSession(connector=connector, headers=HEADERS) as session:
                    yield session, url, root
            finally:
                done.set()
                await server


class Access(unittest.IsolatedAsyncioTestCase):
    async def test_locked_until_exchange(self):
        async with trial() as (session, url, root):
            async with session.get(url + 'info') as r:
                self.assertEqual(r.status, 401)
            reader, writer = await asyncio.open_unix_connection(root / 'view.sock')
            code = json.loads(await reader.readline())['code']
            writer.close()
            await writer.wait_closed()
            origin = {'Origin': url[:-1]}
            async with session.post(url + 'unlock', data=code) as r:
                self.assertEqual(r.status, 403)
            async with session.post(url + 'unlock', headers=origin, data=code) as r:
                self.assertEqual(r.status, 200)
                token = r.cookies[COOKIE]
                self.assertTrue(token['secure'] and token['httponly'])
                self.assertEqual(token['samesite'], 'Strict')
                cookies = {COOKIE: token.value}
            async with session.post(url + 'unlock', headers=origin, data=code) as r:
                self.assertEqual(r.status, 403)
            async with session.get(url + 'info', cookies=cookies) as r:
                self.assertEqual((await r.json())['frames'], [META])
            async with session.get(url + 'more/1', cookies=cookies) as r:
                self.assertEqual((await r.json())['frames'], [])
            async with session.post(url + 'lock', headers=origin, cookies=cookies) as r:
                self.assertEqual(r.status, 200)
                self.assertEqual(str(r.cookies[COOKIE]['max-age']), '0')
            async with session.get(url + 'frame/0', cookies=cookies) as r:
                self.assertEqual(r.status, 401)

    async def test_specified_viewer_and_foreign_browser(self):
        for client, expected in [('127.0.0.2', 200), ('127.0.0.3', 403)]:
            async with trial(ip_address('127.0.0.2'), client) as (session, url, root):
                self.assertFalse((root / 'view.sock').exists())
                async with session.get(url + 'frame/0') as r:
                    self.assertEqual(r.status, expected)
                for headers in [
                    {'Origin': 'https://fake.invalid'},
                    {'Host': 'fake.invalid'},
                    {'Sec-Fetch-Site': 'cross-site'},
                ]:
                    async with session.get(url + 'info', headers=headers) as r:
                        self.assertEqual(r.status, 403)
                self.assertFalse((root / 'view.sock').exists())

    async def test_refuse_ineligible_addresses(self):
        with patch('partner.player.presentation', return_value=('lo', ip_interface('127.0.0.1/24'))):
            for address in ['127.0.0.0', '127.0.0.1', '127.0.0.255', '10.77.5.1', '::1']:
                with self.assertRaises(ValueError):
                    await serve(Clip('int8', 0, 1), True, port=0, viewer=ip_address(address))
