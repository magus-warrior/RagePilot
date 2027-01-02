import asyncio
import contextlib
import unittest
from unittest.mock import patch

from tests.fixture import fixture
from tests.service import laboratory, probe, send
from vision.daemon import usb_device
from vision.return_link import subscribe
from vision.transport import HEADER, LIMIT, PING


class Service(unittest.IsolatedAsyncioTestCase):
    async def test_candidates(self):
        preview = await asyncio.to_thread(lambda: list(fixture(False, 40)))
        road = await asyncio.to_thread(lambda: list(fixture(True, 40)))
        async with laboratory() as lab:
            with self.assertRaises((OSError, EOFError)):
                rx, tx = await lab.connect(foreign=True)
                try:
                    await send(rx, tx, PING)
                finally:
                    tx.close()
            with self.assertRaises((OSError, EOFError)):
                await subscribe(lab.ports['results'], lab.source)
            sid, seen, receipt = await probe(lab, preview)
            self.assertGreater(seen, 0)
            self.assertLess(receipt, 600)
            async with lab.link() as (new, rx, tx, results, _):
                self.assertNotEqual(new, sid)
                flags, bits = preview[1]
                await send(rx, tx, HEADER.pack(len(bits), 4, 4, 17, flags), bits)
                with self.assertRaises(TimeoutError):
                    await asyncio.wait_for(results.read(1), 0.28)
                # An oversized frame closes both links. No result is reused across sessions.
                tx.write(HEADER.pack(LIMIT + 1, 5, 5, 30, 1))
                await tx.drain()
                self.assertEqual(await asyncio.wait_for(rx.read(1), 1), b'')
                self.assertEqual(await asyncio.wait_for(results.read(1), 1), b'')
            full, seen, receipt = await probe(lab, road)
            self.assertNotEqual(new, full)
            self.assertGreater(seen, 0)
            self.assertLess(receipt, 600)

    async def test_lazy_start_and_ingress(self):
        packets = await asyncio.to_thread(lambda: list(fixture(False, 20)))
        async with laboratory(warm=False) as lab:
            self.assertEqual((await lab.status('idle'))['packets'], 0)
            rx, tx = await lab.connect()
            try:
                await send(rx, tx, PING)
                flags, bits = packets[0]
                await send(rx, tx, HEADER.pack(len(bits), 1, 1, 1, flags), bits)
                for _ in range(15):
                    await asyncio.sleep(0.1)
                    await send(rx, tx, PING)
                await lab.status('ready')
                await send(rx, tx, PING)
            finally:
                tx.close()
                with contextlib.suppress(OSError):
                    await tx.wait_closed()
            await probe(lab, packets)

    def test_wrong_paths(self):
        for route in [
            {},
            {'dev': 'end1', 'dst': '10.77.5.1', 'prefsrc': '10.77.5.2'},
            {'dev': 'enu1', 'dst': '10.77.5.1', 'prefsrc': '10.77.5.2', 'gateway': '10.77.5.9'},
            {'dev': 'enu1', 'dst': '10.77.5.1', 'prefsrc': '10.77.5.3'},
        ]:
            with patch('vision.daemon.network', return_value=[route]):
                self.assertIsNone(usb_device())
