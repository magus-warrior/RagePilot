import asyncio
import time
import unittest

from tests.fixture import fixture
from vision.results import decode
from vision.supervisor import Supervisor
from vision.transport import Source


async def until(check, timeout=8):
    async with asyncio.timeout(timeout):
        while not check():
            await asyncio.sleep(0.02)


class Worker(unittest.IsolatedAsyncioTestCase):
    async def test_crash_recovery(self):
        packets = await asyncio.to_thread(lambda: list(fixture(False, 40)))
        s = Supervisor(prewarm=True)
        job = asyncio.create_task(s.run())

        async def drive(base):
            start = time.monotonic()
            seen = []
            for i, (flags, bits) in enumerate(packets):
                await asyncio.sleep(max(0, start + i * 0.05 - time.monotonic()))
                seq = base + i
                s.offer(Source('a' * 32, seq + 1, seq, 1 + seq * 50000000, flags, time.monotonic_ns()), bits)
                returned = s.take_result(s.epoch)
                if returned:
                    data = decode(returned)
                    self.assertGreaterEqual(data['encode_id'], base)
                    self.assertEqual(data['frame_id'], data['encode_id'] + 1)
                    seen.append(data)
            self.assertTrue(seen, dict(s.stats))
            self.assertIn(5, [t['class'] for t in seen[-1]['tracks']])

        try:
            await until(lambda: s.state == 'ready')
            await drive(0)
            previous = s.epoch
            s.child.kill()
            await until(lambda: s.state == 'unavailable')
            self.assertGreater(s.epoch, previous)
            self.assertIsNone(s.take_result(s.epoch))
            flags, bits = packets[0]
            s.offer(Source('a' * 32, 45, 44, 1 + 44 * 50000000, flags, time.monotonic_ns()), bits)
            await until(lambda: s.state == 'ready')
            await drive(60)
        finally:
            s.close()
            await asyncio.wait_for(job, 5)
