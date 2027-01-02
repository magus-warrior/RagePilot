import asyncio
import random
import tempfile
import time
import unittest
from copy import deepcopy
from dataclasses import replace
from itertools import permutations

import numpy as np

from bench import connect
from detect import letterbox, postprocess
from tests.fixture import keys
from vision.decoder import random_access
from vision.mailbox import MAX_PACKETS, Decoded, Stream
from vision.results import AGE_NS, Display, build, check, decode, encode
from vision.tracking import Tracker, assignment
from vision.transport import HEADER, HEVC, KEY, LIMIT, PING, Receiver, Source, mutual_tls

SRC = Source('a' * 32, 88, 42, 2**63 + 723, KEY, time.monotonic_ns())


class Continuity(unittest.TestCase):
    def test_access_unit(self):
        avc = b'\0\0\1\x67a\0\0\0\1\x68b\0\0\1\x65c'
        hevc = b'\0\0\1\x40a\0\0\1\x42b\0\0\1\x44c\0\0\1\x26d'
        self.assertTrue(random_access(avc, 'h264'))
        self.assertTrue(random_access(hevc, 'h265'))
        self.assertFalse(random_access(avc[5:], 'h264'))
        self.assertFalse(random_access(hevc[5:], 'h265'))
        self.assertFalse(random_access(hevc, 'h264'))
        self.assertFalse(random_access(b'\0' * 100, 'h264'))

    def test_gaps_and_overload(self):
        stream = Stream()

        def offer(i, flags=0, session='a', length=1):
            source = replace(SRC, seq=i % (2**32), eof_ns=SRC.eof_ns + i, session=session, flags=flags)
            return stream.offer(source, b'x' * length)

        self.assertFalse(offer(1))
        self.assertTrue(offer(-1, KEY))
        self.assertTrue(offer(0))
        self.assertFalse(offer(2))
        self.assertFalse(offer(3))
        self.assertTrue(offer(4, KEY))
        stale = Decoded(stream.epoch, SRC, None, 0)
        self.assertFalse(offer(5, HEVC))
        self.assertTrue(offer(6, HEVC | KEY))
        self.assertFalse(offer(7, HEVC, 'foreign'))
        stream.publish_frame(stale)
        self.assertIsNone(stream.latest)
        self.assertFalse(stream.publish_result(stale, b'x', 10**16))
        self.assertTrue(offer(20, KEY, 'a', LIMIT))
        self.assertTrue(offer(21, 0, 'a', LIMIT))
        self.assertFalse(offer(22))
        self.assertEqual((stream.bytes, len(stream.queue)), (0, 0))
        for i in range(MAX_PACKETS):
            self.assertTrue(offer(i, KEY if not i else 0))
        self.assertFalse(offer(MAX_PACKETS))
        self.assertTrue(offer(100, KEY))
        self.assertFalse(offer(100))
        self.assertEqual(stream.stats['overload'], 2)

    def test_no_stale_predictions(self):
        s = Stream()
        frame = Decoded(0, replace(SRC, received_ns=time.monotonic_ns() - AGE_NS), None, 1)
        self.assertFalse(s.publish_result(frame, b'late', AGE_NS))
        self.assertIsNone(s.result)
        s.publish_frame(frame)
        s.publish_frame(replace(frame, decoded_ns=2))
        self.assertEqual(s.get_frame().decoded_ns, 2)
        self.assertEqual(s.stats['superseded'], 1)

    def test_assignment(self):
        rng = random.Random(18)
        for n in range(1, 6):
            for _ in range(8):
                cost = [[rng.random() for _ in range(n + 1)] for _ in range(n)]
                optimum = min(
                    sum(cost[i][j] for i, j in enumerate(cols)) for cols in permutations(range(n + 1), n)
                )
                self.assertAlmostEqual(sum(cost[i][j] for i, j in assignment(cost)), optimum)

    def test_transform(self):
        self.assertEqual(letterbox(526, 330), ((640, 402), (0, 119, 0, 119)))
        heads = [np.zeros((1, 85, n, n), dtype=np.float32) for n in (80, 40, 20)]
        p = heads[0][0, :, 40, 40]
        p[4], p[5] = 0.5, 0.8
        detections = postprocess(heads, 526, 330)
        self.assertEqual(len(detections), 1)
        cls, score, box = detections[0]
        self.assertEqual(cls, 0)
        self.assertAlmostEqual(score, 0.4)
        np.testing.assert_allclose((box[:2] + box[2:]) / 2, [263, 165])
        p[5] = np.nan
        with self.assertRaises(ValueError):
            postprocess(heads, 526, 330)


class Metadata(unittest.TestCase):
    def setUp(self):
        t = Tracker()
        t.update(SRC.eof_ns, [(5, 0.8, np.array([0, 10, 230, 230]))])
        frame = Decoded(0, SRC, None, 1)
        self.size = (526, 330)
        self.result = build(frame, self.size, t.active, SRC.received_ns + 10_000_000)
        self.display = Display()
        self.display.bind(SRC.session)

    def test_match_and_clear(self):
        blob = encode(self.result)
        self.assertEqual(decode(blob)['timestamp_eof_ns'], str(SRC.eof_ns))
        now = SRC.eof_ns + 20_000_000
        for bad in (
            replace(SRC, session='x'),
            replace(SRC, frame=99),
            replace(SRC, flags=HEVC),
            replace(SRC, seq=9),
            replace(SRC, eof_ns=1),
        ):
            self.assertFalse(self.display.accept(blob, bad, self.size, now))
        self.assertFalse(self.display.accept(blob, SRC, self.size, SRC.eof_ns - 1))
        self.assertFalse(self.display.accept(blob, SRC, self.size, SRC.eof_ns + AGE_NS + 1))
        self.assertTrue(self.display.accept(blob, SRC, self.size, now))
        self.assertFalse(self.display.accept(blob, SRC, self.size, now))
        self.assertTrue(self.display.visible(SRC, now))
        self.assertFalse(self.display.visible(replace(SRC, frame=11), now))
        self.assertFalse(self.display.visible(SRC, SRC.eof_ns + AGE_NS + 1))
        self.display.clear()
        self.assertFalse(self.display.accept(blob, SRC, self.size, now))

    def test_strict_schema(self):
        for key, bad in [
            ('timestamp_eof_ns', '01'),
            ('timestamp_eof_ns', str(2**64)),
            ('frame_id', True),
            ('model', 'unknown'),
            ('version', 2),
            ('image', [0, 1]),
            ('tracks', self.result['tracks'] * 65),
            ('pad', [0, 0, 0, 0]),
            ('steering', 1),
            ('tracks', self.result['tracks'] * 2),
        ]:
            with self.assertRaises(ValueError):
                check({**self.result, key: bad})
        for key, bad in [
            ('xyxy', [0, 0, 0, 0]),
            ('xyxy', [0, 0, 1, 2]),
            ('id', -1),
            ('uncertainty', 0),
            ('score', float('nan')),
            ('score', float('inf')),
        ]:
            value = deepcopy(self.result)
            value['tracks'][0][key] = bad
            with self.assertRaises(ValueError):
                encode(value)
        for bad in (b'xx', b'\0' * 30000, encode(self.result)[:-1], b'\0\0\0\2{}'):
            with self.assertRaises(ValueError):
                decode(bad)


class Transport(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        pi, self.sender, self.stranger = keys(self.tmp.name)
        ctx, peer = mutual_tls(pi, True)
        self.stream = Stream()
        self.receiver = Receiver(self.stream, peer)
        self.server = await asyncio.start_server(self.receiver.receive, '127.0.0.1', 0, ssl=ctx)
        self.port = self.server.sockets[0].getsockname()[1]

    async def asyncTearDown(self):
        self.server.close()
        await self.server.wait_closed()
        self.tmp.cleanup()

    async def test_unpaired(self):
        loop = asyncio.get_running_loop()
        old = loop.get_exception_handler()
        # asyncio debug mode logs expected server-side TLS alerts during this test.
        errors = []
        loop.set_exception_handler(lambda _, context: errors.append(context))
        try:
            try:
                r, w = await connect(self.stranger, self.port)
                try:
                    w.write(PING)
                    await w.drain()
                    self.assertEqual(await asyncio.wait_for(r.read(21), 1), b'')
                finally:
                    w.close()
                    await w.wait_closed()
            except OSError:
                pass
            self.assertIsNone(self.receiver.session)
            self.assertEqual(self.receiver.pings, 0)
            self.assertTrue(all(isinstance(err.get('exception'), OSError) for err in errors))
        finally:
            loop.set_exception_handler(old)

    async def test_bad_headers(self):
        for bad in ((LIMIT + 1, 0, 0, 1, 1), (1, 0, 0, 0, 1), (0, 0, 0, 1, 1), (1, 0, 0, 1, 4)):
            r, w = await connect(self.sender, self.port)
            w.write(HEADER.pack(*bad))
            self.assertEqual(await asyncio.wait_for(r.read(21), 1), b'')
            w.close()
            await w.wait_closed()
        self.assertEqual(self.receiver.rejected, 4)
        self.assertEqual(self.receiver.packets, 0)

    async def test_receipt_boundaries(self):
        for _ in range(2):
            r, w = await connect(self.sender, self.port)
            h = HEADER.pack(4, 88, 100, 9999, KEY)
            w.write(PING + h + b'da')
            self.assertEqual(await r.readexactly(21), PING)
            with self.assertRaises(TimeoutError):
                await asyncio.wait_for(r.read(1), 0.04)
            w.write(b'ta')
            self.assertEqual(await r.readexactly(21), h)
            self.assertEqual(self.stream.queue[0].data, b'data')
            w.close()
            await w.wait_closed()
            await asyncio.sleep(0.01)
            self.assertFalse(self.stream.queue)
            self.assertIsNone(self.receiver.session)


class SafetyChecks(unittest.TestCase):
    def test_optional_compute_pacing(self):
        from vision.thermal import Budget

        temps = iter((40, 58, 63, 66, 69, 65, 61, 60))
        budget = Budget(lambda: next(temps))
        self.assertEqual([budget.interval() for _ in range(8)], [0.2, 0.25, 0.5, 1.0, None, None, None, 0.25])

        def missing():
            raise OSError

        self.assertIsNone(Budget(missing).interval())

    def test_result_delivery_once(self):
        stream = Stream()
        src = replace(SRC, received_ns=time.monotonic_ns())
        frame = Decoded(stream.epoch, src, None, 0)
        self.assertTrue(stream.publish_result(frame, b'payload', AGE_NS))
        self.assertIsNone(stream.take_result(999))
        self.assertEqual(stream.take_result(stream.epoch), b'payload')
        self.assertIsNone(stream.take_result(stream.epoch))
        self.assertTrue(stream.publish_result(frame, b'dead', AGE_NS))
        stream.reset('disconnect')
        self.assertIsNone(stream.take_result(stream.epoch))
