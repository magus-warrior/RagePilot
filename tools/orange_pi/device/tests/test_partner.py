import json
import unittest
from dataclasses import replace

import numpy as np

from partner.dashboard import PREFIX, Preview
from tests.test_pipeline import SRC
from vision.mailbox import Decoded
from vision.results import build, encode
from vision.tracking import Tracker


def observation(source=SRC):
    t = Tracker()
    t.update(source.eof_ns, [(5, 0.92, np.array([80, 98, 333, 240]))])
    return encode(build(Decoded(0, source, None, 1), (526, 330), t.active, source.received_ns + 30_000_000))


def envelope(packet):
    length, frame, key = PREFIX.unpack_from(packet)
    assert length == len(packet) - 9 and key == 3
    data = json.loads(packet[9:])
    assert data['frame_id'] == frame
    return data


class TestPartner(unittest.TestCase):
    def test_exact_match_only(self):
        p = Preview()
        s = SRC
        self.assertEqual(p.metadata(s.frame, s.seq, s.eof_ns, s.eof_ns), b'')
        p.bind(s.session)
        initial = envelope(p.metadata(s.frame, s.seq, s.eof_ns, s.eof_ns))
        self.assertNotIn('result', initial)
        for src in (
            replace(s, seq=11),
            replace(s, frame=11),
            replace(s, session='b' * 32),
            replace(s, eof_ns=1),
        ):
            self.assertFalse(p.receive(observation(src), s.eof_ns + 40_000_000))
        self.assertTrue(p.receive(observation(), s.eof_ns + 40_000_000))
        self.assertFalse(p.receive(observation(), s.eof_ns + 41_000_000))
        data = envelope(p.metadata(s.frame + 1, s.seq + 1, s.eof_ns + 50_000_000, s.eof_ns + 55_000_000))
        self.assertEqual(data['result_age_us'], 55000)
        self.assertEqual(data['result']['timestamp_eof_ns'], str(s.eof_ns))
        p.clear()
        self.assertIsNone(p.pending)
        self.assertFalse(p.receive(observation(), s.eof_ns + 70_000_000))

    def test_stale_gap_or_busy(self):
        p = Preview()
        s = SRC
        for step, delay in ((1, 300_000_000), (2, 100_000_000)):
            p.bind(s.session)
            p.metadata(s.frame, s.seq, s.eof_ns, s.eof_ns)
            self.assertTrue(p.receive(observation(), s.eof_ns + 40_000_000))
            data = envelope(p.metadata(s.frame + step, s.seq + step, s.eof_ns + delay, s.eof_ns + delay))
            self.assertNotIn('result', data)
        with p.lock:
            self.assertEqual(p.metadata(s.frame, s.seq, s.eof_ns, s.eof_ns), b'')

    def test_immediate_exact_once_and_timeout(self):
        p = Preview()
        p.bind(SRC.session)
        p.metadata(SRC.frame, SRC.seq, SRC.eof_ns, SRC.eof_ns)
        self.assertTrue(p.receive(observation(), SRC.eof_ns + 40_000_000))
        given = envelope(p.observation(SRC.eof_ns + 41_000_000))
        self.assertEqual(given['kind'], 'observation')
        self.assertEqual(given['result_age_us'], 41000)
        self.assertEqual(given['result']['frame_id'], SRC.frame)
        self.assertEqual(p.observation(SRC.eof_ns + 42_000_000), b'')
        nxt = envelope(
            p.metadata(SRC.frame + 1, SRC.seq + 1, SRC.eof_ns + 50_000_000, SRC.eof_ns + 50_000_000)
        )
        self.assertNotIn('result', nxt)
        p.bind(SRC.session)
        p.metadata(SRC.frame, SRC.seq, SRC.eof_ns, SRC.eof_ns)
        self.assertTrue(p.receive(observation(), SRC.eof_ns + 40_000_000))
        self.assertEqual(p.observation(SRC.eof_ns + 250_000_000), b'')
