"""Deterministic overlap, freshness, stream reset and cancellation checks without the SDK."""

import threading
import time
import unittest

import numpy as np

from vision.mailbox import Decoded, Stream
from vision.results import AGE_NS, decode
from vision.thermal import Budget
from vision.transport import Source
from vision.worker import _process


class Detector:
    accelerated = True

    def __init__(self):
        self.prepared = threading.Event()
        self.entered = threading.Event()
        self.release = threading.Event()
        self.invoked = []
        self.preparers = []
        self.owners = []

    def color(self, value):
        return np.full((4, 6, 3), value, dtype=np.uint8)

    def prepare(self, rgb):
        value = int(rgb[0, 0, 0])
        self.preparers.append(threading.get_ident())
        if value == 2:
            self.prepared.set()
        return value

    def infer(self, tensor, w, h):
        self.invoked.append((tensor, w, h))
        self.owners.append(threading.get_ident())
        self.entered.set()
        if not self.release.wait(2):
            raise TimeoutError
        return []


class Pacing(unittest.TestCase):
    def test_jitter_and_hot_backoff(self):
        budget = Budget(accelerated=True)
        budget.period = 0.05
        budget.started(12.0)
        for i in range(1, 100):
            budget.started(12.0 + i * 0.05 + 0.0008)
            self.assertAlmostEqual(budget.last, 12.0 + i * 0.05)
        budget.started(100.0)
        self.assertAlmostEqual(budget.last, 99.995)
        budget.period = 0.25
        budget.started(100.25)
        self.assertEqual(budget.last, 100.25)


class Overlap(unittest.TestCase):
    def setUp(self):
        self.stream = Stream()
        self.detector = Detector()
        self.result = threading.Event()
        self.frames = []

        def observe(frame, result, fresh, times):
            if fresh:
                self.frames.append(decode(result)['frame_id'])
                self.result.set()

        self.worker = threading.Thread(
            target=_process, args=(self.stream, self.detector, True, observe), daemon=True
        )
        self.worker.start()

    def tearDown(self):
        self.detector.release.set()
        self.stream.close()
        self.worker.join(1)
        self.assertFalse(self.worker.is_alive())

    def offer(self, n, age=0):
        now = time.monotonic_ns()
        src = Source('a' * 32, n, n, n * 50_000_000, 0, now - age)
        self.stream.publish_frame(Decoded(self.stream.epoch, src, n, now))

    def test_only_one_ahead_and_flush_prepared_input(self):
        self.offer(1)
        self.assertTrue(self.detector.entered.wait(1))
        self.offer(2)
        self.assertTrue(self.detector.prepared.wait(1))
        self.offer(3)
        self.offer(4)
        self.assertEqual(self.detector.invoked, [(1, 6, 4)])
        self.stream.reset('disconnect')
        self.offer(5)
        self.detector.release.set()
        self.assertTrue(self.result.wait(1))
        self.assertEqual(self.frames, [5])
        self.assertEqual(self.detector.invoked, [(1, 6, 4), (5, 6, 4)])
        self.assertEqual(self.detector.owners, [self.worker.ident] * 2)
        self.assertNotEqual(self.detector.preparers[1], self.worker.ident)
        self.assertEqual(self.stream.stats['inference_error'], 0)

    def test_expired_input_does_not_start_npu(self):
        self.detector.release.set()
        self.offer(1, AGE_NS)
        with self.stream.lock:
            self.assertTrue(self.stream.lock.wait_for(lambda: self.stream.stats['stale_result'], timeout=0.3))
        self.assertFalse(self.detector.invoked)
        self.offer(2)
        self.assertTrue(self.result.wait(1))
        self.assertEqual(self.frames, [2])

    def test_failure_cancels_waiting_preparation(self):
        def broken(tensor, w, h):
            self.detector.invoked.append(tensor)
            raise RuntimeError

        self.detector.infer = broken
        for n in range(1, 4):
            self.offer(n)
            until = time.monotonic() + 1
            while self.stream.stats['inference_error'] < n and time.monotonic() < until:
                time.sleep(0.005)
        self.worker.join(1)
        self.assertFalse(self.worker.is_alive())
        self.assertEqual(self.stream.stats['inference_error'], 3)
        self.assertIsNone(self.stream.result)
