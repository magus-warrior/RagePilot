"""A bounded compressed queue and a one-frame decoded slot, independent of inference."""

import threading
import time
from collections import Counter, deque
from dataclasses import dataclass

from .transport import KEY, Source

MAX_PACKETS = 6
MAX_BYTES = 8 * 1024 * 1024
TIMEOUT_NS = 500_000_000


@dataclass(frozen=True, slots=True)
class Packet:
    epoch: int
    source: Source
    data: bytes


@dataclass(frozen=True, slots=True)
class Decoded:
    epoch: int
    source: Source
    image: object
    decoded_ns: int


class Stream:
    def __init__(self):
        self.lock = threading.Condition()
        self.stats = Counter()
        self.queue = deque()
        self.bytes = self.epoch = 0
        self.last = self.latest = self.result = None
        self.closed = False

    def _reset(self, reason):
        self.stats[reason] += 1
        self.stats['flushed'] += len(self.queue)
        self.epoch += 1
        self.queue.clear()
        self.last = self.latest = self.result = None
        self.bytes = 0
        self.lock.notify_all()

    def reset(self, reason, epoch=None):
        with self.lock:
            if epoch is None or epoch == self.epoch:
                self._reset(reason)

    def offer(self, src, data):
        with self.lock:
            if self.closed:
                return False
            old = self.last
            if old and (
                src.session != old.session
                or src.codec != old.codec
                or src.seq != (old.seq + 1) % 2**32
                or src.eof_ns <= old.eof_ns
                or src.eof_ns - old.eof_ns > TIMEOUT_NS
                or src.received_ns - old.received_ns > TIMEOUT_NS
            ):
                self._reset('discontinuity')
            if len(self.queue) >= MAX_PACKETS or self.bytes + len(data) > MAX_BYTES:
                self._reset('overload')
            if not self.last and not src.flags & KEY:
                self.stats['need_key'] += 1
                return False
            self.last = src
            self.queue.append(Packet(self.epoch, src, data))
            self.bytes += len(data)
            self.stats['accepted'] += 1
            self.stats['max_depth'] = max(self.stats['max_depth'], len(self.queue))
            self.lock.notify_all()
            return True

    def get_packet(self):
        with self.lock:
            if not self.queue and not self.closed:
                self.lock.wait(0.05)
            if self.last and time.monotonic_ns() - self.last.received_ns > TIMEOUT_NS:
                self._reset('idle')
            if not self.queue:
                return None
            pkt = self.queue.popleft()
            self.bytes -= len(pkt.data)
            return pkt

    def publish_frame(self, frame):
        with self.lock:
            if frame.epoch != self.epoch or self.closed:
                self.stats['stale_decode'] += 1
                return
            if self.latest is not None:
                self.stats['superseded'] += 1
            self.latest = frame
            self.stats['decoded'] += 1
            self.lock.notify_all()

    def get_frame(self, stop=None):
        with self.lock:
            self.lock.wait_for(lambda: self.latest is not None or self.closed or (stop and stop.is_set()))
            if stop and stop.is_set():
                return None
            frame, self.latest = self.latest, None
            return frame

    def publish_result(self, frame, result, limit_ns):
        with self.lock:
            if frame.epoch != self.epoch or time.monotonic_ns() - frame.source.received_ns > limit_ns:
                self.stats['stale_result'] += 1
                return False
            if self.result is not None:
                self.stats['superseded_result'] += 1
            self.result = (frame.epoch, frame.source.received_ns + limit_ns, result)
            self.lock.notify_all()
            self.stats['results'] += 1
            return True

    def take_result(self, epoch):
        with self.lock:
            if epoch != self.epoch or self.closed or self.result is None:
                return None
            _, deadline, result = self.result
            self.result = None
            if time.monotonic_ns() >= deadline:
                self.stats['expired_result'] += 1
                return None
            return result

    def close(self):
        with self.lock:
            self.closed = True
            self._reset('shutdown')
