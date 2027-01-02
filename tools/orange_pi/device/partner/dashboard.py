"""Optional dashboard side of the loopback prototype, stdlib only.

Type 3 is opt-in. Legacy clients must never see these records. The source of
identity is the exact qRoad packet, independent of modelV2 or radar timestamps.
"""

import json
import struct
import threading
from collections import OrderedDict

from vision.results import Display, decode
from vision.spec import AGE_NS
from vision.transport import Source

PREFIX = struct.Struct('!IIB')
MAX_SOURCE_FRAMES = 6


class Preview:
    def __init__(self):
        self.lock = threading.Lock()
        self.display = Display()
        self.sources = OrderedDict()
        self.pending = None

    def bind(self, session):
        with self.lock:
            self.display.bind(session)
            self.sources.clear()
            self.pending = None

    def clear(self):
        self.bind(None)

    def receive(self, packet, now_ns):
        """Run off the main video path. No waiting for video frames or future results."""
        try:
            result = decode(packet)
        except ValueError:
            return False
        with self.lock:
            frame = self.sources.get(result['timestamp_eof_ns'])
            if not frame or not self.display.accept(packet, frame, (526, 330), now_ns):
                return False
            self.pending = frame
            return True

    def _take(self, now_ns):
        if self.pending:
            frame, self.pending = self.pending, None
            age = now_ns - frame.eof_ns
            if 0 <= age < AGE_NS and str(frame.eof_ns) in self.sources:
                return {'result': self.display.current, 'result_age_us': age // 1000}
        return {}

    @staticmethod
    def _record(frame_id, value):
        data = json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
        if len(data) > 25 * 1024:
            return b''
        return PREFIX.pack(len(data), frame_id, 3) + data

    def observation(self, now_ns):
        """Optional immediate delivery to the same explicitly negotiated preview."""
        with self.lock:
            value = self._take(now_ns)
            if not value:
                return b''
            frame = value['result']
            value.update(
                kind='observation',
                version=1,
                camera='road',
                stream='qRoad',
                frame_id=frame['frame_id'],
                session=frame['session'],
            )
        return self._record(frame['frame_id'], value)

    def metadata(self, frame_id, seq, eof_ns, now_ns):
        """Return an optional extension before the unmodified 9-byte-header preview."""
        if not self.lock.acquire(blocking=False):
            return b''
        try:
            session = self.display.session
            if not session or not 0 < eof_ns < 2**64 or not 0 <= now_ns - eof_ns < AGE_NS:
                return b''
            if self.sources:
                previous = next(reversed(self.sources.values()))
                if eof_ns <= previous.eof_ns or seq != (previous.seq + 1) % 2**32:
                    self.sources.clear()
                    self.pending = None
                    self.display.bind(session)
            self.sources[str(eof_ns)] = Source(session, frame_id, seq, eof_ns, 0, 0)
            while len(self.sources) > MAX_SOURCE_FRAMES:
                self.sources.popitem(last=False)
            value = dict(
                version=1,
                camera='road',
                stream='qRoad',
                session=session,
                frame_id=frame_id,
                encode_id=seq,
                timestamp_eof_ns=str(eof_ns),
                age_us=(now_ns - eof_ns) // 1000,
            )
            value.update(self._take(now_ns))
        finally:
            self.lock.release()
        return self._record(frame_id, value)
