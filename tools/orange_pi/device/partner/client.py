"""Lab-only result subscriber. The camera producer never waits on it."""

import asyncio
import contextlib
import time
from collections import Counter

from vision.return_link import read_result, subscribe


def boottime_ns():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


class Subscriber:
    def __init__(self, preview, port, folder, clock=boottime_ns, notify=None):
        self.preview, self.port, self.folder, self.clock = preview, port, folder, clock
        self.ready = asyncio.Event()
        self.notify = notify
        self.stats = Counter()

    async def run(self):
        retry = 0.2
        while True:
            channel = None
            try:
                sid, rx, channel = await subscribe(self.port, self.folder)
                self.preview.bind(sid)
                self.stats['subscriptions'] += 1
                self.ready.set()
                while True:
                    blob = await read_result(rx)
                    ok = self.preview.receive(blob, self.clock())
                    self.stats['matched' if ok else 'dropped'] += 1
                    if ok and self.notify:
                        self.notify()
                    retry = 0.2
            except (EOFError, OSError, TimeoutError, ValueError):
                self.stats['disconnects'] += 1
            finally:
                self.ready.clear()
                self.preview.clear()
                if channel:
                    channel.close()
                    with contextlib.suppress(OSError, TimeoutError):
                        await asyncio.wait_for(channel.wait_closed(), 0.3)
            await asyncio.sleep(retry)
            retry = min(2, retry * 2)
