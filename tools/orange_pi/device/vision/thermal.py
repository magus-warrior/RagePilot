"""Back off optional CPU work before the board's first (75 C) thermal trip."""

import time
from pathlib import Path


def peak_temp():
    values = [int(path.read_text()) / 1000 for path in Path('/sys/class/thermal').glob('thermal_zone*/temp')]
    if not values or min(values) < -40 or max(values) > 150:
        raise ValueError('Unavailable temperature')
    return max(values)


class Budget:
    def __init__(self, read=peak_temp, accelerated=False):
        self.accelerated = accelerated
        self.read = read
        self.last = 0
        self.period = None
        self.paused = False

    def interval(self):
        try:
            temp = self.read()
        except (ValueError, OSError):
            self.paused = True
            return None
        if temp >= 69 or (self.paused and temp > 60):
            self.paused = True
            return None
        self.paused = False
        if temp >= 66:
            return 1.0
        if temp >= 63:
            return 0.5
        if temp >= 58:
            return 0.25
        return 0.05 if self.accelerated else 0.2

    def started(self, now):
        # Pace to an absolute clock at the nominal 20 fps. A small scheduler
        # overshoot must not accumulate into a dropped entire frame. Limit
        # catch-up to 5 ms and always use the actual time for reduced rates.
        if self.accelerated and self.period == 0.05 and self.last:
            self.last = min(now, max(self.last + self.period, now - 0.005))
        else:
            self.last = now

    def wait(self, stream, stop=None):
        def stopped():
            return stream.closed or (stop is not None and stop.is_set())

        while not stopped():
            delay = self.period = self.interval()
            if delay is None:
                with stream.lock:
                    stream.result = None
                    stream.stats['thermal_pause'] += 1
                    stream.lock.wait_for(stopped, timeout=1)
                continue
            checked = time.monotonic()
            due = self.last + delay
            with stream.lock:
                stream.lock.wait_for(stopped, timeout=max(0, due - time.monotonic()))
            if not stopped():
                return checked
