"""Local inference consuming only the latest decoded sample."""

import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext

from detect import Detector

from .decoder import rgb_image
from .results import AGE_NS, FAST_REVISION, REVISION, build, encode
from .thermal import Budget
from .tracking import Tracker


def inference_loop(stream, ready, observe=None, detector_factory=Detector):
    big = {4, 5, 6, 7} & os.sched_getaffinity(0)
    if len(big) == 4:
        os.sched_setaffinity(0, big)
    try:
        detector = detector_factory()
        fast = hasattr(detector, 'color')
    except Exception:
        stream.reset('model_unavailable')
        ready.set()
        return
    ready.set()
    try:
        _process(stream, detector, fast, observe)
    finally:
        if hasattr(detector, 'close'):
            detector.close()


def _process(stream, detector, fast, observe):
    epoch = None
    revision = getattr(detector, 'revision', FAST_REVISION if fast else REVISION)
    accelerated = getattr(detector, 'accelerated', False)
    budget = Budget(accelerated=accelerated)
    stop = threading.Event()

    def prepare():
        while not stop.is_set():
            checked = budget.wait(stream, stop)
            if checked is None:
                return None
            frame = stream.get_frame(stop)
            if frame is None:
                return None
            if time.monotonic() - checked > 0.25 and budget.interval() is None:
                continue
            budget.started(time.monotonic())
            start = time.monotonic_ns()
            image = detector.color(frame.image) if fast else rgb_image(frame.image)
            size = (image.shape[1], image.shape[0]) if fast else image.size
            rgb_ns = time.monotonic_ns()
            tensor = detector.prepare(image) if accelerated else image
            return frame, size, tensor, rgb_ns - start, time.monotonic_ns() - rgb_ns

    # Only CPU color conversion and letterboxing can overlap the current NPU
    # invocation. One future at most, no queue of old tensors or SDK calls.
    ahead = ThreadPoolExecutor(1, thread_name_prefix='vision-prepare') if accelerated else nullcontext()
    pending = None
    errors = 0
    with ahead as pool:
        try:
            while not stream.closed:
                try:
                    work, pending = pending, None
                    item = work.result() if work else prepare()
                    if item is None:
                        break
                    frame, size, tensor, rgb_ns, resize_ns = item
                    with stream.lock:
                        if (
                            stream.closed
                            or stream.epoch != frame.epoch
                            or time.monotonic_ns() - frame.source.received_ns >= AGE_NS
                        ):
                            stream.stats['stale_result'] += 1
                            continue
                    if pool:
                        pending = pool.submit(prepare)
                    if epoch != frame.epoch:
                        tracker = Tracker(max_interval_ns=900_000_000)
                        epoch = frame.epoch
                    start = time.monotonic_ns()
                    boxes = detector.infer(tensor, *size) if accelerated else detector(tensor)
                    detected_ns = time.monotonic_ns()
                    tracker.update(frame.source.eof_ns, boxes)
                    done = time.monotonic_ns()
                    if accelerated:
                        # Aggregate stage duration only. No image, object or source identifiers.
                        with stream.lock:
                            device = getattr(detector, 'device_us', 0)
                            if 0 < device <= 1_000_000:
                                stream.stats['npu_device_us'] += device
                                stream.stats['npu_calls'] += 1
                            stream.stats['color_us'] += rgb_ns // 1000
                            stream.stats['resize_us'] += resize_ns // 1000
                            stream.stats['detect_us'] += (detected_ns - start) // 1000
                            stream.stats['track_us'] += (done - detected_ns) // 1000
                    result = encode(build(frame, size, tracker.active, done, revision))
                    fresh = stream.publish_result(frame, result, AGE_NS)
                    if observe:
                        observe(
                            frame,
                            result,
                            fresh,
                            (
                                rgb_ns / 1e6,
                                (resize_ns + detected_ns - start) / 1e6,
                                (done - detected_ns) / 1e6,
                            ),
                        )
                    errors = 0
                except Exception:
                    epoch = None
                    with stream.lock:
                        stream.stats['inference_error'] += 1
                        stream.result = None
                    errors += 1
                    if errors >= 3:
                        return
        finally:
            # Unblock an idle or thermally paused preparation before joining.
            stop.set()
            with stream.lock:
                stream.lock.notify_all()
