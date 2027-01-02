"""Sandboxed MPP and local inference worker. Only pipes connect to the receiver."""

import ctypes
import os
import sys
import threading
import time

from .decoder import decode_loop
from .fast import FastDetector
from .ipc import COUNTER_DATA, COUNTERS, GENERATION, INPUT, METRICS, READY
from .mailbox import Stream
from .transport import HEVC, KEY, LIMIT, Source
from .worker import inference_loop


def output(stream, wire):
    due = time.monotonic() + 1
    while not stream.closed:
        with stream.lock:
            stream.lock.wait_for(
                lambda: stream.closed or stream.result is not None, timeout=max(0, due - time.monotonic())
            )
            result = stream.take_result(stream.epoch)
            generation = stream.generation
            if time.monotonic() >= due:
                metrics = COUNTER_DATA.pack(*(stream.stats[k] for k in COUNTERS))
                due = time.monotonic() + 1
            else:
                metrics = None
        if result:
            wire.write(GENERATION.pack(generation) + result)
        if metrics:
            wire.write(GENERATION.pack(METRICS) + metrics)
        if result or metrics:
            wire.flush()


def isolate(backend):
    if (
        os.path.exists('/run/dbus/system_bus_socket')
        or os.getcwd() != '/app'
        or not all(os.statvfs(path).f_flag & os.ST_RDONLY for path in ('/proc', '/sys', '/usr'))
    ):
        raise SystemExit('Worker requires isolation')
    if backend == 'cpu':
        # ncnn samples /proc/self/auxv at import. Verify NEON FP16 before
        # disabling dumps, still before any model or source packet is loaded.
        import ncnn

        if not ncnn.cpu_support_arm_asimdhp():
            raise SystemExit(4)
    if ctypes.CDLL(None).prctl(4, 0, 0, 0, 0):
        raise OSError('Cannot prevent worker core dumps')
    # Keep native library diagnostics away from the binary output pipe.
    wire = os.fdopen(os.dup(sys.stdout.fileno()), 'wb')
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    if backend == 'int8':
        from .rockchip import NPUDetector

        detector = NPUDetector
    elif backend == 'cpu':
        detector = FastDetector
    else:
        raise SystemExit(2)
    return wire, detector


def main():
    if len(sys.argv) != 2:
        raise SystemExit(2)
    wire, detector = isolate(sys.argv[1])
    stream = Stream()
    stream.generation = 0
    ready = threading.Event()
    workers = [
        threading.Thread(target=decode_loop, args=(stream,), daemon=True),
        threading.Thread(target=inference_loop, args=(stream, ready, None, detector), daemon=True),
    ]
    for worker in workers:
        worker.start()
    if not ready.wait(6) or stream.stats['model_unavailable']:
        raise SystemExit(4)
    wire.write(READY)
    wire.flush()
    workers.append(threading.Thread(target=output, args=(stream, wire), daemon=True))
    workers[-1].start()
    source = sys.stdin.buffer
    epoch = None
    try:
        while True:
            raw = source.read(INPUT.size)
            if not raw:
                break
            gen, sid, local, size, frame, seq, stamp, flags = INPUT.unpack(raw)
            if not size and not local:
                stream.reset('clear')
                epoch = None
                continue
            if not 0 < size <= LIMIT or not stamp or flags & ~(KEY | HEVC):
                raise ValueError('Bad worker input')
            data = source.read(size)
            if len(data) != size:
                break
            if gen != epoch:
                with stream.lock:
                    stream.reset('session')
                    stream.generation = epoch = gen
            if not all(worker.is_alive() for worker in workers):
                raise RuntimeError('Worker exited')
            stream.offer(Source(sid.hex(), frame, seq, stamp, flags, local), data)
    finally:
        stream.close()
        for worker in workers:
            worker.join(2)


if __name__ == '__main__':
    main()
