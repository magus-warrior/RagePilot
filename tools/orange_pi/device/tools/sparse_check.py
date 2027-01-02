"""Compare the native INT8 path and SDK float output on exactly the same pixels."""

import ctypes
import hashlib
import json
import os
import time

import numpy as np
from PIL import Image

from detect import letterbox, postprocess
from tools.evaluate import DATA, EVAL_SHA, SDK, frame
from tools.rk_check import scenes
from vision.rockchip import Runtime, sparse_detections
from vision.spec import RK_SHA
from vision.thermal import peak_temp


def cases():
    for _, tensor, size, _ in scenes():
        yield tensor, size
    data = (DATA / 'validation.json').read_bytes()
    if hashlib.sha256(data).hexdigest() != EVAL_SHA:
        raise ValueError('Unexpected fixture set')
    for case in json.loads(data)['cases']:
        path = DATA / case['file']
        if hashlib.sha256(path.read_bytes()).hexdigest() != case['sha256']:
            raise ValueError('Changed image')
        for preview in (True, False):
            image, _ = frame(Image.open(path).convert('RGB'), preview)
            dims, (x, y, _, _) = letterbox(*image.size)
            canvas = Image.new('RGB', (640, 640))
            canvas.paste(image.resize(dims, Image.Resampling.BILINEAR), (x, y))
            yield np.array(canvas), image.size


def compare():
    if ctypes.CDLL(None).prctl(4, 0, 0, 0, 0):
        raise RuntimeError('Cannot disable core dumps')
    os.sched_setaffinity(0, {4, 5, 6, 7})
    npu = Runtime(SDK / 'librknnrt.so', SDK / 'exports' / ('int8-' + RK_SHA + '.rknn'), RK_SHA)
    aggregate = [[], []]
    run = [[], []]
    count = 0
    delta = np.zeros(2, float)
    try:
        for i, (pixels, size) in enumerate(cases()):
            if peak_temp() >= 69:
                raise RuntimeError('Thermal guard')
            det = {}
            for raw in (bool(i % 2), not i % 2):
                tick = time.monotonic_ns()
                heads = npu.infer(pixels, quantized=raw)
                elapsed = (time.monotonic_ns() - tick) / 1e6
                det[raw] = sparse_detections(heads, npu.meta[1:], *size) if raw else postprocess(heads, *size)
                cost = (time.monotonic_ns() - tick) / 1e6
                aggregate[raw].append(cost)
                run[raw].append(elapsed)
                if i < 2:
                    print(i, raw, len(det[raw]), round(cost, 2), flush=True)
            if len(det[True]) != len(det[False]):
                raise ValueError(f'Detection count changed at {i}')
            for a, b in zip(det[False], det[True], strict=True):
                if a[0] != b[0]:
                    raise ValueError('Unexpected class')
                delta = np.maximum(delta, [abs(a[1] - b[1]), max(abs(a[2] - b[2]))])
                count += 1
            if i % 50 == 0:
                print('tested', i + 1, count, delta.tolist(), flush=True)
    finally:
        npu.close()
    print('cases', len(run[0]), 'boxes', count, 'max score/box deltas', delta.tolist())
    for i in [0, 1]:
        print(
            'raw',
            i,
            'p50/p95 ms',
            np.percentile(aggregate[i], [50, 95]),
            'runtime',
            np.percentile(run[i], [50, 95]),
        )
    if delta[0] > 1e-5 or delta[1] > 0.01:
        raise ValueError('Raw INT8 equivalence failed')


if __name__ == '__main__':
    compare()
