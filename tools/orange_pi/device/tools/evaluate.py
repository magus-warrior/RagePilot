"""Local, fixed-threshold comparison against held-out public annotations. No camera data."""

import argparse
import ctypes
import hashlib
import json
import os
import time
from collections import Counter, defaultdict

import numpy as np
from PIL import Image

from detect import Detector, letterbox, postprocess
from tools.road_fixtures import DATA, ROOT
from vision.rockchip import MODEL_SHA, Runtime
from vision.spec import RK_SHA
from vision.thermal import peak_temp
from vision.tracking import overlap

EVAL_SHA = '28b2a14248e0d2a577f402327322d6d47561bac46977efad02de41da9d58d18c'
CATEGORIES = {0: 1, 1: 2, 2: 3, 3: 4, 5: 6, 7: 8, 9: 10, 11: 13}
NAMES = {
    1: 'person',
    2: 'bicycle',
    3: 'car',
    4: 'motorcycle',
    6: 'bus',
    8: 'truck',
    10: 'traffic light',
    13: 'stop sign',
}
SDK = ROOT / 'baseline/sdk'


def frame(image, preview):
    if not preview:
        return image, (1, 1, 0, 0)
    w, h = image.size
    scale = min(526 / w, 330 / h)
    rw, rh = round(w * scale), round(h * scale)
    left, top = (526 - rw) // 2, (330 - rh) // 2
    canvas = Image.new('RGB', (526, 330))
    canvas.paste(image.resize((rw, rh), Image.Resampling.BILINEAR), (left, top))
    return canvas, (rw / w, rh / h, left, top)


def detector(name):
    if name == 'onnx':
        return Detector(), None
    sha = RK_SHA if name == 'int8' else MODEL_SHA
    (export,) = (SDK / 'exports').glob('*-' + sha + '.rknn')
    npu = Runtime(SDK / 'librknnrt.so', export, sha)

    def infer(img):
        size, (x, y, _, _) = letterbox(*img.size)
        inp = Image.new('RGB', (640, 640))
        inp.paste(img.resize(size, Image.Resampling.BILINEAR), (x, y))
        return postprocess(npu.infer(np.array(inp)), *img.size)

    return infer, npu


def score(case, pred, transform, stats):
    sx, sy, left, top = transform
    W, H = case['size']
    targets = []
    for item in case['annotations']:
        x, y, w, h = item['xywh']
        targets.append((item['category'], np.array([x, y, x + w, y + h]), item['crowd'], w * h < 32**2))
    matched = set()
    for category, prob, box in pred:
        if category not in CATEGORIES or prob < 0.25:
            continue
        k = CATEGORIES[category]
        visible = ((box - [left, top, left, top]) / [sx, sy, sx, sy]).clip(0, [W, H, W, H])
        quality, index = max(
            (
                (overlap(visible, b), i)
                for i, (cls, b, crowd, _) in enumerate(targets)
                if k == cls and not crowd and i not in matched
            ),
            default=(0, -1),
        )
        if quality >= 0.5:
            matched.add(index)
            stats[k]['tp'] += 1
        else:
            # Detections overlapping an ignored crowd use intersection / prediction area.
            area = max(1e-6, float(np.prod(visible[2:] - visible[:2])))
            if any(
                np.prod(np.maximum(0, np.minimum(visible[2:], b[2:]) - np.maximum(visible[:2], b[:2]))) / area
                >= 0.5
                for cls, b, crowd, _ in targets
                if crowd and cls == k
            ):
                continue
            stats[k]['fp'] += 1
    for i, (k, _, crowd, small) in enumerate(targets):
        if crowd:
            continue
        stats[k]['gt'] += 1
        stats[k]['small_gt'] += int(small)
        stats[k]['small_tp'] += int(small and i in matched)


def summary(stats):
    def ratio(a, b):
        return round(a / b, 4) if b else None

    def measure(n):
        return dict(
            n,
            precision=ratio(n['tp'], n['tp'] + n['fp']),
            recall=ratio(n['tp'], n['gt']),
            small_recall=ratio(n['small_tp'], n['small_gt']),
        )

    return {
        **{NAMES[k]: measure(counts) for k, counts in stats.items()},
        'overall': measure(sum(stats.values(), Counter())),
    }


def main(name):
    if ctypes.CDLL(None).prctl(4, 0, 0, 0, 0):
        raise RuntimeError('Cannot disable core dumps')
    os.sched_setaffinity(0, {4, 5, 6, 7})
    fixture = (DATA / 'validation.json').read_bytes()
    if hashlib.sha256(fixture).hexdigest() != EVAL_SHA:
        raise ValueError('Unknown evaluation set')
    cases = json.loads(fixture)['cases']
    infer, npu = detector(name)
    try:
        out = {}
        for preview in (True, False):
            stats = defaultdict(Counter)
            costs = []
            temps = []
            for i, case in enumerate(cases):
                file = DATA / case['file']
                if hashlib.sha256(file.read_bytes()).hexdigest() != case['sha256']:
                    raise ValueError('Changed image')
                img = Image.open(file).convert('RGB')
                if list(img.size) != case['size']:
                    raise ValueError('Size changed')
                image, transform = frame(img, preview)
                while peak_temp() >= 60:
                    time.sleep(2)
                temps.append(peak_temp())
                start = time.monotonic()
                pred = infer(image)
                elapsed = time.monotonic() - start
                costs.append(1000 * elapsed)
                score(case, pred, transform, stats)
                if name == 'onnx':
                    time.sleep(0.22)
                else:
                    time.sleep(max(0.01, 0.07 - elapsed))
                if i % 50 == 49:
                    print(name, preview, i + 1, 'peak', max(temps), flush=True)
            key = 'preview_proxy' if preview else 'original'
            out[key] = dict(
                images=len(cases),
                metrics=summary(stats),
                peak_c=max(temps),
                inference_p50_p95_ms=np.round(np.percentile(costs, [50, 95]), 3).tolist(),
            )
            print(name, key, out[key]['metrics']['overall'], flush=True)
            (DATA / (name + '.json')).write_text(json.dumps(out, indent=2, allow_nan=False))
    finally:
        if npu:
            npu.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name', choices=['onnx', 'fp', 'int8'])
    main(parser.parse_args().name)
