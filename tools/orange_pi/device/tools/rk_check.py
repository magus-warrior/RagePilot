"""Hardware-only RK3588 qualification, independent from the paired bridge."""

import argparse
import ctypes
import hashlib
import json
import os
import statistics
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detect import letterbox, postprocess
from tools.parity import compare
from vision.rockchip import MODEL_SHA, Runtime
from vision.thermal import peak_temp

SDK = ROOT / 'baseline/sdk'
GOLDEN = ROOT / 'baseline/golden'
POWER = Path('/sys/devices/platform/fdab0000.npu/power/runtime_active_time')


def interrupts():
    lines = Path('/proc/interrupts').read_text().splitlines()
    return [sum(map(int, line.split()[1:9])) for line in lines if 'fdab0000.npu' in line]


def scenes():
    references = json.loads((GOLDEN / 'boxes.json').read_text())
    source = Image.open(ROOT / 'fixtures/bus.jpg').convert('RGB')
    for name, expected in references.items():
        if name == 'bus':
            image = source
        else:
            width, shift = map(int, name.split('_'))
            height = {526: 330, 1928: 1208}[width]
            image = Image.new('RGB', (width, height))
            image.paste(source.resize((height, height)), ((width - height) // 2 + shift, 0))
        if hashlib.sha256(image.tobytes()).hexdigest() != expected['rgb_sha']:
            raise ValueError('Fixture drift')
        size, (left, top, _, _) = letterbox(*image.size)
        tensor = Image.new('RGB', (640, 640))
        tensor.paste(image.resize(size, Image.Resampling.BILINEAR), (left, top))
        yield name, np.array(tensor), image.size, [(k, q, np.array(b)) for k, q, b in expected['reference']]


def check(sha, cores, profile):
    if ctypes.CDLL(None).prctl(4, 0, 0, 0, 0):
        raise RuntimeError('Cannot suppress dumps')
    os.sched_setaffinity(0, {4, 5, 6, 7})
    before = interrupts()
    active = int(POWER.read_text())
    (model,) = (SDK / 'exports').glob('*-' + sha + '.rknn')
    npu = Runtime(SDK / 'librknnrt.so', model, sha, profile=profile, cores=cores)
    stats = dict(versions=npu.versions, mask=cores, sha256=sha, metadata=npu.meta, scenes={})
    try:
        with np.load(GOLDEN / 'bus-outputs.npz') as data:
            reference = [data[key] for key in data.files]
        for name, tensor, shape, targets in scenes():
            outputs = npu.infer(tensor)
            if name == 'bus':
                stats['heads'] = []
                for target, actual in zip(reference, outputs, strict=True):
                    if target.shape != actual.shape or not np.isfinite(actual).all():
                        raise ValueError('Bad output')
                    err = np.abs(target - actual)
                    stats['heads'].append(
                        dict(max=float(err.max()), mean=float(err.mean()), score_mae=float(err[:, 4:].mean()))
                    )
            detections = postprocess(outputs, *shape)
            stats['scenes'][name] = compare(targets, detections)
        if profile:
            report = npu.report()
            stats['npu_profile_rows'] = sum(' NPU ' in x for x in report.splitlines())
            if not stats['npu_profile_rows']:
                raise AssertionError('Hardware profiling missing')
        else:
            times = []
            device = []
            start = time.process_time_ns()
            for i in range(30):
                if peak_temp() >= 69:
                    raise RuntimeError('Temperature guard')
                t = time.monotonic_ns()
                npu.infer(tensor)
                times.append((time.monotonic_ns() - t) / 1e6)
                device.append(npu.run_us / 1000)
                time.sleep(max(0, 0.05 - times[-1] / 1000))
            stats['cpu_ms_per_infer'] = (time.process_time_ns() - start) / 30e6
            stats['input_to_output_p50_p95_p99_ms'] = np.round(np.percentile(times, [50, 95, 99]), 3).tolist()
            stats['device_p50_ms'] = round(statistics.median(device), 3)
    finally:
        npu.close()
    stats['active_ms'] = int(POWER.read_text()) - active
    stats['interrupts'] = [a - b for a, b in zip(interrupts(), before, strict=True)]
    if not stats['active_ms'] or not any(stats['interrupts']):
        raise ValueError('No device activity')
    comparisons = list(stats['scenes'].values())
    stats['summary'] = dict(
        reference=sum(s['reference'] for s in comparisons),
        matched=sum(len(s['matched']) for s in comparisons),
        extra=sum(s['extra'] for s in comparisons),
        min_iou=min((b['iou'] for s in comparisons for b in s['matched']), default=0),
        max_score_delta=max((b['score_delta'] for s in comparisons for b in s['matched']), default=0),
    )
    path = SDK / f'parity-{sha[:12]}-{cores}-{"profile" if profile else "speed"}.json'
    path.write_text(json.dumps(stats, allow_nan=False, indent=2))
    print(json.dumps({k: v for k, v in stats.items() if k not in ['scenes', 'metadata', 'heads']}))
    print('Tensor metadata and errors in', path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sha', default=MODEL_SHA)
    parser.add_argument('--cores', type=int, choices=[1, 3, 7], default=1)
    parser.add_argument('--profile', action='store_true')
    args = parser.parse_args()
    if len(args.sha) != 64 or any(c not in '0123456789abcdef' for c in args.sha):
        parser.error('Invalid sha256')
    check(args.sha, args.cores, args.profile)
