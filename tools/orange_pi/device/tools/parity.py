"""Evaluate FP16 vs ONNX on identical RGB pixels from only the pinned public fixture."""

import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detect import Detector, letterbox
from vision.fast import FastDetector
from vision.tracking import overlap


def compare(reference, candidate):
    refs = [(k, s, b) for k, s, b in reference if s >= 0.25]
    remaining = [(k, s, b) for k, s, b in candidate if s >= 0.25]
    matched = []
    for k, s, b in refs:
        iou, index = max(
            ((float(overlap(b, box)), i) for i, (cls, _, box) in enumerate(remaining) if k == cls),
            default=(0, None),
        )
        if iou >= 0.5:
            _, score, box = remaining.pop(index)
            matched.append(
                dict(
                    cls=k,
                    iou=round(iou, 5),
                    score_delta=round(abs(s - score), 5),
                    box_delta_px=round(float(np.max(np.abs(b - box))), 3),
                )
            )
    return dict(reference=len(refs), extra=len(remaining), missing=len(refs) - len(matched), matched=matched)


def main():
    os.sched_setaffinity(0, {4, 5, 6, 7})
    img = Image.open(ROOT / 'fixtures/bus.jpg').convert('RGB')
    out = ROOT / 'baseline/golden'
    out.mkdir(mode=0o700, exist_ok=True)
    ref = Detector()
    fast = FastDetector()
    cases = {'bus': img}
    for w, h in ((526, 330), (1928, 1208)):
        for shift in (-24, 0, 24):
            canvas = Image.new('RGB', (w, h))
            canvas.paste(img.resize((h, h)), ((w - h) // 2 + shift, 0))
            cases[f'{w}_{shift}'] = canvas
    summary = {}
    for name, scene in cases.items():
        rgb = np.array(scene)
        refs = ref(scene)
        actual = fast(rgb)
        result = compare(refs, actual)
        print(
            name,
            'reference',
            result['reference'],
            'extra',
            result['extra'],
            'missing',
            result['missing'],
            'min IoU',
            min((m['iou'] for m in result['matched']), default=0),
            flush=True,
        )
        if name == 'bus':
            resized, (x, y, r, b) = letterbox(*scene.size)
            padded = Image.new('RGB', (640, 640))
            padded.paste(scene.resize(resized, Image.Resampling.BILINEAR), (x, y))
            padded.save(out / 'bus-input.png')
            tensor = np.array(padded, dtype=np.float32).transpose(2, 0, 1)[None]
            heads = ref.session.run(None, {'images': tensor})
            np.savez_compressed(
                out / 'bus-outputs.npz', **dict(zip([v.name for v in ref.session.get_outputs()], heads))
            )
            annotated = scene.copy()
            draw = ImageDraw.Draw(annotated)
            for k, s, box in refs:
                if s >= 0.25:
                    draw.rectangle(tuple(box), outline='#75ebba', width=2)
                    draw.text(
                        tuple(box[:2]), f'{k} {s:.3f}', fill='white', stroke_width=2, stroke_fill='black'
                    )
            annotated.save(out / 'bus-reference.png')
            if result['missing'] or result['extra'] or min(m['iou'] for m in result['matched']) < 0.9:
                raise ValueError('Golden bus mismatch')
        summary[name] = dict(
            rgb_sha=hashlib.sha256(rgb.tobytes()).hexdigest(),
            comparison=result,
            reference=[(k, s, b.tolist()) for k, s, b in refs],
            fp16=[(k, s, b.tolist()) for k, s, b in actual],
        )
    (out / 'boxes.json').write_text(json.dumps(summary, allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
