"""Offline CPU reference. Coordinates are visible image pixels, xyxy."""

import hashlib
from pathlib import Path

import numpy as np

from vision.spec import SHA, letterbox
from vision.tracking import overlap

ROOT = Path(__file__).resolve().parent
MODEL = ROOT.parent / 'vision-handoff/models/yolox_s.onnx'


class Detector:
    def __init__(self):
        import onnxruntime as ort

        model = MODEL.read_bytes()
        if hashlib.sha256(model).hexdigest() != SHA:
            raise ValueError('Unexpected model')
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 4
        opts.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = ort.InferenceSession(model, opts, providers=['CPUExecutionProvider'])

    def __call__(self, image):
        from PIL import Image

        w, h = image.size
        (rw, rh), (x, y, _, _) = letterbox(w, h)
        padded = Image.new('RGB', (640, 640))
        padded.paste(image.resize((rw, rh), Image.Resampling.BILINEAR), (x, y))
        tensor = np.asarray(padded, dtype=np.float32).transpose(2, 0, 1)[None]
        outputs = self.session.run(None, {'images': tensor})
        return postprocess(outputs, w, h)


def postprocess(outputs, w, h):
    (rw, rh), (x, y, _, _) = letterbox(w, h)
    candidates = []
    for head, n in zip(outputs, (80, 40, 20), strict=True):
        if head.shape != (1, 85, n, n) or not np.isfinite(head).all():
            raise ValueError('Invalid output')
        if np.any(head[:, 4:] < -1e-6) or np.any(head[:, 4:] > 1 + 1e-6) or np.max(np.abs(head[:, 2:4])) > 80:
            raise ValueError('Out-of-range detector output')
        scores = np.clip(head[0, 4] * head[0, 5:].max(axis=0), 0, 1)
        for row, col in zip(*np.where(scores >= 0.1)):
            p = head[0, :, row, col]
            center = (p[:2] + [col, row]) * (640 / n)
            radius = np.exp(p[2:4].astype(float)) * (320 / n)
            corners = np.array([center - radius, center + radius])
            box = ((corners - [x, y]) * [w / rw, h / rh]).clip(0, [w, h]).flatten()
            if np.all(box[2:] > box[:2]):
                candidates.append((int(p[5:].argmax()), float(scores[row, col]), box))
    return suppress(candidates)


def suppress(candidates):
    kept = []
    for cls, score, box in sorted(candidates, key=lambda c: -c[1])[:500]:
        if all(cls != k or overlap(box, b) <= 0.45 for k, _, b in kept):
            kept.append((cls, score, box))
            if len(kept) == 64:
                break
    return kept
