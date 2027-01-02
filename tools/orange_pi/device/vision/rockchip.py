"""Synchronous RK3588 RKNN 2.5 C API adapter. Local prototype only."""

import ctypes as c
import platform
from pathlib import Path

import numpy as np

from .fast import Color, check_file
from .spec import RK_REVISION, RK_SHA, letterbox

LIB_SHA = '4b6cc575bedf8952b13db4b1190fa3b3d2ac213f00be774ff6ccd19d651970c0'
MODEL_SHA = '3eb7e8bcc1b63c781845fbc7d51dbcc3beb34797909a0b40c971325bc1b67225'
U32, U8, I32, Handle, Pointer = c.c_uint32, c.c_uint8, c.c_int32, c.c_uint64, c.c_void_p


class Tensor(c.Structure):
    _fields_ = [
        ('index', U32),
        ('rank', U32),
        ('dims', U32 * 16),
        ('name', c.c_char * 256),
        ('elements', U32),
        ('size', U32),
        ('fmt', I32),
        ('type', I32),
        ('quant', I32),
        ('fl', c.c_int8),
        ('zero', I32),
        ('scale', c.c_float),
        ('stride', U32),
        ('padded_size', U32),
        ('passthrough', U8),
        ('h_stride', U32),
    ]

    def metadata(self):
        if not 0 < self.rank <= 16:
            raise ValueError('Invalid rank')
        return dict(
            index=self.index,
            name=self.name.decode(),
            shape=list(self.dims[: self.rank]),
            format=self.fmt,
            dtype=self.type,
            quant=self.quant,
            zero=self.zero,
            scale=self.scale,
            elements=self.elements,
            bytes=self.size,
            width_stride=self.stride,
            padded_bytes=self.padded_size,
        )


class Input(c.Structure):
    _fields_ = [
        ('index', U32),
        ('buf', Pointer),
        ('size', U32),
        ('passthrough', U8),
        ('type', I32),
        ('fmt', I32),
    ]


class Output(c.Structure):
    _fields_ = [('as_float', U8), ('prealloc', U8), ('index', U32), ('buf', Pointer), ('size', U32)]


class Run(c.Structure):
    _fields_ = [('frame', Handle), ('async_mode', I32), ('timeout', I32), ('fence', I32)]


class Version(c.Structure):
    _fields_ = [('api', c.c_char * 256), ('driver', c.c_char * 256)]


class Perf(c.Structure):
    _fields_ = [('text', Pointer), ('length', Handle)]


def api(path):
    if platform.machine() != 'aarch64' or [c.sizeof(t) for t in (Tensor, Input, Output, Run, Version)] != [
        376,
        32,
        24,
        24,
        512,
    ]:
        raise RuntimeError('Unsupported ABI')
    lib = c.CDLL(check_file(path, LIB_SHA), mode=c.RTLD_LOCAL)
    sig = {
        'rknn_init': [c.POINTER(Handle), Pointer, U32, U32, Pointer],
        'rknn_query': [Handle, I32, Pointer, U32],
        'rknn_set_core_mask': [Handle, I32],
        'rknn_inputs_set': [Handle, U32, c.POINTER(Input)],
        'rknn_run': [Handle, c.POINTER(Run)],
        'rknn_outputs_get': [Handle, U32, c.POINTER(Output), c.POINTER(Handle)],
        'rknn_outputs_release': [Handle, U32, c.POINTER(Output)],
        'rknn_destroy': [Handle],
    }
    for name, args in sig.items():
        f = getattr(lib, name)
        f.argtypes = args
        f.restype = I32
    return lib


def call(fn, *args):
    status = fn(*args)
    if status != 0:
        raise RuntimeError(f'{fn.__name__} status {status}')


class Runtime:
    def __init__(self, library, model, sha=MODEL_SHA, *, profile=False, cores=1):
        self.lib = api(library)
        self.ctx = Handle()
        self.allocated = False
        self.profile = profile
        if not 1024**2 < model.stat().st_size < 128 * 1024**2 or cores not in (1, 3, 7):
            raise ValueError('Invalid configuration')
        # Pass checked bytes into the synchronous API. Never enable previous-frame output.
        blob = Path(check_file(model, sha)).read_bytes()
        call(self.lib.rknn_init, c.byref(self.ctx), blob, len(blob), 8 if profile else 0, None)
        self.allocated = True
        try:
            version = self.query(5, Version())
            self.versions = dict(runtime=version.api.decode(), driver=version.driver.decode())
            if not version.api.startswith(b'2.5.0') or version.driver != b'0.9.2':
                raise RuntimeError('Unqualified RKNN build: ' + str(self.versions))
            call(self.lib.rknn_set_core_mask, self.ctx, cores)
            if list(self.query(0, (U32 * 2)())) != [1, 3]:
                raise ValueError('Unexpected number of tensors')
            self.meta = [self.query(1, Tensor()).metadata()] + [
                self.query(2, Tensor(index=i)).metadata() for i in range(3)
            ]
            self.validate(sha)
        except BaseException:
            self.close()
            raise

    def validate(self, sha):
        if sha not in (MODEL_SHA, RK_SHA):
            raise ValueError('Unqualified graph')
        datatype = 1 if sha == MODEL_SHA else 2
        nbytes = 2 if datatype == 1 else 1
        for idx, t in enumerate(self.meta):
            n = 80 >> (idx - 1) if idx else 0
            dims = [1, 85, n, n] if idx else [1, 640, 640, 3]
            if (
                t['shape'] != dims
                or t['format'] != int(not idx)
                or t['index'] != max(idx - 1, 0)
                or t['dtype'] != datatype
                or t['quant'] != 2
                or t['elements'] != int(np.prod(dims))
                or t['bytes'] != nbytes * t['elements']
                or t['padded_bytes'] < t['bytes']
                or not 0 < t['scale'] <= 1
                or not -128 <= t['zero'] <= 127
            ):
                raise ValueError('Unexpected RKNN tensor')
        if self.meta[0]['scale'] != 1 or self.meta[0]['zero'] != (-128 if datatype == 2 else 0):
            raise ValueError('Unexpected input scaling')

    def query(self, cmd, output):
        call(self.lib.rknn_query, self.ctx, cmd, c.byref(output), c.sizeof(output))
        return output

    def infer(self, tensor, *, quantized=False):
        if (
            not self.allocated
            or tensor.dtype != np.uint8
            or tensor.shape != (640, 640, 3)
            or not tensor.flags.c_contiguous
        ):
            raise ValueError('Expected NHWC RGB u8')
        if quantized and self.meta[0]['dtype'] != 2:
            raise ValueError('Raw path only supports the pinned INT8 model')
        # UINT8 NHWC is converted to the graph input type by the SDK.
        # For raw INT8, leave dequantization to sparse_detections.
        item = Input(0, tensor.ctypes.data, tensor.nbytes, 0, 3, 1)
        heads = [np.empty((1, 85, n, n), np.int8 if quantized else np.float32) for n in (80, 40, 20)]
        outputs = (Output * 3)()
        for i, (info, head) in enumerate(zip(self.meta[1:], heads, strict=True)):
            if info['shape'] != list(head.shape) or info['format'] != 0 or info['elements'] != head.size:
                raise ValueError('Unexpected output shape')
            outputs[i] = Output(int(not quantized), 1, i, head.ctypes.data, head.nbytes)
        call(self.lib.rknn_inputs_set, self.ctx, 1, c.byref(item))
        run = Run(0, 0, 500, -1)
        stamp = Handle()
        call(self.lib.rknn_run, self.ctx, c.byref(run))
        call(self.lib.rknn_outputs_get, self.ctx, 3, outputs, c.byref(stamp))
        try:
            if run.frame != stamp.value or any(
                out.size != head.nbytes or out.buf != head.ctypes.data
                for out, head in zip(outputs, heads, strict=True)
            ):
                raise ValueError('Mismatched or truncated RKNN frame')
            self.last_frame = stamp.value
            self.run_us = self.query(4, c.c_int64()).value
        finally:
            call(self.lib.rknn_outputs_release, self.ctx, 3, outputs)
        if not quantized and self.meta[0]['dtype'] == 2:
            for head, attr in zip(heads, self.meta[1:], strict=True):
                # UINT8 input is quantized by the SDK. After one dequantization
                # the nearest representable probability can be half a bin above 1.
                probs = head[:, 4:]
                half_bin = attr['scale'] / 2 + 1e-6
                if probs.min() < -half_bin or probs.max() > 1 + half_bin:
                    raise ValueError('Invalid quantized probability')
                np.clip(probs, 0, 1, out=probs)
        return heads

    def report(self):
        if not self.profile:
            raise ValueError('Profiling disabled')
        info = self.query(3, Perf())
        if not info.text or not 0 < info.length < 2**20:
            raise ValueError('Invalid profile')
        return c.string_at(info.text, info.length).decode(errors='replace')

    def close(self):
        if self.allocated:
            self.allocated = False
            call(self.lib.rknn_destroy, self.ctx)


class NPUDetector:
    """Explicit, offline, single-core prototype. Never fall back silently."""

    revision = RK_REVISION
    accelerated = True

    def __init__(self):
        from PIL import Image

        self.image = Image
        self.color = Color(rgbx=True)
        self.runtime = Runtime(Path('/app/rk/librknnrt.so'), Path('/app/rk/graph.rknn'), RK_SHA)
        self.runtime.infer(np.zeros((640, 640, 3), np.uint8), quantized=True)

    def prepare(self, rgb):
        h, w, _ = rgb.shape
        size, (x, y, _, _) = letterbox(w, h)
        input = self.image.new('RGB', (640, 640))
        # RGBX lets Pillow directly read the colored buffer. The fourth byte
        # is discarded before the model sees its three-channel RGB tensor.
        source = (
            self.image.frombuffer('RGBX', (w, h), rgb, 'raw', 'RGBX', 0, 1)
            if rgb.shape[2] == 4
            else self.image.fromarray(rgb)
        )
        input.paste(source.resize(size, self.image.Resampling.BILINEAR), (x, y))
        return np.asarray(input)

    def infer(self, tensor, w, h):
        heads = self.runtime.infer(tensor, quantized=True)
        self.device_us = self.runtime.run_us
        return sparse_detections(heads, self.runtime.meta[1:], w, h)

    def __call__(self, rgb):
        return self.infer(self.prepare(rgb), rgb.shape[1], rgb.shape[0])

    def close(self):
        self.runtime.close()


def sparse_detections(heads, attrs, w, h):
    """Reject rows below the objectness cutoff before dequantizing 80 class scores."""
    from detect import suppress

    (rw, rh), (x, y, _, _) = letterbox(w, h)
    candidates = []
    for head, attr, n in zip(heads, attrs, (80, 40, 20), strict=True):
        if head.shape != (1, 85, n, n) or head.dtype != np.int8:
            raise ValueError('Unexpected INT8 output')
        scale = np.float32(attr['scale'])
        zero = attr['zero']
        if not 0 < scale <= 1 or not -128 <= zero <= 127:
            raise ValueError('Unknown calibration')
        conf = head[0, 4:]
        if int(conf.min()) < zero or (int(conf.max()) - zero) * float(scale) > 1 + float(scale) * 0.5 + 1e-6:
            raise ValueError('Invalid quantized probability')
        # Each class probability is <= 1, so a rejected cell cannot reach the score cutoff.
        rows, cols = np.where((head[0, 4].astype(np.float32) - zero) * scale >= 0.1)
        if not len(rows):
            continue
        cells = (head[0, :, rows, cols].astype(np.float32) - zero) * scale
        if np.max(np.abs(cells[:, 2:4])) > 80:
            raise ValueError('Invalid box extent')
        np.clip(cells[:, 4:], 0, 1, out=cells[:, 4:])
        scores = cells[:, 4] * cells[:, 5:].max(axis=1)
        keep = scores >= 0.1
        valid = cells[keep]
        if not len(valid):
            continue
        centers = (valid[:, :2] + np.column_stack((cols[keep], rows[keep]))) * (640 / n)
        radius = np.exp(valid[:, 2:4].astype(float)) * (320 / n)
        corners = np.column_stack((centers - radius, centers + radius))
        boxes = ((corners - [x, y, x, y]) * [w / rw, h / rh, w / rw, h / rh]).clip(0, [w, h, w, h])
        for cls, score, box in zip(valid[:, 5:].argmax(axis=1), scores[keep], boxes, strict=True):
            if box[2] > box[0] and box[3] > box[1]:
                candidates.append((int(cls), float(score), box))
    return suppress(candidates)
