"""ARM CPU-only evaluation of the converted YOLOX-S weights on the RK3588S."""

import ctypes as ct
import hashlib

import numpy as np

from detect import ROOT, letterbox, postprocess

from .decoder import Gst, GstVideo, inspect_nv12
from .spec import FP16_SHA

DIR = ROOT / 'models/yolox-s-cpu'
PARAM = '834ef19cce3567df3a46137f6e7edc7776f30e7675c0ce114b4490c33489ce22'
WEIGHTS = FP16_SHA


def check_file(path, digest):
    if path.is_symlink() or not path.is_file():
        raise ValueError('Missing model asset')
    with path.open('rb') as f:
        if hashlib.file_digest(f, 'sha256').hexdigest() != digest:
            raise ValueError('Unexpected model asset')
    return str(path)


class Color:
    """Map libyuv's NV12ToRAWMatrix and NV12ToABGRMatrix to RGB and RGBX memory."""

    def __init__(self, *, rgbx=False):
        self.channels = 4 if rgbx else 3
        self.lib = ct.CDLL('/usr/lib/libyuv.so')
        ptr, integer = ct.c_void_p, ct.c_int
        self.convert = self.lib.NV21ToARGBMatrix if rgbx else self.lib.NV21ToRGB24Matrix
        self.convert.argtypes = [ptr, integer, ptr, integer, ptr, integer, ptr, integer, integer]
        self.convert.restype = integer
        self.constants = {
            (matrix, level): ct.addressof(ct.c_byte.in_dll(self.lib, 'kYvu' + name + 'Constants'))
            for matrix, level, name in ((4, 2, 'I601'), (4, 1, 'JPEG'), (3, 2, 'H709'), (3, 1, 'F709'))
        }

    def __call__(self, sample):
        layout = inspect_nv12(sample)
        info = GstVideo.VideoInfo.new_from_caps(sample.get_caps())
        w, h = layout['size']
        if w % 2 or h % 2:
            raise ValueError('Expected even NV12 dimensions')
        color = info.colorimetry
        # Unspecified range on the original synthetic preview is treated as limited.
        key = int(color.matrix), int(color.range) or 2
        if key not in self.constants:
            raise ValueError('Unsupported color matrix or range')
        y, uv = layout['offsets']
        sy, suv = layout['strides']
        if y < 0 or uv < y + sy * (h - 1) + w or max(sy, suv) > 65536:
            raise ValueError('Invalid NV12 planes')
        buf = sample.get_buffer()
        ok, mapped = buf.map(Gst.MapFlags.READ)
        if not ok:
            raise ValueError('Cannot map NV12')
        try:
            src = np.frombuffer(mapped.data, dtype=np.uint8)
            if uv + suv * (h // 2 - 1) + w > src.size:
                raise ValueError('Short mapped plane')
            rgb = np.empty((h, w, self.channels), dtype=np.uint8)
            ret = self.convert(
                src.ctypes.data + y,
                sy,
                src.ctypes.data + uv,
                suv,
                rgb.ctypes.data,
                w * self.channels,
                self.constants[key],
                w,
                h,
            )
            if ret:
                raise ValueError('Invalid color conversion')
            return rgb
        finally:
            buf.unmap(mapped)


class FastDetector:
    def __init__(self):
        import ncnn

        if ncnn.__version__ != '1.0.20261020':
            raise ValueError('Unverified ncnn runtime')
        self.color = Color()
        self.ncnn = ncnn
        self.net = ncnn.Net()
        opt = self.net.opt
        opt.num_threads = 4
        opt.use_vulkan_compute = False
        opt.use_fp16_storage = True
        opt.use_fp16_arithmetic = True
        param = check_file(DIR / 'model.ncnn.param', PARAM)
        weights = check_file(DIR / 'model.ncnn.bin', WEIGHTS)
        if self.net.load_param(param) or self.net.load_model(weights):
            raise ValueError('Unable to load CPU model')
        if self.net.input_names() != ['in0'] or self.net.output_names() != ['out0', 'out1', 'out2']:
            raise ValueError('Unexpected graph')

    def __call__(self, rgb):
        ncnn = self.ncnn
        h, w, c = rgb.shape
        if c != 3 or not rgb.flags.c_contiguous or rgb.dtype != np.uint8:
            raise ValueError('Expected contiguous uint8 RGB')
        (rw, rh), (left, top, right, bottom) = letterbox(w, h)
        mat = ncnn.Mat.from_pixels_resize(rgb, ncnn.Mat.PixelType.PIXEL_RGB, w, h, rw, rh)
        padded = ncnn.Mat()
        ncnn.copy_make_border(
            mat, padded, top, bottom, left, right, ncnn.BorderType.BORDER_CONSTANT, 0.0, self.net.opt
        )
        outputs = []
        with self.net.create_extractor() as ex:
            if ex.input('in0', padded):
                raise ValueError('Rejected input')
            for name in self.net.output_names():
                status, head = ex.extract(name)
                if status:
                    raise ValueError('CPU inference failed')
                outputs.append(np.array(head, copy=True)[None])
        return postprocess(outputs, w, h)
