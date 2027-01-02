"""A single long-lived MPP decoder per uninterrupted Annex B stream."""

import re
import sys
import threading
import time

from .mailbox import Decoded
from .transport import KEY

sys.path.append(f'/usr/lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages')
import gi

gi.require_version('Gst', '1.0')
gi.require_version('GstVideo', '1.0')
from gi.repository import Gst, GstVideo

Gst.init(None)

CODES = re.compile(b'\x00\x00\x01(.)', re.S)


def random_access(data, codec):
    """Start only at complete IDR/IRAP access units, never at an arbitrary intra flag."""
    headers = set()
    avc = codec == 'h264'
    required = {7, 8} if avc else {32, 33, 34}
    for match in CODES.finditer(data):
        first = match[1][0]
        kind = first & 31 if avc else (first >> 1) & 63
        if (avc and 1 <= kind <= 5) or (not avc and kind <= 31):
            return required <= headers and (kind == 5 if avc else 16 <= kind <= 21)
        headers.add(kind)
    return False


def inspect_nv12(sample):
    buf = sample.get_buffer()
    if buf.has_flags(Gst.BufferFlags.CORRUPTED) or buf.get_meta(GstVideo.video_crop_meta_api_get_type()):
        raise ValueError('Unexpected crop or corrupt output')
    caps = sample.get_caps()
    info = GstVideo.VideoInfo.new_from_caps(caps)
    if info.finfo.name != 'NV12' or not 0 < info.width <= 1928 or not 0 < info.height <= 1208:
        raise ValueError('Unsupported visible format')
    meta = GstVideo.buffer_get_video_meta(buf) or info
    for k, rows in ((0, info.height), (1, (info.height + 1) // 2)):
        if (
            meta.stride[k] < info.width
            or meta.offset[k] + (rows - 1) * meta.stride[k] + info.width > buf.get_size()
        ):
            raise ValueError('Invalid plane bounds')
    return dict(
        size=[info.width, info.height],
        strides=list(meta.stride[:2]),
        offsets=list(meta.offset[:2]),
        format=info.finfo.name,
        color=info.colorimetry.to_string(),
        signaled_color=caps.get_structure(0).get_string('colorimetry'),
    )


def rgb_image(sample):
    from PIL import Image

    size = inspect_nv12(sample)['size']
    rgb = GstVideo.video_convert_sample(sample, Gst.Caps.from_string('video/x-raw,format=RGB'), Gst.SECOND)
    if not rgb:
        raise ValueError('Color conversion failed')
    info = GstVideo.VideoInfo.new_from_caps(rgb.get_caps())
    if [info.width, info.height] != size or info.finfo.name != 'RGB':
        raise ValueError('Unexpected conversion layout')
    buf = rgb.get_buffer()
    layout = GstVideo.buffer_get_video_meta(buf) or info
    stride, offset = layout.stride[0], layout.offset[0]
    if stride < info.width * 3 or offset + stride * info.height > buf.get_size():
        raise ValueError('Invalid RGB stride')
    return Image.frombytes(
        'RGB', tuple(size), buf.extract_dup(offset, stride * info.height), 'raw', 'RGB', stride
    )


class Decoder:
    def __init__(self, stream, epoch, codec, observe=None):
        self.stream, self.epoch, self.codec = stream, epoch, codec
        self.observe = observe
        self.pending = {}
        self.pending_lock = threading.Lock()
        self.pts = 0
        self.last_output = -1
        self.format = None
        self.pipeline = Gst.parse_launch(
            f'appsrc name=source format=time is-live=true max-buffers=6 block=false ! {codec}parse ! '
            'mppvideodec name=mpp ignore-error=false ! video/x-raw,format=NV12 ! '
            'appsink name=sink sync=false '
            'emit-signals=true max-buffers=2 drop=false enable-last-sample=false'
        )
        self.source = self.pipeline.get_by_name('source')
        self.source.set_property(
            'caps',
            Gst.Caps.from_string(f'video/x-{codec},stream-format=byte-stream,alignment=au,framerate=20/1'),
        )
        self.callback = self.pipeline.get_by_name('sink').connect('new-sample', self.output)
        if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            self.close()
            raise RuntimeError('Cannot start MPP')

    def push(self, packet):
        if self.pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR):
            raise RuntimeError('MPP bus error')
        if not CODES.match(packet.data) and not packet.data.startswith(b'\0\0\0\1'):
            raise ValueError('Expected Annex B')
        buf = Gst.Buffer.new_wrapped(packet.data)
        # Use an exact, unique token PTS. Preserve the two original clocks separately.
        buf.pts = self.pts
        buf.duration = 50_000_000
        with self.pending_lock:
            if len(self.pending) >= 12:
                raise TimeoutError('Decoder failed to return frames')
            self.pending[self.pts] = packet.source
        self.pts += buf.duration
        if self.source.emit('push-buffer', buf) != Gst.FlowReturn.OK:
            raise RuntimeError('MPP input failed')

    def output(self, sink):
        try:
            sample = sink.emit('pull-sample')
            buf = sample.get_buffer()
            with self.pending_lock:
                meta = self.pending.pop(buf.pts)
                if buf.pts <= self.last_output or self.pending and min(self.pending) < buf.pts:
                    raise ValueError('Unexpected frame order')
                self.last_output = buf.pts
            layout = inspect_nv12(sample)
            if self.format and layout != self.format:
                raise ValueError('Visible image changed')
            self.format = layout
            # Hold a reference to only the newest NV12 sample. The inference
            # worker does color conversion only when it can use the result.
            frame = Decoded(self.epoch, meta, sample, time.monotonic_ns())
            self.stream.publish_frame(frame)
            if self.observe:
                self.observe(frame, self.format)
            return Gst.FlowReturn.OK
        except Exception:
            self.stream.reset('output_error', self.epoch)
            return Gst.FlowReturn.ERROR

    def close(self):
        self.pipeline.get_by_name('sink').disconnect(self.callback)
        self.pipeline.set_state(Gst.State.NULL)


def decode_loop(stream, observe=None):
    decoder = None
    try:
        while not stream.closed:
            packet = stream.get_packet()
            if decoder and decoder.epoch != stream.epoch:
                decoder.close()
                decoder = None
            if not packet or packet.epoch != stream.epoch:
                continue
            try:
                if decoder is None:
                    if not packet.source.flags & KEY or not random_access(packet.data, packet.source.codec):
                        stream.reset('invalid_key', packet.epoch)
                        continue
                    decoder = Decoder(stream, packet.epoch, packet.source.codec, observe)
                decoder.push(packet)
            except Exception:
                stream.reset('decoder_error', packet.epoch)
    finally:
        if decoder:
            decoder.close()
