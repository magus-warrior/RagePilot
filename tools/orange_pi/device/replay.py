"""In-memory test fixture through MPP, RGB conversion, CPU YOLOX and tracking."""

import subprocess
import sys
import time

from PIL import Image

from detect import ROOT, Detector
from vision.tracking import Tracker

sys.path.append('/usr/lib/python3.11/site-packages')
import gi

gi.require_version('Gst', '1.0')
gi.require_version('GstVideo', '1.0')
from gi.repository import Gst, GstVideo

Gst.init(None)


def replay(detector, codec, w, h):
    hevc = codec == 'h265'
    opts = ['-x265-params', 'pools=1:frame-threads=1:log-level=error'] if hevc else []
    bits = subprocess.check_output(
        [
            'ffmpeg',
            '-nostdin',
            '-v',
            'error',
            '-loop',
            '1',
            '-framerate',
            '20',
            '-i',
            ROOT / 'fixtures/bus.jpg',
            '-vf',
            f'scale={h}:{h},pad={w}:{h}:(ow-iw)/2:0',
            '-frames:v',
            '6',
            '-pix_fmt',
            'yuv420p',
            '-c:v',
            'libx265' if hevc else 'libx264',
            '-threads',
            '2',
            '-preset',
            'ultrafast',
            '-bf',
            '0',
            *opts,
            '-f',
            'hevc' if hevc else 'h264',
            'pipe:1',
        ],
        timeout=30,
    )
    pipe = Gst.parse_launch(
        f'appsrc name=src format=time ! {codec}parse ! mppvideodec ! '
        'video/x-raw,format=NV12 ! videoconvert ! video/x-raw,format=RGB ! '
        'appsink name=sink max-buffers=2 sync=false'
    )
    src, sink = (pipe.get_by_name(n) for n in ('src', 'sink'))
    src.set_property(
        'caps', Gst.Caps.from_string(f'video/x-{codec},stream-format=byte-stream,framerate=20/1')
    )
    tracker = Tracker()
    shared = None
    try:
        pipe.set_state(Gst.State.PLAYING)
        buf = Gst.Buffer.new_wrapped(bits)
        buf.pts = 0
        if src.emit('push-buffer', buf) != Gst.FlowReturn.OK:
            raise RuntimeError('push failed')
        src.emit('end-of-stream')
        for i in range(6):
            sample = sink.emit('try-pull-sample', 4 * Gst.SECOND)
            if sample is None:
                error = pipe.get_bus().pop_filtered(Gst.MessageType.ERROR)
                raise RuntimeError(error.parse_error() if error else 'Missing output')
            info = GstVideo.VideoInfo.new_from_caps(sample.get_caps())
            buf = sample.get_buffer()
            if (info.width, info.height) != (w, h):
                raise ValueError('Unexpected visible dimensions')
            meta = GstVideo.buffer_get_video_meta(buf) or info
            rgb = buf.extract_dup(meta.offset[0], meta.stride[0] * h)
            image = Image.frombytes('RGB', (w, h), rgb, 'raw', 'RGB', meta.stride[0])
            start = time.monotonic()
            detections = detector(image)
            if buf.pts != i * 50_000_000:
                raise ValueError('Unexpected fixture timestamp')
            ids = tracker.update(buf.pts, detections)
            print(codec, i, 'pts', buf.pts, 'ms', round(1000 * (time.monotonic() - start)), ids)
            shared = ids if shared is None else {k: v for k, v in shared.items() if ids.get(k) == v}
        if not {0, 5}.issubset(shared.values()):
            raise AssertionError('Expected persistent person and bus tracks')
    finally:
        pipe.set_state(Gst.State.NULL)


if __name__ == '__main__':
    detector = Detector()
    replay(detector, 'h264', 526, 330)
    replay(detector, 'h265', 1928, 1208)
