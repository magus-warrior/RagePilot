"""Frame-accurate, offline analysis in the isolated worker. Only fd 0 can supply media."""

import io
import json
import os
import struct
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, nullcontext

from .child import isolate
from .decoder import Gst, inspect_nv12
from .thermal import Budget
from .tracking import Tracker

CLASSES = {
    0: 'Person',
    1: 'Bicycle',
    2: 'Car',
    3: 'Motorcycle',
    5: 'Bus',
    7: 'Truck',
    9: 'Traffic light',
    11: 'Stop sign',
}
PREFIX = struct.Struct('!II')


def samples(codec, start, count):
    if codec not in ('h264', 'h265') or not 0 <= start <= 72000 or not 1 <= count <= 1200:
        raise ValueError('Invalid recording limits')
    # Read an explicitly selected local elementary stream. Process presented images
    # in order, no leaky queue and no dependence on missing container timestamps.
    pipeline = Gst.parse_launch(
        f'fdsrc fd=0 blocksize=131072 ! {codec}parse ! mppvideodec ignore-error=false ! '
        'video/x-raw,format=NV12 ! appsink name=sink sync=false max-buffers=2 drop=false enable-last-sample=false'
    )
    sink = pipeline.get_by_name('sink')
    bus = pipeline.get_bus()
    try:
        if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError('Could not open recording')
        visible = None
        for i in range(start + count):
            value = sink.emit('try-pull-sample', 3 * Gst.SECOND)
            if bus.pop_filtered(Gst.MessageType.ERROR):
                raise RuntimeError('Invalid bitstream for MPP')
            if value is None:
                if sink.get_property('eos'):
                    break
                raise TimeoutError('MPP failed to decode the next frame')
            layout = inspect_nv12(value)
            if visible and layout != visible:
                raise ValueError('Recording changed format')
            visible = layout
            if i >= start:
                yield i, value
    finally:
        pipeline.set_state(Gst.State.NULL)


def draw(image, data):
    from PIL import ImageDraw, ImageFont

    font = ImageFont.load_default(size=17)
    drawer = ImageDraw.Draw(image)
    w, h = image.size
    for ident, cls, _, left, top, right, bottom in data['objects']:
        rect = [round(left * w), round(top * h), round(right * w), round(bottom * h)]
        color = '#75ebba' if cls in (2, 5, 7) else '#ffce7a'
        drawer.rectangle(rect, outline=color, width=2)
        text = f'{CLASSES[cls]} {ident}'
        width = round(drawer.textlength(text, font=font)) + 10
        x = min(w - width, rect[0])
        y = max(0, rect[1] - 24)
        drawer.rectangle((x, y, x + width, y + 24), fill=color)
        drawer.text((x + 5, y + 2), text, font=font, fill='#071d21')
    drawer.rectangle((0, 0, 300, 32), fill='#0b171e')
    drawer.text((9, 5), f'Apex Vision   /   Replay   ·   {data["frame"] + 1}', font=font, fill='#eefafa')


def inputs(detector, stream, accelerated):
    """Hold one upcoming frame. Keep the native inference context on its owning thread."""
    budget = Budget(accelerated=accelerated)

    def prepare(index, sample):
        delay = budget.interval()
        if delay is None:
            raise RuntimeError('Thermal guard paused offline analysis')
        time.sleep(max(0, budget.last + delay - time.monotonic()))
        budget.last = time.monotonic()
        rgb = detector.color(sample)
        return index, rgb, detector.prepare(rgb) if accelerated else None

    if not accelerated:
        for index, sample in stream:
            yield prepare(index, sample)
        return
    with ThreadPoolExecutor(1, thread_name_prefix='replay-input') as pool:
        pending = None
        for index, sample in stream:
            item = pending.result() if pending else None
            pending = pool.submit(prepare, index, sample)
            if item is not None:
                yield item
        if pending:
            yield pending.result()


def emit(wire, rgb, data, burn):
    from PIL import Image

    w, h = data['size']
    image = (
        Image.frombuffer('RGBX', (w, h), rgb, 'raw', 'RGBX', 0, 1)
        if rgb.shape[2] == 4
        else Image.fromarray(rgb)
    )
    image.thumbnail((1280, 900), Image.Resampling.BILINEAR)
    if image.mode != 'RGB':
        image = image.convert('RGB')
    data['preview'] = list(image.size)
    if burn:
        draw(image, data)
    out = io.BytesIO()
    image.save(out, format='JPEG', quality=86, subsampling=2)
    document = json.dumps(data, allow_nan=False, separators=(',', ':')).encode()
    jpeg = out.getbuffer()
    wire.write(PREFIX.pack(len(document), len(jpeg)))
    wire.write(document)
    wire.write(jpeg)
    wire.flush()


def run(backend, codec, start, count, burn):
    big = {4, 5, 6, 7} & os.sched_getaffinity(0)
    if len(big) == 4:
        os.sched_setaffinity(0, big)
    wire, factory = isolate(backend)
    detector = factory()
    tracker = Tracker()
    accelerated = backend == 'int8'
    outputs = 0
    pending = None
    try:
        with (
            closing(samples(codec, start, count)) as stream,
            closing(inputs(detector, stream, accelerated)) as prepared,
            ThreadPoolExecutor(1, thread_name_prefix='replay-jpeg') if accelerated else nullcontext() as pool,
        ):
            for index, rgb, tensor in prepared:
                h, w, _ = rgb.shape
                # These are playback times in a 20 fps recording, never capture clocks.
                boxes = detector.infer(tensor, w, h) if accelerated else detector(rgb)
                tracker.update((index + 1) * 50_000_000, boxes)
                data = {'frame': index, 'size': [w, h], 'objects': []}
                for t in tracker.active.values():
                    if t.cls in CLASSES and t.score >= 0.25:
                        coords = [round(float(x) / d, 6) for x, d in zip(t.box, (w, h, w, h), strict=True)]
                        if coords[0] < coords[2] and coords[1] < coords[3]:
                            data['objects'].append([t.ident, t.cls, round(t.score, 4), *coords])
                # No frame drops in offline replay. Wait before enqueuing another JPEG.
                if pending:
                    pending.result()
                if pool:
                    pending = pool.submit(emit, wire, rgb, data, burn)
                else:
                    emit(wire, rgb, data, burn)
                outputs += 1
            if pending:
                pending.result()
        if not outputs:
            raise ValueError('No frames available at requested position')
        wire.write(PREFIX.pack(0, 0))
        wire.flush()
    finally:
        if hasattr(detector, 'close'):
            detector.close()


if __name__ == '__main__':
    backend, codec, start, count, mode = sys.argv[1:]
    if mode not in ('plain', 'overlay'):
        raise SystemExit(2)
    run(backend, codec, int(start), int(count), mode == 'overlay')
