"""Offline road-clip playback. Never open production pairing keys or a camera."""

import asyncio
import collections
import ctypes
import json
import os
import stat
import struct
import sys
import time
from pathlib import Path

from vision.ipc import ROOT, worker_command

HEADER = struct.Struct('!II')
TYPES = {'.h265': 'h265', '.265': 'h265', '.hevc': 'h265', '.h264': 'h264', '.avc': 'h264'}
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
MAX_BYTES = 192 * 1024 * 1024


def protect():
    os.umask(0o077)
    if os.getuid() == 0 or ctypes.CDLL(None).prctl(4, 0, 0, 0, 0):
        raise PermissionError('Replay requires a non-root owner and disabled core dumps')


def source(path):
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= 1 << 30 or info.st_uid != os.getuid():
            raise ValueError('Select a local recording owned by you, up to 1 GiB')
        return os.fdopen(fd, 'rb')
    except BaseException:
        os.close(fd)
        raise


def valid(data, index):
    if (
        type(data) is not dict
        or set(data) != {'frame', 'objects', 'size', 'preview'}
        or type(data['frame']) is not int
        or data['frame'] != index
        or type(data['objects']) is not list
        or len(data['objects']) > 64
    ):
        return False
    for key, limit in [('size', (1928, 1208)), ('preview', (1280, 900))]:
        shape = data[key]
        if (
            type(shape) is not list
            or len(shape) != 2
            or any(type(v) is not int or not 0 < v <= m for v, m in zip(shape, limit, strict=True))
        ):
            return False
    seen = set()
    for obj in data['objects']:
        if type(obj) is not list or len(obj) != 7:
            return False
        ident, cls, score, left, top, right, bottom = obj
        if (
            type(ident) is not int
            or not 0 < ident < 2**32
            or ident in seen
            or type(cls) is not int
            or cls not in CLASSES
            or not all(type(v) in (int, float) and 0 <= v <= 1 for v in obj[2:])
            or score < 0.25
            or left >= right
            or top >= bottom
        ):
            return False
        seen.add(ident)
    return True


class Clip:
    def __init__(self, backend, start, count):
        if not 0 <= start <= 72000 or not 1 <= count <= 1200 or backend not in ('cpu', 'int8'):
            raise ValueError('Invalid playback configuration')
        self.backend, self.start, self.count = backend, start, count
        self.frames = []
        self.total = 0
        self.finished = False
        self.sizes = None
        self.objects = collections.Counter()

    async def prepare(self, path, burn=False, root=ROOT):
        codec = TYPES.get(path.suffix.lower())
        if not codec or self.frames:
            raise ValueError('Choose one raw H.264 or HEVC recording')
        cmd = [
            *worker_command(root, self.backend, playback=True),
            codec,
            str(self.start),
            str(self.count),
            'overlay' if burn else 'plain',
        ]
        t = time.monotonic()
        with source(path) as media:
            proc = await asyncio.create_subprocess_exec(
                *cmd, stdin=media, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL
            )
        try:
            while True:
                async with asyncio.timeout(30):
                    prefix = await proc.stdout.readexactly(HEADER.size)
                    a, b = HEADER.unpack(prefix)
                    if a == b == 0:
                        break
                    if len(self.frames) >= self.count or not 1 <= a <= 24576 or not 64 <= b <= 2 * 1024**2:
                        raise ValueError('Invalid offline frame')
                    if self.total + a + b + 8 > MAX_BYTES:
                        raise ValueError('Replay exceeded the memory limit. Use a shorter section.')
                    meta = await proc.stdout.readexactly(a)
                    image = await proc.stdout.readexactly(b)
                data = json.loads(meta)
                if (
                    not valid(data, self.start + len(self.frames))
                    or not image.startswith(b'\xff\xd8')
                    or not image.endswith(b'\xff\xd9')
                ):
                    raise ValueError('Bad frame or overlay position')
                dims = data['size'], data['preview']
                if self.sizes and dims != self.sizes:
                    raise ValueError('Recording changed size')
                self.sizes = dims
                self.objects.update(CLASSES[obj[1]] for obj in data['objects'])
                self.frames.append((data, image))
                self.total += len(prefix) + a + b
                if len(self.frames) % 100 == 0:
                    print(
                        f'Analyzed {len(self.frames)} of up to {self.count} frames in {time.monotonic() - t:.1f}s',
                        flush=True,
                    )
            if await asyncio.wait_for(proc.wait(), 6) or not self.frames:
                raise RuntimeError('No usable frames in recording')
            self.finished = True
            print(
                f'Ready: {len(self.frames)} frames, {self.sizes[0]} source, {self.sizes[1]} display, {self.total / 2**20:.1f} MiB in memory. Analysis took {time.monotonic() - t:.1f}s.',
                flush=True,
            )
            print('Box counts across frames (objects can repeat)', dict(self.objects), flush=True)
        except asyncio.IncompleteReadError:
            raise RuntimeError(
                'Offline worker stopped. Check the input format, device access, temperature and model.'
            ) from None
        finally:
            if proc.returncode is None:
                try:
                    proc.kill()
                except ProcessLookupError:
                    pass
                await asyncio.wait_for(proc.communicate(), 5)


if __name__ == '__main__':
    protect()
    asyncio.run(Clip('int8', 0, 1200).prepare(Path(sys.argv[1])))
