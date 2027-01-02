"""Frame the owner's local HEVC elementary stream in memory. Restrict parsing to an isolated process."""

import json
import subprocess

from partner.clip import source
from vision.decoder import random_access
from vision.ipc import worker_command
from vision.transport import HEVC, KEY, LIMIT


def recording(root, backend, path, count):
    if path.suffix.lower() not in ('.hevc', '.265', '.h265') or not 1 <= count <= 1200:
        raise ValueError('Choose up to 1200 HEVC frames')
    cmd = worker_command(root, backend)
    cmd = cmd[: cmd.index('/usr/bin/python3')] + [
        '/usr/bin/ffprobe',
        '-v',
        'error',
        '-f',
        'hevc',
        '-read_intervals',
        f'%+#{count}',
        '-show_entries',
        'packet=pos,size,flags:stream=width,height,has_b_frames',
        '-of',
        'json',
        'pipe:0',
    ]
    with source(path) as media:
        bounds = subprocess.check_output(cmd, stdin=media, stderr=subprocess.DEVNULL, timeout=15)
        data = json.loads(bounds)
        (stream,) = data['streams']
        if [stream[k] for k in ('width', 'height', 'has_b_frames')] != [1928, 1208, 0]:
            raise ValueError('Lab requires ordered 1928x1208 HEVC')
        media.seek(0)
        pos = 0
        packets = []
        for item in data['packets']:
            n = int(item['size'])
            if int(item['pos']) != pos or not 1 <= n <= LIMIT or pos + n > 192 * 1024 * 1024:
                raise ValueError('Unexpected packet size or location')
            bits = media.read(n)
            if len(bits) != n:
                raise ValueError('Truncated input')
            pos += n
            flags = HEVC | (KEY if 'K' in item['flags'] else 0)
            if flags & KEY and not random_access(bits, 'h265'):
                raise ValueError('Incomplete parameter set')
            packets.append((flags, bits))
        if len(packets) != count or not packets[0][0] & KEY:
            raise ValueError('Expected a complete keyframe-led recording')
        return packets
