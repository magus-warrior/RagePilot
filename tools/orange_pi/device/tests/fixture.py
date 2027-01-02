"""Synthetic, local-only Annex B and disposable credentials."""

import json
import subprocess
from pathlib import Path

from vision.transport import HEVC, KEY

ROOT = Path(__file__).resolve().parent.parent


def keys(tmp):
    folders = [Path(tmp) / name for name in ('pi', 'source', 'stranger')]
    for folder in folders:
        folder.mkdir(mode=0o700)
        subprocess.run(
            [
                'openssl',
                'req',
                '-x509',
                '-nodes',
                '-newkey',
                'ec',
                '-pkeyopt',
                'ec_paramgen_curve:prime256v1',
                '-subj',
                f'/CN={folder.name}',
                '-days',
                '1',
                '-addext',
                'basicConstraints=critical,CA:FALSE',
                '-keyout',
                folder / 'local.key',
                '-out',
                folder / 'local.pem',
            ],
            check=True,
            capture_output=True,
        )
    for local, peer in zip(folders, [folders[1], folders[0], folders[0]]):
        (local / 'peer.pem').write_bytes((peer / 'local.pem').read_bytes())
    return folders


def fixture(full=False, count=20, moving=True, *, root=ROOT):
    w, h, rate = (1928, 1208, '10M') if full else (526, 330, '256k')
    # Leave space for standards-defined filler NALs at the nominal wire rate.
    if not full:
        rate = '160k'
    fmt = 'hevc' if full else 'h264'
    opts = ['-x265-params', 'pools=2:frame-threads=2:log-level=error'] if full else []
    # Move the reference bus horizontally over a black background.
    vf = (
        f'scale={h}:{h},pad={w + 96}:{h}:(ow-iw)/2:0,crop={w}:{h}:48+24*sin(n*PI/20):0'
        if moving
        else (f'scale={h}:{h},pad={w}:{h}:(ow-iw)/2:0')
    )
    data = subprocess.check_output(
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
            root / 'fixtures/bus.jpg',
            '-vf',
            vf,
            '-frames:v',
            str(count),
            '-pix_fmt',
            'yuv420p',
            '-c:v',
            'libx265' if full else 'libx264',
            '-threads',
            '2',
            '-preset',
            'ultrafast',
            '-bf',
            '0',
            '-g',
            '20',
            '-color_range',
            'tv',
            '-colorspace',
            'bt709',
            '-color_primaries',
            'bt709',
            '-color_trc',
            'bt709',
            '-b:v',
            rate,
            *opts,
            '-f',
            fmt,
            'pipe:1',
        ],
        timeout=90,
    )
    packets = json.loads(
        subprocess.check_output(
            [
                'ffprobe',
                '-v',
                'error',
                '-f',
                fmt,
                '-show_entries',
                'packet=pos,size,flags',
                '-of',
                'json',
                'pipe:0',
            ],
            input=data,
            timeout=20,
        )
    )['packets']
    assert len(packets) == count
    target = (62500 if full else 1600) * count
    padding = max(0, target - len(data))
    extra, rem = divmod(padding, count)
    for i, packet in enumerate(packets):
        start = int(packet['pos'])
        flags = (HEVC if full else 0) | (KEY if 'K' in packet['flags'] else 0)
        nal = b'\x00\x00\x00\x01' + (b'\x4c\x01' if full else b'\x0c')
        n = extra + int(i < rem)
        filler = nal + b'\xff' * (n - len(nal) - 1) + b'\x80' if n > len(nal) else b''
        yield flags, data[start : start + int(packet['size'])] + filler
