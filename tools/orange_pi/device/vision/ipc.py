"""Fixed, bounded worker records. No commands, object deserialization or filenames."""

import struct
from pathlib import Path

from .spec import RK_SHA

ROOT = Path(__file__).resolve().parents[1]
INPUT = struct.Struct('!Q16sQIIIQB')  # epoch, session, local time, v1 header
READY = b'AV-RDY04'
METRICS = (1 << 64) - 1
COUNTERS = (
    'accepted',
    'decoded',
    'max_depth',
    'flushed',
    'overload',
    'invalid_key',
    'decoder_error',
    'output_error',
    'stale_decode',
    'superseded',
    'thermal_pause',
    'inference_error',
    'results',
    'stale_result',
    'expired_result',
    'need_key',
    'idle',
    'npu_calls',
    'npu_device_us',
    'color_us',
    'resize_us',
    'detect_us',
    'track_us',
)
COUNTER_DATA = struct.Struct('!' + 'Q' * len(COUNTERS))
GENERATION = struct.Struct('!Q')


def worker_command(root=ROOT, backend='cpu', *, playback=False):
    """Expose only inference code, model assets, local libraries and required devices."""
    pkgs = root / 'runtime'
    if not pkgs.is_dir():
        pkgs = root / '.venv/lib/python3.11/site-packages'
    argv = [
        '/usr/bin/bwrap',
        '--unshare-all',
        '--die-with-parent',
        '--new-session',
        '--ro-bind',
        '/usr',
        '/usr',
        '--symlink',
        'usr/lib',
        '/lib',
        '--symlink',
        'usr/bin',
        '/bin',
        '--proc',
        '/proc',
        '--remount-ro',
        '/proc',
        '--dev',
        '/dev',
        '--tmpfs',
        '/tmp',
        '--ro-bind',
        '/sys',
        '/sys',
        '--dir',
        '/etc',
        '--dir',
        '/app',
        '--chdir',
        '/app',
        '--clearenv',
        '--setenv',
        'HOME',
        '/tmp',
        '--setenv',
        'PATH',
        '/usr/bin',
        '--setenv',
        'LC_ALL',
        'C',
        '--setenv',
        'OPENBLAS_NUM_THREADS',
        '1',
        '--setenv',
        'OMP_NUM_THREADS',
        '4',
    ]
    for d in (
        'mpp_service',
        'rga',
        'dri/renderD128',
        'dma_heap/system-dma32',
        'dma_heap/system-uncached',
        'dma_heap/system-uncached-dma32',
    ):
        argv += ['--dev-bind', '/dev/' + d, '/dev/' + d]
    libs = ['numpy', 'numpy.libs']
    paths = ['vision', 'detect.py']
    if backend == 'cpu':
        paths.append('models/yolox-s-cpu')
        libs += ['ncnn', 'ncnn.libs']
    elif backend == 'int8':
        libs += ['PIL', 'pillow.libs']
        for d in ('card1', 'renderD129'):
            if (Path('/sys/class/drm') / d / 'device/driver').resolve().name != 'RKNPU':
                raise OSError('Unverified accelerator')
            argv += ['--dev-bind', '/dev/dri/' + d, '/dev/dri/' + d]
        if (root / 'runtime').is_dir():
            sdk = root / 'rk'
            graph = sdk / 'graph.rknn'
        else:
            sdk = root / 'baseline/sdk'
            graph = sdk / 'exports' / ('int8-' + RK_SHA + '.rknn')
        argv += [
            '--ro-bind',
            str(sdk / 'librknnrt.so'),
            '/app/rk/librknnrt.so',
            '--ro-bind',
            str(graph),
            '/app/rk/graph.rknn',
        ]
    else:
        raise ValueError('Unsupported inference backend')
    if playback and backend == 'cpu':
        libs += ['PIL', 'pillow.libs']
    for p in paths:
        argv += ['--ro-bind', str(root / p), '/app/' + p]
    for p in libs:
        argv += ['--ro-bind', str(pkgs / p), '/app/' + p]
    module = 'vision.replay_worker' if playback else 'vision.child'
    return argv + ['/usr/bin/python3', '-EsB', '-m', module, backend]
