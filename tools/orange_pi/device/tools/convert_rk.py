"""Local RK3588 converter for an owner-approved, independently provisioned RKNN 2.5.0 builder."""

import argparse
import hashlib
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDK = ROOT / 'baseline/sdk'
ORIGINAL = ROOT.parent / 'vision-handoff/models/yolox_s.onnx'
SHA = 'a39c8476d10c242298d6a8654cb29937a9cc3c062358f4d96367689df23d1796'


def convert(kind):
    import ctypes

    if ctypes.CDLL(None).prctl(4, 0, 0, 0, 0):
        raise OSError('Cannot disable core dumps')
    from rknn.api import RKNN

    def ok(code):
        if code:
            raise RuntimeError('Conversion failed')

    rk = RKNN(verbose=False)
    try:
        ok(rk.config(mean_values=[[0, 0, 0]], std_values=[[1, 1, 1]], target_platform='rk3588'))
        ok(rk.load_onnx(model='input.onnx'))
        if kind == 'int8':
            ok(rk.build(do_quantization=True, dataset='calibration.txt'))
        else:
            ok(rk.build(do_quantization=False))
        ok(rk.export_rknn('out.rknn'))
    finally:
        rk.release()


def digest(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError('Missing regular file')
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def build(kind):
    if any(
        (Path('/sys/class/drm') / dev / 'device/driver').resolve().name != 'RKNPU'
        for dev in ['renderD129', 'card1']
    ):
        raise ValueError('Cannot verify NPU device')
    if digest(ORIGINAL) != SHA:
        raise ValueError('Unexpected model')
    workroot = SDK / 'exports'
    workroot.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=workroot) as tmp:
        work = Path(tmp)
        shutil.copyfile(ORIGINAL, work / 'input.onnx')
        shutil.copyfile(__file__, work / 'build.py')
        if kind == 'int8':
            calibration = []
            for line in (ROOT / 'calibration.sha256').read_text().splitlines():
                expected, name = line.split()
                if Path(name).name != name or not name.endswith('.jpg'):
                    raise ValueError('Bad calibration manifest')
                source = SDK / 'coco' / name
                if digest(source) != expected:
                    raise ValueError('Invalid calibration image')
                shutil.copyfile(source, work / name)
                calibration.append(name)
            if len(set(calibration)) != 20:
                raise ValueError('Expected 20 Zoo smoke test images')
            (work / 'calibration.txt').write_text('\n'.join(calibration) + '\n')
        subprocess.run(
            [
                'systemd-run',
                '--user',
                '--collect',
                '--wait',
                '--pipe',
                f'--working-directory={work}',
                '-p',
                'MemoryMax=1750M',
                '-p',
                'MemorySwapMax=512M',
                '-p',
                'CPUQuota=200%',
                '-p',
                'Nice=10',
                '-p',
                'PrivateNetwork=yes',
                '-p',
                'PrivateTmp=yes',
                '-p',
                'PrivateDevices=yes',
                '-p',
                'LimitCORE=0',
                '-p',
                'BindPaths=/dev/dri/renderD129 /dev/dri/card1',
                '-p',
                'TasksMax=64',
                '-p',
                'NoNewPrivileges=yes',
                '-p',
                'ProtectHome=tmpfs',
                '-p',
                'ProtectSystem=strict',
                '-p',
                f'BindPaths={work}',
                '-p',
                f'BindReadOnlyPaths={SDK}/build',
                '-p',
                f'ReadWritePaths={work}',
                '-E',
                'HOME=/tmp',
                '-E',
                'OPENBLAS_NUM_THREADS=1',
                '-E',
                'OMP_NUM_THREADS=2',
                '/usr/bin/timeout',
                '600',
                str(SDK / 'build/bin/python'),
                '-EsB',
                'build.py',
                '--inside',
                kind,
            ],
            check=True,
        )
        out = work / 'out.rknn'
        h = digest(out)
        if not 1024 * 1024 < out.stat().st_size < 128 * 1024**2:
            raise ValueError('Unexpected export size')
        target = workroot / (kind + '-' + h + '.rknn')
        if target.exists():
            if digest(target) != h:
                raise ValueError('Immutable export collision')
        else:
            out.chmod(0o400)
            out.rename(target)
        print(target.name, target.stat().st_size, flush=True)


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('kind', choices=['fp', 'int8'])
    args.add_argument('--inside', action='store_true', help=argparse.SUPPRESS)
    mode = args.parse_args()
    if mode.inside:
        convert(mode.kind)
    else:
        build(mode.kind)
