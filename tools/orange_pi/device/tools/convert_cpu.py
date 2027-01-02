"""Offline reproduction of the optional CPU FP16 candidate, using the pinned ARM wheel."""

import hashlib
import subprocess
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT.parent / 'vision-handoff/models/yolox_s.onnx'
WHEEL = ROOT / 'baseline/ncnn/wheels/pnnx-20261020-py3-none-manylinux2014_aarch64.manylinux_2_17_aarch64.whl'
DEST = ROOT / 'models/yolox-s-cpu'
EXPECTED = {
    'model.ncnn.param': '834ef19cce3567df3a46137f6e7edc7776f30e7675c0ce114b4490c33489ce22',
    'model.ncnn.bin': '35097869516ae7fdafe7ad79d4c19f28ca29053dd282a771b65646ccb160ece5',
}


def verify(path, digest):
    with path.open('rb') as f:
        if path.is_symlink() or hashlib.file_digest(f, 'sha256').hexdigest() != digest:
            raise ValueError(f'Unexpected digest for {path.name}')


def run(model=MODEL, wheel=WHEEL, dest=DEST):
    verify(wheel, '13727adb291bf8061a4cc95c8b911ff2459b406144ad3c86e755b6e3f8953427')
    dest.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        work = Path(tmp)
        with zipfile.ZipFile(wheel) as z:
            exe = work / 'pnnx'
            exe.write_bytes(z.read('pnnx/pnnx'))
            exe.chmod(0o700)
        source = work / 'model.onnx'
        source.write_bytes(model.read_bytes())
        verify(source, 'a39c8476d10c242298d6a8654cb29937a9cc3c062358f4d96367689df23d1796')
        subprocess.run(
            [
                'systemd-run',
                '--user',
                '--collect',
                '--quiet',
                '--wait',
                '--pipe',
                f'--working-directory={work}',
                '-p',
                'MemoryMax=1G',
                '-p',
                'CPUQuota=200%',
                '-p',
                'Nice=10',
                '-p',
                'PrivateNetwork=yes',
                '-p',
                'TasksMax=32',
                '-p',
                'NoNewPrivileges=yes',
                '-p',
                'ProtectHome=tmpfs',
                '-p',
                f'BindPaths={work}',
                '/usr/bin/timeout',
                '120',
                exe,
                'model.onnx',
                'inputshape=[1,3,640,640]f32',
                'fp16=1',
            ],
            check=True,
        )
        deliver = work / 'out'
        deliver.mkdir()
        for file, digest in EXPECTED.items():
            verify(work / file, digest)
            (work / file).rename(deliver / file)
        if dest.exists():
            for file, digest in EXPECTED.items():
                verify(dest / file, digest)
            print('Reproduced the existing validated hashes. No files replaced.')
        else:
            deliver.rename(dest)
            print('Created', dest)


if __name__ == '__main__':
    run()
