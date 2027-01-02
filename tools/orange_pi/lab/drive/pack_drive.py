"""Rebuild from the pinned WebGL placement inputs. Default is a read-only comparison."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from trajectories import refine, annotate
from replay_motion import recover_motion, reject_glare, facing_for_replay

CODE = Path(__file__).resolve().parent
ROOT = Path(os.getenv('APEX_DRIVE', CODE)).resolve()
SOURCE = Path(os.getenv('APEX_INPUTS', ROOT.parent / 'edition-7' / 'inputs')).resolve()
CLIPS = ('rider', 'turn', 'rain', 'queue')


def read(path):
    return json.loads(path.read_bytes())


def build(clip, source=SOURCE, edge=True, glare=True, orient=True):
    from crossing import bind, integrate
    check=ROOT/'crossing-input'
    subprocess.run(['sha256sum','--quiet','-c','inputs.sha'],check=True,cwd=check)
    inputs_by_frame=bind(check,clip,source/f'obs-{clip}.json')
    raw = read(source / f'obs-{clip}.json')
    obs = read(source / f'obs-{clip}.json')
    cues = read(source / f'face-{clip}.json')
    motion = recover_motion(obs) if edge else []
    lamps = reject_glare(obs, cues, read(source / f'lamps-{clip}.json')) if glare else []
    with TemporaryDirectory() as temp:
        folder = Path(temp)
        for name, data in [('obs', obs), ('face', cues)]:
            (folder / f'{name}-{clip}.json').write_text(json.dumps(data, allow_nan=False))
        old = f'old-{clip}.json'
        (folder / old).symlink_to(source / old)
        subprocess.run([sys.executable, '-B', CODE / 'pack3d.py', clip], cwd=temp, check=True,
                       env={**os.environ, 'OPENBLAS_NUM_THREADS':'1'})
        data = (folder / f'new-{clip}.json').read_bytes()
    frames = json.loads(data)
    direction = facing_for_replay(frames, obs, motion) if orient and motion else []
    if clip=='turn':
        from scene_fit import rebuild
        inputs=ROOT/'turn-input'
        subprocess.run(['sha256sum','--quiet','-c','inputs.sha'],check=True,cwd=inputs)
        frames=rebuild(frames,obs,read(inputs/'features.json'),cues,read(inputs/'landmarks.json'),
                       read(inputs/'observed.json'),read(inputs/'aisle.json'))
        tones=read(inputs/'features.json')
    else:
        inputs=ROOT/'appearance-input'
        subprocess.run(['sha256sum','--quiet','-c','inputs.sha'],check=True,cwd=inputs)
        tones=read(inputs/f'{clip}.json')
    refine(frames, obs)
    annotate(frames, obs, tones)
    layer=ROOT/'surface-input'
    subprocess.run(['sha256sum','--quiet','-c','inputs.sha'],check=True,cwd=layer)
    for frame,(i,texture) in zip(frames,read(layer/f'{clip}.json'),strict=True):
        if frame['i']!=i: raise ValueError('Surface timestamp mismatch')
        frame['s']=texture
    integrate(frames,raw,inputs_by_frame)
    data = json.dumps(frames, allow_nan=False, separators=(',', ':')).encode()
    print(clip, 'motion', len(motion), 'glare', len(lamps), 'orientation', len(direction),
          sha256(data).hexdigest(), flush=True)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', type=Path, help='Write candidates to a new directory outside the player')
    parser.add_argument('--clip', choices=CLIPS)
    args = parser.parse_args()
    os.umask(0o077)
    subprocess.run(['sha256sum', '--quiet', '-c', 'input.sha'], check=True, cwd=SOURCE)
    if args.stage:
        if ROOT in args.stage.resolve().parents:
            parser.error('Keep staged outputs outside the player directory')
        args.stage.mkdir(exist_ok=False)
    for clip in ([args.clip] if args.clip else CLIPS):
        data = build(clip)
        name = f'{clip}.json'
        if args.stage:
            (args.stage / name).write_bytes(data)
        elif data != (ROOT / name).read_bytes():
            raise SystemExit(f'{name} differs from rebuild. Current files preserved.')
    print('PASS staged' if args.stage else 'PASS all selected builds matched')

if __name__ == '__main__':
    main()
