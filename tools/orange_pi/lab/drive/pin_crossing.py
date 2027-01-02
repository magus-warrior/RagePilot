"""Pin raw per-frame road labels, source frame identity and model clock from the same recording."""
from hashlib import sha256
from pathlib import Path
import sys, base64, zlib, json
from PIL import Image
import numpy as np
from pack_drive import read, CLIPS, SOURCE, ROOT

def digest(p):
    return sha256(p.read_bytes()).hexdigest()

root=ROOT/'crossing-input'
root.mkdir()
raw=[]
manifest=[]
for clip in CLIPS:
    path=SOURCE/f'obs-{clip}.json'
    obs=read(path)
    folder=ROOT.parent.parent/'v5'/clip
    road=read(folder/'scene.json')
    base,={r['road']['frame']-int(k) for k,r in road.items()}
    trace=read(folder/'motions.json')
    def time(j):
        r=trace.get(str(base+j))
        if not r or r['frame']!=base+j or 'modelV2' in r['bad']:return None
        return r['time']
    frames=[]
    for r in obs['rows']:
        i,k=r['i'],r['key']
        rd=road[str(k)]['road']
        assert rd['frame']==base+k and r['pose']==rd['pose']
        assert [pt for pt in rd['path'] if pt[0]<=76]==r['path']
        file=Path(f'{clip}-twin-medium-fp/{i:04}.png')
        image=Path('raw')/file
        raw.append(f'{digest(image)}  {file}\n')
        label=np.asarray(Image.open(image))
        assert label.shape==(384,640) and label.max()<=3
        # Do not use smoothed, inpainted ground in a decision.
        data=zlib.compress(np.packbits(label & 1).tobytes(),9)
        frames.append([i,k,time(i),time(k),base64.b64encode(data).decode()])
    packet=dict(clip=clip,base=base,obs=digest(path),rows=frames)
    p=root/f'{clip}.json'
    p.write_text(json.dumps(packet,separators=(',',':')))
    manifest.append(f'{digest(p)}  {p.name}\n')
    print(clip,len(frames),base,p.stat().st_size)
(root/'inputs.sha').write_text(''.join(manifest))
Path('raw.sha').write_text(''.join(raw))
