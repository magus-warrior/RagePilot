"""Take only the motion data for this run and its selected replay frames."""
import io
import json
import sys
from pathlib import Path

import zstandard


def select(log,clips):
  ids=set()
  windows={}
  for folder in clips:
    scenes=json.loads((Path(folder)/'scene.json').read_bytes())
    base,={row['road']['frame']-int(i) for i,row in scenes.items()}
    n=len(json.loads((Path(folder)/'lights.json').read_bytes()))
    windows[Path(folder)]=range(base,base+n)
    ids.update(windows[Path(folder)])
  trace={}
  with open(log,'rb') as src, zstandard.ZstdDecompressor().stream_reader(src) as reader:
    for line in io.TextIOWrapper(reader):
      row=json.loads(line)
      i=row['frame']
      if i not in ids:continue
      h=row.get('heading') or {}
      item={'speed':row['speed'],'frame':i,'time':row['ts']['modelV2'],'yaw':h.get('yaw_rate'),
            'vy':h.get('vy'),'std':h.get('yaw_rate_std'),'bad':row['bad'],'location':h.get('location_ns')}
      if i in trace and item['time']!=trace[i]['time']:
        raise ValueError('Ambiguous frame ID. Supply a single recording run.')
      trace[i]=item
  print(len(trace),'matched of',len(ids))
  for folder,window in windows.items():
    output=folder/'motions.json'
    if output.is_symlink():
      raise ValueError('Expected a private per-clip motion file')
    output.write_text(json.dumps({i:trace[i] for i in window if i in trace},allow_nan=False,separators=(',',':')))


if __name__=='__main__':
  select(sys.argv[1],sys.argv[2:])
