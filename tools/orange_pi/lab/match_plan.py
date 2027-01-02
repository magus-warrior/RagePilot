"""Pair private 5 Hz diagnostics to scene samples when the drive lacks a model timestamp trace."""
import json
import sys
from pathlib import Path

from lead_samples import target


def match(scenes, samples, start, leads=None):
  # Use only a unique time match with the same recorded vehicle state.
  # A different run or a one-sample shift should fail closed.
  out={}
  for i,scene in scenes.items():
    candidates=[r for r in samples if abs((r['t']-start)-int(i)/20)<.1]
    if len(candidates)!=1:
      continue
    row=candidates[0]
    if (any(row.get(k) is None or scene.get(k)!=row[k] for k in ('speed','accel','brake_pressed'))
        or scene.get('longitudinal')!=row.get('long_active')):
      continue
    if leads is not None:
      # This log lacks message timestamps. Only corroborate a recorded positive
      # target on the same matched sample. Never assert absence from null fields.
      primary=[r for r in row.get('radar_leads') or [] if r['slot']==0]
      obs=None
      if (len(primary)==1 and primary[0].get('gap')==scene.get('gap')
          and primary[0].get('track')==scene.get('lead_track') and scene.get('lead_right') is not None
          and primary[0].get('lateral')==-scene['lead_right']):
        obs=target(primary[0])
      leads[i]=obs
    out[i]={'source':row['planner_source'],'request':round(row['requested_accel'],3),
            'standstill':row['standstill'],'stop':row['should_stop']}
  if not scenes or len(out)!=len(scenes):
    raise ValueError(f'Unverified session or missing samples. Matched {len(out)} of {len(scenes)}')
  return out


if __name__=='__main__':
  log,start=sys.argv[1:]
  scenes=json.loads(Path('scene.json').read_bytes())
  with open(log) as src:
    samples=[r for line in src if (r:=json.loads(line)).get('type')=='sample']
  leads={}
  results=match(scenes,samples,float(start),leads)
  Path('leads.json').write_text(json.dumps(leads,allow_nan=False))
  Path('plan.json').write_text(json.dumps(results,allow_nan=False))
  print('Matched',len(results),'samples')
