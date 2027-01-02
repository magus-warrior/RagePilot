"""Extract just the recorded primary target, preserving empty and invalid states."""
import io
import json
import math
import sys
from pathlib import Path


def valid(v):
  return type(v) in (int, float) and math.isfinite(v)


def primary(row):
  """A current, empty radarState differs from an unavailable radarState."""
  times = row.get('ts') or {}
  model, radar = times.get('modelV2'), times.get('radarState')
  leads, now = row.get('radar_leads'), row.get('mono')
  if (not valid(now) or not valid(model) or not valid(radar) or min(model, radar) <= 0
      or not isinstance(leads, list) or not isinstance(row.get('bad'), list)
      or {'modelV2', 'radarState'}.intersection(row['bad'])
      or not all(-.001 <= now-t*1e-9 <= .15 for t in (model, radar))
      or abs(model-radar) > 110_000_000):
    return None
  current = [r for r in leads if r.get('slot') == 0]
  if not current:
    return {'source': 'none'}
  if len(current) != 1:
    return None
  lead, = current
  ref = lead.get('model_ns')
  if not valid(ref) or not 0 <= model-ref <= 110_000_000:
    return None
  return target(lead)


def target(lead):
  gap, lateral = lead.get('gap'), lead.get('lateral')
  if not valid(gap) or not valid(lateral) or gap <= 0 or type(lead.get('radar')) is not bool:
    return None
  return {'source': 'radar' if lead['radar'] else 'model', 'gap': round(gap, 2), 'right': round(-lateral, 2)}


def select(log, clips):
  import zstandard
  windows = {}
  keys = set()
  for folder in map(Path, clips):
    scenes = json.loads((folder/'scene.json').read_bytes())
    first, = {s['road']['frame']-int(i) for i, s in scenes.items()}
    count = len(json.loads((folder/'lights.json').read_bytes()))
    windows[folder] = range(first, first+count)
    keys.update(windows[folder])
  trace = {}
  with open(log, 'rb') as src, zstandard.ZstdDecompressor().stream_reader(src) as reader:
    for line in io.TextIOWrapper(reader):
      row = json.loads(line)
      k = row['frame']
      if k in keys:
        if k in trace:
          raise ValueError('Ambiguous frame ID, use a single recording run')
        trace[k] = (row['ts'].get('modelV2'), primary(row))
  for folder, window in windows.items():
    times = json.loads((folder/'motions.json').read_bytes())
    records = {}
    for i, k in enumerate(window):
      if k not in trace or str(k) not in times:
        continue
      stamp, lead = trace[k]
      if times[str(k)]['time'] != stamp or times[str(k)]['frame'] != k:
        raise ValueError('Mismatched model publication')
      records[i] = lead
    (folder/'leads.json').write_text(json.dumps(records, allow_nan=False))
    print(folder, len(records), 'matched frames', flush=True)


if __name__ == '__main__':
  select(sys.argv[1], sys.argv[2:])
