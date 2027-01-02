"""Summarize the independent camera estimate and log without counting stale rows."""
import json
from collections import Counter
from pathlib import Path

CLIPS = ('walk', 'rider', 'turn', 'night', 'queue', 'rain', 'traffic', 'cross')


def users(f, detail):
  s = f['study']
  shown = f['smooth'] + (s['extra'] if detail else [])
  return [o for o in shown if o[1] == 0 and o[9] and (not detail or o[0] not in s['omit'])]


def main():
  all_frames, slow = Counter(), Counter()
  for clip in CLIPS:
    directory = Path(clip)
    frames = json.loads((directory/'drive.json').read_bytes())['frames']
    scenes = json.loads((directory/'scene.json').read_bytes())
    counts = Counter(f['study']['agreement'] for f in frames)
    samples = Counter()
    for key, scene in scenes.items():
      i = int(key)
      f = frames[i]
      if scene.get('speed') is None or abs(scene['speed'])*2.236936 > 10:
        continue
      result = f['study']
      if f['sample'] != i or result['sample'] not in (None, i):
        raise ValueError('Wrong sample index')
      samples[result['agreement']] += 1
    print(clip, 'frames', dict(counts), 'samples up to 10 mph', dict(samples))
    slow.update(samples)
    all_frames.update(counts)
    if clip == 'walk':
      for enabled in (False, True):
        print('Detail', enabled, 'two walkers on 391–483', sum(len(users(f, enabled)) == 2 for f in frames[391:484]),
              'figures on 500–578', sum(len(users(f, enabled)) for f in frames[500:579]))
    if clip == 'rider':
      print('Rider frames full / detail', sum(bool(f.get('riders')) for f in frames),
            sum(bool(f.get('riders') or f['study']['riders']) for f in frames))
  print('All frames', dict(all_frames))
  print('Distinct road samples up to 10 mph', dict(slow))


if __name__ == '__main__':
  main()
