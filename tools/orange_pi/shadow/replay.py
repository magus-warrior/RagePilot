"""Exercise the same observer on a recorded qRoad loopback and the pinned turn.

This fixture has sparse paths, no CAN validity and no radar model publication
reference. Only score rows with the same frame and model timestamp. Preserve
unknowns. Delays describe Pi loopback, not a drive over USB or Wi-Fi.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

from ..lab.stream.timing import records
from .review import Review, Sample


def compare(rows, camera, observed):
  counts = {k: Counter() for k in ('join', 'camera', 'gate', 'recorded_lead')}
  samples, review = {}, Review()
  previous = origin = None
  for row in rows:
    index = row['i']
    if previous is not None and index <= previous:
      raise ValueError('Invalid replay order')
    previous = index
    raw = observed.get(str(index))
    if raw is None or raw['time'] != row['time']:
      raise ValueError('Recording and model times differ')
    if origin is None:
      origin = raw['frame'] - index
    if raw['frame'] != index + origin:
      raise ValueError('Camera frames differ')
    if row['key'] != index or row['ref'] != raw['time']:
      counts['join']['no_exact_path'] += 1
      review.clear()
      continue
    detection = camera.get(index)
    if detection is None:
      counts['join']['no_packet'] += 1
      review.clear()
      continue
    counts['join']['paired'] += 1
    lead = (raw.get('lead') or {}).get('source')
    counts['recorded_lead'][lead or 'unknown'] += 1
    # Recorded positives veto a slowdown. Empty logged slots without mdMonoTime
    # cannot prove the stronger live condition. The fixture also lacks CAN validity.
    sample = Sample('loopback', raw['frame'], detection['stamp'], tuple(row['pose']) if row['pose'] else None,
                    tuple(row['path']), tuple(tuple(obj[:7]) for obj in detection['objects']),
                    lead if lead in ('radar', 'model') else None, raw['speed'], None,
                    raw['gas_pressed'], raw['brake_pressed'], raw['long_active'])
    result = review.observe(sample, detection['returned'])
    counts['gate'][result['reason']] += 1
    counts['camera'][result.get('camera', 'unknown')] += 1
    samples[index] = dict(result, recorded_lead=lead, brake=sample.brake, longitudinal=sample.longitudinal)
  return counts, samples


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('loopback', type=Path, help='Private run containing records.jsonl, with meta.json in its parent')
  parser.add_argument('observed', type=Path, help='Matching turn-input/observed.json')
  args = parser.parse_args()
  _, camera, _ = records(args.loopback)
  rows = json.loads((args.loopback.parent / 'meta.json').read_bytes())['rows']
  counts, samples = compare(rows, camera, json.loads(args.observed.read_bytes()))
  print(json.dumps(dict(totals=counts, frame700=samples.get(700)), indent=2, sort_keys=True))


if __name__ == '__main__':
  main()
