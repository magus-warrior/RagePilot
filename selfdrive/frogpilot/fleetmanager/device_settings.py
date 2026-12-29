"""Saved preferences shared with the native Camry settings panels."""
from pathlib import Path
import math


def totals(root=Path('/cache/tracking/d')):
  def number(name):
    try:
      value = float((root / ('FrogPilot'+name)).read_text())
      return value if math.isfinite(value) and value >= 0 else None
    except (ValueError, OSError):
      return None
  return dict(drives=number('Drives'), km=number('Kilometers'), minutes=number('Minutes'))


def options(params):
  # Keep the write allowlist separate from labels supplied to the browser.
  metric = params.get_bool('IsMetric')
  fields = {
    'road_style': ('RainbowPath', ('0', '1', '2')),
    'personality': ('LongitudinalPersonality', ('0', '1', '2')),
    'lane_changes': ('LaneChangeCustomizations', bool),
  }
  if params.get('CarModel') == b'TOYOTA_CAMRY_TSS2':
    fields.update(steering_mode=('RagePilotSteeringMode', ('solo', 'carrot', 'apex')),
                  confidence=('RagePilotLaneConfidence', (60, 90, 1)))
    if (params.get_bool('CustomPersonalities') and params.get_bool('AggressivePersonalityProfile') and
        (not params.get_bool('TuningLevelConfirmed') or params.get('TuningLevel') in (b'2', b'3', b'4'))):
      fields['aggressive_follow'] = ('AggressiveFollow', (1, 5, .01))
  if params.get_bool('LaneChangeCustomizations'):
    fields['automatic_changes'] = ('NudgelessLaneChange', bool)
    if params.get_bool('NudgelessLaneChange'):
      fields['change_delay'] = ('LaneChangeTime', (0, 5, .1))
    if not params.get_bool('TuningLevelConfirmed') or params.get('TuningLevel') in (b'2', b'3', b'4'):
      fields['one_per_signal'] = ('OneLaneChange', bool)
      # A stale client cannot send an imperial value after a unit switch.
      fields['minimum_kph' if metric else 'minimum_mph'] = ('MinimumLaneChangeSpeed', (0, 150 if metric else 99, 1))
      fields['width_m' if metric else 'width_ft'] = ('LaneDetectionWidth', (0, 5 if metric else 15, .1))
  return fields


def read(params):
  values = {}
  for key, (name, allowed) in options(params).items():
    if allowed is bool:
      values[key] = params.get_bool(name)
      continue
    raw = (params.get(name) or b'').decode('ascii', 'replace')
    if isinstance(allowed[0], str):
      if key == 'steering_mode':
        raw = {'pulse':'carrot', '':'apex'}.get(raw, raw)
      values[key] = raw if raw in allowed else allowed[0]
    else:
      try:
        value = float(raw)
        if not allowed[0] <= value <= allowed[1] or (key == 'confidence' and raw != str(int(value))):
          raise ValueError
        values[key] = round(value, 2 if allowed[2] == .01 else 1)
      except ValueError:
        values[key] = 90 if key == 'confidence' else None
  return values


def write(params, key, value):
  if key not in options(params):
    raise ValueError('Setting unavailable. Refresh Settings.')
  name, allowed = options(params)[key]
  if allowed is bool:
    if type(value) is not bool:
      raise ValueError('Choose On or Off.')
    params.put_bool(name, value)
  elif isinstance(allowed[0], str):
    if value not in allowed:
      raise ValueError('Unknown selection.')
    params.put(name, value)
  else:
    low, high, step = allowed
    if (type(value) not in (int, float) or not low <= value <= high or
        (step == 1 and type(value) is not int) or round(value, 2 if step == .01 else 1) != value):
      raise ValueError('Value outside the supported range or step.')
    params.put(name, str(value))
