"""Paired, offroad playback of local main-camera recordings and 5 Hz diagnostics."""
from collections import OrderedDict
from functools import lru_cache
import gzip
import json
import re
import secrets
from pathlib import Path
from threading import Lock

from flask import abort, jsonify, request, send_file

from openpilot.selfdrive.frogpilot import diagnostics
from openpilot.selfdrive.frogpilot.fleetmanager import dashcam


def read_part(part_id):
  if not re.fullmatch(r'[0-9]{12}', part_id):
    return None
  path = dashcam.ROOT / (part_id + '.idx')
  video = path.with_suffix('.hevc')
  try:
    if path.is_symlink() or video.is_symlink():
      return None
    part = dashcam.read(path)
    if (not part or part['id'] != part_id or not re.fullmatch('[a-f0-9]{12}', part['run'])
        or not part['frames']):
      return None
    # After a power loss the final index may include unpublished bytes.
    # Stop BEFORE the last available keyframe, without modifying the original.
    stat = video.stat()
    if stat.st_size < part['size']:
      keys = [(n, off) for n, off in part['keys'] if off < stat.st_size]
      if len(keys) < 2:
        return None
      part.update(frames=keys[-1][0], size=keys[-1][1], keys=keys[:-1])
    part['revision'] = f"{stat.st_ino}-{stat.st_mtime_ns}-{part['frames']}-{part['size']}"
    return part
  except (OSError, ValueError, TypeError, KeyError, AttributeError):
    return None


def recordings():
  drives = {}
  for path in sorted(dashcam.ROOT.glob('*.idx')):
    if part := read_part(path.stem):
      drives.setdefault(part['run'], []).append(part)
  return drives


def scenes(part):
  """Read a bounded camera segment. Ignore stale run IDs and incomplete writes."""
  path = dashcam.ROOT / (part['id'] + '.scene')
  try:
    if path.is_symlink() or not path.is_file() or path.stat().st_size > 3*1024**2:
      return
    last = -1
    with path.open('rb') as stream:
      for line in stream:
        if len(line) > 8193:
          continue
        try:
          run, frame, data = json.loads(line)
          if run != part['run'] or type(frame) is not int or not last < frame < part['frames']:
            continue
          road = data['road']
          if len(road['lines']) != 2 or not isinstance(road['path'], list):
            continue
          last = frame
          yield [frame/dashcam.FPS, data]
        except (ValueError, KeyError, TypeError):
          continue
  except OSError:
    return


def sample_video(part, layout):
  # Optional renders live alongside their source minute, outside the upload queue.
  if layout in ('split', 'stack'):
    path = dashcam.ROOT / (part['id'] + '.' + layout + '.mp4')
    if not path.is_symlink() and path.is_file():
      return path
  return None


def chapter(part, length):
  start = next(scenes(part), [None])[0]
  result = dict(id=part['id'], seconds=length, scene=start)
  if start is not None:
    result['renders'] = [name for name in ('split', 'stack') if sample_video(part, name)]
  return result


def summary(run, parts):
  lengths = [p['frames']/dashcam.FPS for p in parts]
  # The clock can synchronize mid-drive. Use the final segment's clock and
  # frame counts, even if the initial timestamps are weeks out of date.
  start = parts[-1]['start'] - sum(lengths[:-1])
  return dict(run=run, start=start, seconds=sum(lengths),
              parts=[chapter(p, n) for p, n in zip(parts, lengths)])


@lru_cache(maxsize=24)
def trace_segment(path, modified, size):
  # Rotation can leave a final segment without its summary, or a torn last line.
  rows = []
  model = None
  with path.open('rb') as f:
    for line in f:
      try:
        r = json.loads(line)
        if r.get('type') != 'sample':
          model = r.get('model', model)
          continue
        lane = r.get('lane') or {}
        state = lane.get('lane_change')
        side = 'L' if r.get('left_blinker') else 'R' if r.get('right_blinker') else ''
        data = diagnostics.cockpit_snapshot(r)
        data.update(model=model, lane_change=state, brake_pressed=r.get('brake_pressed'),
                    lane_direction={'L':'left', 'R':'right'}.get(side), experimental=r.get('experimental_mode'),
                    near=[lane.get('left_y_m'), lane.get('right_y_m')], curvature=r.get('model_curvature'))
        rows.append((r['mono'], r['t'], r.get('speed'), r.get('steering_angle_deg'),
                     bool(r.get('steering_pressed')), state, side, {k:v for k,v in data.items() if v is not None}))
      except (ValueError, AttributeError, KeyError, TypeError):
        continue
  return rows


def trace(drive):
  start = drive['start']
  end = start + drive['seconds']
  sessions = {}
  for path in sorted(diagnostics.ROOT.glob('*.jsonl')):
    try:
      stat = path.stat()
      if (path.is_symlink() or stat.st_size > diagnostics.MAX_SEGMENT_BYTES + 32768 or
          not re.fullmatch(r'\d{8}T\d{6}Z-[a-f0-9]{8}-\d{3,6}', path.stem)):
        continue
      rows = trace_segment(path, stat.st_mtime_ns, stat.st_size)
      if rows:
        sessions.setdefault(path.stem.rsplit('-', 1)[0], []).extend(rows)
    except OSError:
      continue
  samples, events = [], []
  for rows in sessions.values():
    # Only compare monotonic times within one session.
    base = rows[-1][1] - rows[-1][0]
    previous = None
    for mono, _, speed, angle, pressed, state, side, data in rows:
      t = mono + base
      if start <= t < end:
        dt = round(t-start, 3)
        samples.append([dt, speed, angle, pressed, state, data])
        if state == 'laneChangeStarting' and state != previous:
          events.append(dict(at=dt, side=side))
      previous = state
  return dict(samples=sorted(samples, key=lambda row: row[0]), events=events)


SIGN_REPLAY = Path('/data/ragepilot/drive-replay/1/signs.mp4')


def register(app, paired, parked):
  def check():
    if not paired():
      abort(403)
    if not parked():
      abort(409)

  @app.get('/ragepilot/drives')
  def drive_list():
    check()
    return jsonify(sign_replay=SIGN_REPLAY.is_file(), drives=[summary(k, v) for k, v in reversed(recordings().items())])

  @app.get('/ragepilot/drives/<run>/trace')
  def drive_trace(run):
    check()
    parts = recordings().get(run)
    if not parts:
      abort(404)
    if 'scene' in request.args:
      part = next((p for p in parts if p['id'] == request.args['scene']), None)
      if not part:
        abort(404)
      result = dict(frames=list(scenes(part)))
    else:
      result = trace(summary(run, parts))
    response = jsonify(result)
    if request.accept_encodings['gzip'] and response.content_length > 2048:
      response.set_data(gzip.compress(response.get_data(), compresslevel=1))
      response.headers['Content-Encoding'] = 'gzip'
    response.vary.add('Accept-Encoding')
    response.cache_control.no_store = True
    check()
    return response

  # A browser may probe, seek and then request the rest in separate HTTP
  # requests. Keep only the current and adjacent MP4 open, already unlinked.
  clips = OrderedDict()
  clip_lock = Lock()

  @app.get('/ragepilot/drives/<run>/<part>.mp4')
  def drive_video(run, part):
    check()
    if (run, part) == ('replay', 'signs'):
      if not SIGN_REPLAY.is_file():
        abort(404)
      return send_file(SIGN_REPLAY, mimetype='video/mp4', conditional=True)
    with clip_lock:
      item = read_part(part)
      if not item or item['run'] != run:
        abort(404)
      if 'sample' in request.args:
        layout = request.args['sample']
        video = sample_video(item, layout)
        if not video or not next(scenes(item), None):
          abort(404)
        check()
        return send_file(video, mimetype='video/mp4', as_attachment=True, download_name=f'RagePilot-{layout}.mp4')
      tag = f"{run}-{part}-{item['revision']}"
      if tag not in clips:
        check()
        preview = dashcam.ROOT / ('review-' + secrets.token_hex(8) + '.mp4')
        try:
          dashcam.export([item], 0, item['frames'], preview, faststart=True)
          check()
          clips[tag] = preview.open('rb')
          if len(clips) > 2:
            clips.popitem(last=False)[1].close()
        except (ValueError, OSError):
          return jsonify(error='Recording unavailable. Refresh Drives.'), 503
        finally:
          preview.unlink(missing_ok=True)
      check()
      clips.move_to_end(tag)
      # Reopen the anonymous file on Linux so each range has an independent
      # cursor. An active response survives eviction. Transfer outside the lock.
      return send_file(f'/proc/self/fd/{clips[tag].fileno()}', mimetype='video/mp4',
                       download_name=f'road-{part}.mp4', etag=tag, last_modified=item['start'])
