"""Paired HAL window requests. Only the parked job service can move a window."""
import re
import secrets

import requests
from flask import jsonify, request
from itsdangerous import BadSignature, URLSafeTimedSerializer

from .protocol import names
from .server import TOKEN_PATH

TARGETS = {
  'all': ('all', 'all four windows'), 'front': ('front', 'both front windows'), 'rear': ('rear', 'both rear windows'),
  'driver': ('front_left', 'driver window'), 'passenger': ('front_right', 'front passenger window'),
  'rear driver': ('rear_left', 'rear driver window'), 'rear passenger': ('rear_right', 'rear passenger window'),
}
SMALL = 'zero one two three four five six seven eight nine ten eleven twelve thirteen fourteen fifteen sixteen seventeen eighteen nineteen'.split()
TENS = 'zero ten twenty thirty forty fifty sixty seventy eighty ninety'.split()


def percent(value):
  if value in ('half', 'halfway', 'half way'):
    return 50
  if value in ('full', 'fully', 'all way'):
    return 100
  match = re.fullmatch(r'(.+?) *(?:%| percent)', value)
  if match:
    word = match[1]
    if re.fullmatch(r'[0-9]{1,3}', word) and int(word) <= 100:
      return int(word)
    if word == 'one hundred':
      return 100
    if word in SMALL:
      return SMALL.index(word)
    parts = re.split('[ -]', word)
    if parts[0] in TENS[2:] and (len(parts) == 1 or (len(parts) == 2 and parts[1] in SMALL[1:10])):
      return 10*TENS.index(parts[0]) + (SMALL.index(parts[1]) if len(parts) == 2 else 0)
  raise ValueError('Use half or a whole percentage from zero to 100.')


def parse(text):
  if not isinstance(text, str) or len(text) > 120:
    raise ValueError('Say one window command.')
  q = ' '.join(text.lower().strip(' .!?').split())
  q = re.sub(r'^hey hall?[, ]+','', q).replace("’", "'").replace("'s", "")
  q = re.sub(r'\b(?:the|my) ', '', q).replace('back', 'rear')
  q = re.sub(r'^roll (.+) (up|down)\b', r'\2 \1', q)
  q = re.sub(r'^roll (up|down) ', r'\1 ', q)
  q = re.sub(r'^((?!(?:lower|raise|open|close|up|down)\b).+?) (up|down)\b', r'\2 \1', q)
  action, _, target = q.partition(' ')
  if action not in ('lower','raise','open','close','down','up') or (not target and action not in ('lower','raise')):
    raise ValueError('Say lower or raise and name a window.')
  amount = 100
  match = re.fullmatch(r'(.*?)(?: to)? (half(?: ?way)?|all way|full|fully|(?:[0-9]{1,3}|(?:twenty|thirty|forty|fifty|sixty|seventy|eighty|ninety|one)[ -][a-z]+|[a-z]+)(?:%| percent))', target)
  if match:
    target, value = match.groups()
    amount = percent(value)
  target = re.sub(r' windows?$', '', target)
  if target in ('windows','all four','all 4',''):
    target = 'all'
  target = re.sub(r' side$', '', target).replace('left','driver').replace('right','passenger')
  target = re.sub(r'^(driver|passenger) (rear|front)$', r'\2 \1', target).removeprefix('front ')
  if target not in TARGETS:
    raise ValueError('Name driver, passenger, rear driver, rear passenger, front, rear or all windows.')
  window, label = TARGETS[target]
  opening = amount if action in ('lower','open','down') else 100-amount
  command = {'window':window, 'action':'position' if 0 < opening < 100 else 'down' if opening else 'up'}
  if command['action'] == 'position':
    command['open_percent'] = opening
    return command, f'Close {label} first, then reopen to about {opening}%.'
  return command, ('Fully open ' if opening else 'Fully close ') + label + '.'


def register(app, paired):
  signer = URLSafeTimedSerializer(secrets.token_bytes(32), salt='parked-window')

  def call(path, data=None):
    with requests.Session() as client:
      client.trust_env = False
      response = client.request('GET' if data is None else 'POST', 'http://127.0.0.1:8766/v1/' + path,
                                headers={'Authorization':'Bearer ' + TOKEN_PATH.read_text().strip()},
                                json=data, timeout=2, allow_redirects=False)
      result = response.json()
      if not response.ok:
        raise ValueError(result.get('error', 'Window request rejected.'))
      return result

  @app.post('/hal/windows')
  def hal_windows():
    if not request.is_secure or request.headers.get('Origin') != request.host_url.rstrip('/') or not paired():
      return jsonify(error='Use the paired HTTPS phone.'), 403
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or len(data) != 1 or (request.content_length or 0) > 512:
      return jsonify(error='Invalid window request.'), 400
    try:
      if data == {'stop': True}:
        return jsonify(call('stop', {}))
      if isinstance(data.get('job'), str) and re.fullmatch('[0-9a-f]{32}', data['job']):
        job = call('jobs/' + data['job'])
        return jsonify(status=job['status'], error=job.get('error'))
      if 'phrase' in data:
        command, label = parse(data['phrase'])
        state = call('windows')
        v = state['vehicle']
        if not (v.get('fresh') and v.get('gear') == 'park' and abs(v.get('speed', 1)) < .01 and not v.get('controls_active', True)):
          raise ValueError('Stop in Park with driving controls off.')
        if state['active_job']:
          raise ValueError('Window job already active.')
        if 'open_percent' in command and not set(names(command['window'])) <= set(state['calibration']):
          raise ValueError('Window calibration required.')
        return jsonify(label=label, ticket=signer.dumps([command, secrets.token_hex(16)]))
      if isinstance(data.get('clear'), str):
        command, key = signer.loads(data['clear'], max_age=30)
        job = call('window-jobs', {'commands':[command], 'confirm_clear':True, 'request_id':key})
        return jsonify(job=job['id'])
      raise ValueError('Invalid window request.')
    except BadSignature:
      return jsonify(error='Request expired. Ask again.'), 400
    except (OSError, requests.RequestException):
      return jsonify(error='Window service unavailable.'), 409
    except ValueError as error:
      return jsonify(error=str(error)), 400
