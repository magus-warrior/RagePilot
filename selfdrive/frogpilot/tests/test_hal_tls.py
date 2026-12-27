import json
from datetime import datetime, timedelta, timezone
from ipaddress import IPv4Address
from unittest.mock import patch

from cryptography import x509
from cryptography.hazmat.primitives import serialization
from cryptography.x509.oid import ExtendedKeyUsageOID
from openpilot.selfdrive.frogpilot.fleetmanager.hal_tls import credentials, setup_app, voice_app

ADDRESS = '192.168.1.29'
BASE = f'https://{ADDRESS}:8443'


def test_setup_and_rotation(tmp_path):
  now = datetime.now(timezone.utc)
  root, path = credentials(tmp_path, ADDRESS, now)
  original = path.read_bytes()
  assert all(file.stat().st_mode & 0o077 == 0 for file in tmp_path.iterdir())
  setup = setup_app(ADDRESS, root).test_client()
  page = setup.get('/').data
  assert b'iPhone' in page and b'Android' in page and b'<svg' in page and BASE.encode() in page
  assert setup.get('/RagePilot-Hal.cer').data == root.public_bytes(serialization.Encoding.DER)
  for url in ('/authority.pem', '/server.pem', '/static/authority.pem', '/hal'):
    assert setup.get(url).status_code == 404
  assert credentials(tmp_path, ADDRESS, now)[0] == root
  assert path.read_bytes() == original
  assert credentials(tmp_path, ADDRESS, now + timedelta(days=155))[0] == root
  assert path.read_bytes() != original
  other = '10.1.1.5'
  assert credentials(tmp_path, other, now + timedelta(days=156))[0] == root
  leaf = x509.load_pem_x509_certificate(path.read_bytes())
  leaf.verify_directly_issued_by(root)
  assert leaf.extensions.get_extension_for_class(x509.SubjectAlternativeName).value.get_values_for_type(x509.IPAddress) == [IPv4Address(other)]
  assert ExtendedKeyUsageOID.SERVER_AUTH in leaf.extensions.get_extension_for_class(x509.ExtendedKeyUsage).value


def test_screenless_mdns_certificate_follows_hotspot(tmp_path):
  now = datetime.now(timezone.utc)
  root, path = credentials(tmp_path, ADDRESS, now)
  for ip in (ADDRESS, '172.20.10.4'):
    assert credentials(tmp_path, ip, now, 'comma-test.local')[0] == root
    leaf = x509.load_pem_x509_certificate(path.read_bytes())
    leaf.verify_directly_issued_by(root)
    names = leaf.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
    assert x509.IPAddress(IPv4Address(ip)) in names and x509.DNSName('comma-test.local') in names


def test_phone_routes():
  client = voice_app(ADDRESS).test_client()
  cockpit = client.get('/', base_url=BASE)
  assert b'hal-orb' in cockpit.data and b'/static/hal.js' in cockpit.data
  assert b'/hal/overlay' not in cockpit.data
  assert "frame-ancestors 'none'" in cockpit.headers['Content-Security-Policy']
  assert "frame-ancestors 'none'" in client.get('/hal', base_url=BASE).headers['Content-Security-Policy']
  assert client.get('/hal', base_url='https://example.com').status_code == 400
  assert client.get('/hal/question', base_url=BASE).status_code == 405
  assert client.get('/tools', base_url=BASE).location == f'http://{ADDRESS}:8082/tools'
  assert client.post('/tools', base_url=BASE).status_code == 405
  with patch('requests.Session.request') as relay:
    def post(**kwargs):
      return client.post('/hal/question', base_url=BASE, json=dict(id='f'*32, **kwargs))
    for invalid in [dict(answer=True), dict(path='/reboot_device'), dict(clear=True,answer=False)]:
      assert post(**invalid).status_code == 400
    relay.assert_not_called()
    relay.return_value.status_code = 200
    relay.return_value.content = b'{"active":true}'
    assert post(path='/tools').json['active']
    assert post().json['active']
    assert post(clear=True).json['active']
    assert relay.call_count == 3


def test_secure_cockpit():
  client = voice_app(ADDRESS).test_client()
  def get(path):
    return client.get(path, base_url=BASE)

  assert b'cockpit.webmanifest' in get('/').data
  assert get('/sw.js').status_code == 200
  manifest = json.loads(get('/static/cockpit.webmanifest').data)
  assert manifest['display'] == 'standalone' and manifest['start_url'] == '/'
  for icon in manifest['icons']:
    assert get(icon['src']).data.startswith(b'\x89PNG')
  assert get('/reboot_device').status_code == 404
  url = '/ragepilot/model-reboot'
  with patch('requests.Session.request') as relay:
    def post(body, origin=BASE):
      return client.post(url, base_url=BASE, json=body, headers={'Origin': origin})

    assert post({'model': 'new'}, 'https://example.com').status_code == 403
    assert client.post('/ragepilot/models', base_url=BASE, json={'model': 'new'}).status_code == 405
    for body in ({'cancelDevice': True}, {'cancel': False}, {'model': 'new', 'cancel': True}):
      assert post(body).status_code == 400
    relay.assert_not_called()
    relay.return_value.status_code = 200
    relay.return_value.content = b'{"pending":true}'
    assert post({'model': 'new'}).json['pending']
    assert relay.call_args.args == ('POST', 'http://127.0.0.1:8082' + url)
    assert relay.call_args.kwargs['json'] == {'model': 'new'}
    assert post({'cancel': True}).status_code == 200
    for path in ('health', 'models', 'controls', 'model-reboot', 'trips'):
      assert get('/ragepilot/' + path).status_code == 200
