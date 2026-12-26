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


def test_phone_routes():
  client = voice_app(ADDRESS).test_client()
  assert client.get('/hal', base_url=BASE).status_code == 200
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
