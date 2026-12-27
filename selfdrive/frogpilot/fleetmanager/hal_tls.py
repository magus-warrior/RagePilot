"""Wi-Fi phone setup and HTTPS for Hal and the allowlisted cockpit routes."""
from datetime import datetime, timedelta, timezone
from ipaddress import IPv4Address, IPv4Network
import os
from pathlib import Path
import socket
import ssl
from threading import Thread
import time

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID
from flask import Flask, Response, abort, redirect, render_template, request
import psutil
import requests
from werkzeug.serving import make_server

from openpilot.selfdrive.frogpilot.fleetmanager.cruise import register as register_cruise
from openpilot.selfdrive.frogpilot.fleetmanager.hal import PAGES, cruise_units
from openpilot.third_party.qrcode.qrcodegen import QrCode

STORE = Path('/data/ragepilot-hal')
NETWORKS = tuple(map(IPv4Network, ['10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16']))
PEM = serialization.Encoding.PEM


def wifi_ip():
  for interface in psutil.net_if_addrs().get('wlan0', []):
    if interface.family == socket.AF_INET and any(IPv4Address(interface.address) in net for net in NETWORKS):
      return interface.address
  return None


def save(path, contents):
  temp = path.with_suffix('.tmp')
  with temp.open('wb') as f:
    os.fchmod(f.fileno(), 0o600)
    f.write(contents)
  temp.replace(path)


def bundle(key, cert):
  return cert.public_bytes(PEM) + key.private_bytes(PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption())


def issue(name, key, now, days, issuer=None, address=None, hostname=None):
  ca = issuer is None
  subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, name)])
  signer, parent = (key, subject) if ca else issuer
  builder = (x509.CertificateBuilder().subject_name(subject).issuer_name(parent).public_key(key.public_key())
             .serial_number(x509.random_serial_number()).not_valid_before(now - timedelta(days=1))
             .not_valid_after(now + timedelta(days=days))
             .add_extension(x509.BasicConstraints(ca=ca, path_length=0 if ca else None), critical=True)
             .add_extension(x509.KeyUsage(not ca, False, False, False, False, ca, ca, False, False), critical=True)
             .add_extension(x509.SubjectKeyIdentifier.from_public_key(key.public_key()), critical=False)
             .add_extension(x509.AuthorityKeyIdentifier.from_issuer_public_key(signer.public_key()), critical=False))
  if not ca:
    names = [x509.IPAddress(IPv4Address(address))]
    if hostname:
      names.append(x509.DNSName(hostname))
    builder = (builder.add_extension(x509.SubjectAlternativeName(names), critical=False)
               .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False))
  return builder.sign(signer, hashes.SHA256())


def credentials(directory, address, now, hostname=None):
  directory.mkdir(mode=0o700, exist_ok=True)
  directory.chmod(0o700)
  root = directory / 'authority.pem'
  server = directory / 'server.pem'
  if not root.exists():
    key = ec.generate_private_key(ec.SECP256R1())
    cert = issue('RagePilot Hal ' + os.urandom(4).hex(), key, now, 3650)
    save(root, bundle(key, cert))
  root_data = root.read_bytes()
  cert = x509.load_pem_x509_certificate(root_data)
  if not cert.not_valid_before_utc <= now < cert.not_valid_after_utc:
    raise ValueError('Check device clock and Hal authority expiry')
  if server.exists():
    leaf = x509.load_pem_x509_certificate(server.read_bytes())
    names = leaf.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
    if (leaf.issuer == cert.subject and x509.IPAddress(IPv4Address(address)) in names
        and (not hostname or x509.DNSName(hostname) in names)
        and leaf.not_valid_before_utc <= now < leaf.not_valid_after_utc - timedelta(days=30)):
      return cert, server
  signer = serialization.load_pem_private_key(root_data, password=None)
  key = ec.generate_private_key(ec.SECP256R1())
  save(server, bundle(key, issue(address, key, now, 180, (signer, cert.subject), address, hostname)))
  return cert, server


def setup_app(address, cert, screenless=False):
  app = Flask(__name__, static_folder=None)
  qr = QrCode.encode_text(f'http://{address}:8083/', QrCode.Ecc.MEDIUM)
  size = qr.get_size()
  pixels = ''.join(f'M{x} {y}h1v1h-1z' for y in range(size) for x in range(size) if qr.get_module(x, y))

  @app.get('/')
  def setup():
    return Response(render_template('hal_setup.html', screenless=screenless, address=address, size=size+8, pixels=pixels,
                                    digest=cert.fingerprint(hashes.SHA256()).hex(':').upper()),
                    headers={'Cache-Control': 'no-store', 'Content-Security-Policy': "default-src 'none'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'"})

  @app.get('/RagePilot-Hal.cer')
  def download():
    return Response(cert.public_bytes(serialization.Encoding.DER), mimetype='application/x-x509-ca-cert',
                    headers={'Cache-Control': 'no-store', 'Content-Disposition': 'attachment; filename="RagePilot-Hal.cer"'})

  return app


def voice_app(address):
  app = Flask(__name__)
  class CockpitRequest(app.request_class):
    @property
    def max_content_length(self):
      return 16384 if self.path == '/dashcam' else 512

  app.request_class = CockpitRequest
  register_cruise(app, address, STORE)

  @app.before_request
  def check_host():
    if request.host != f'{address}:8443':
      abort(400)

  @app.after_request
  def headers(response):
    response.headers['Permissions-Policy'] = 'microphone=(self), camera=()'
    response.headers['Content-Security-Policy'] = "default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; form-action 'none'; object-src 'none'"
    if request.path == '/dashcam':
      response.headers['Content-Security-Policy'] += "; media-src 'self' blob:"
    response.headers['Cache-Control'] = 'no-store'
    return response

  @app.get('/')
  def cockpit():
    return render_template('index.html', cruise_units=cruise_units())

  @app.get('/sw.js')
  def worker():
    return app.send_static_file('cockpit-sw.js')

  @app.get('/ragepilot/health')
  @app.get('/ragepilot/models')
  @app.get('/ragepilot/trips')
  @app.route('/ragepilot/controls', methods=['GET', 'POST'])
  @app.route('/ragepilot/model-reboot', methods=['GET', 'POST'])
  def cockpit_data():
    # Preserve the existing Fleet Manager as the sole settings/reboot owner.
    # No passthrough of arbitrary paths, user headers or device reboot requests.
    data = None
    if request.method == 'POST':
      if request.headers.get('Origin') != f'https://{address}:8443' or not request.is_json:
        abort(403)
      data = request.get_json(silent=True)
      if not isinstance(data, dict) or len(data) != 1:
        abort(400)
      if request.path.endswith('/model-reboot') and not (isinstance(data.get('model'), str) or data.get('cancel') is True):
        abort(400)
    with requests.Session() as session:
      session.trust_env = False
      try:
        result = session.request(request.method, 'http://127.0.0.1:8082' + request.path,
                                 json=data, headers={'Origin': 'http://127.0.0.1:8082'}, timeout=3, allow_redirects=False)
      except requests.RequestException:
        abort(503)
    return Response(result.content, status=result.status_code, mimetype='application/json')

  @app.get('/hal')
  def hal():
    return render_template('hal.html', cruise_units=cruise_units())

  @app.get('/tools')
  @app.get('/diagnostics')
  def fleet_page():
    return redirect(f'http://{address}:8082{request.path}')

  @app.get('/hal/status')
  @app.post('/hal/question')
  def relay():
    # The upstream treats loopback as the dashboard. Never forward answers,
    # arbitrary requests, phone headers, or the dashboard-only GET endpoint.
    data = None
    if request.method == 'POST':
      data = request.get_json()
      if not isinstance(data, dict) or not isinstance(data.get('id'), str) or len(data['id']) != 32:
        abort(400)
      if not (set(data) == {'id'} or (set(data) == {'id', 'clear'} and data['clear'] is True)
              or (set(data) == {'id', 'path'} and isinstance(data['path'], str) and data['path'] in PAGES)):
        abort(400)
    with requests.Session() as session:
      session.trust_env = False
      try:
        result = session.request(request.method, 'http://127.0.0.1:8082' + request.path, json=data,
                                 timeout=3, allow_redirects=False)
      except requests.RequestException:
        abort(503)
    return Response(result.content, status=result.status_code, mimetype='application/json')

  return app


def main():
  from openpilot.selfdrive.frogpilot.fleetmanager.dashcam import worker
  Thread(target=worker, daemon=True).start()
  while True:
    address = wifi_ip()
    now = datetime.now(timezone.utc)
    if not address or now.year < 2026:
      time.sleep(10)
      continue
    cert, server = credentials(STORE, address, now)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(server)
    with make_server(address, 8083, setup_app(address, cert), threaded=True) as setup, \
         make_server(address, 8443, voice_app(address), threaded=True, ssl_context=context) as voice:
      for listener in (setup, voice):
        Thread(target=listener.serve_forever, daemon=True).start()
      try:
        while wifi_ip() == address:
          time.sleep(15)
          if datetime.now(timezone.utc) - now >= timedelta(days=1):
            break
      finally:
        setup.shutdown()
        voice.shutdown()


if __name__ == '__main__':
  main()
