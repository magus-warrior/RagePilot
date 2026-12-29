"""HTTPS cockpit on the current private Wi-Fi interface."""
from datetime import datetime, timezone
from ipaddress import IPv4Address, IPv4Network
import os
import socket
import ssl
import time
from threading import Thread

DISPLAY_KEYS = frozenset("""
  fresh onroad cockpit metric screen_style model max_cpu_temp_c cpu_percent memory_percent
  free_space_bytes free_space_percent model_ms frame_drop_percent recording recording_enabled
""".split())


def wifi_display(app, address, subnet, hostname=None):
  """Mark Wi-Fi requests internally. A Host header cannot select the local settings interface."""
  from werkzeug.wrappers import Response

  network_access = os.environ.get('RAGEPILOT_REQUIRE_PAIRING', '0') == '0'
  hosts = {f'{address}:8443'}
  if hostname:
    hosts.add(f'{hostname}:8443')

  def display(environ, start_response):
    if (environ.get('HTTP_HOST', '').lower() not in hosts or environ['wsgi.url_scheme'] != 'https' or
        IPv4Address(environ['REMOTE_ADDR']) not in subnet):
      return Response('Use the current Wi-Fi address.', status=403)(environ, start_response)
    # Set this only after checking the actual peer on the wlan0 HTTPS listener.
    environ['ragepilot.wifi'] = True
    environ['ragepilot.network_access'] = network_access
    return app(environ, start_response)
  return display


def serve(app):
  import psutil
  from werkzeug.serving import make_server
  from openpilot.selfdrive.frogpilot.fleetmanager import hal_tls

  def network():
    ip = hal_tls.wifi_ip()
    for interface in psutil.net_if_addrs().get('wlan0', ()):
      if ip and interface.address == ip and interface.netmask:
        return ip, IPv4Network((ip, interface.netmask), strict=False)
    return None

  while True:
    try:
      current = network()
      if current:
        address, subnet = current
        hostname = socket.gethostname().split('.')[0].lower() + '.local'
        cert, server = hal_tls.credentials(hal_tls.STORE, address, datetime.now(timezone.utc), hostname)
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(server)
        setup = hal_tls.setup_app(address, cert, screenless=True)
        with make_server(address, 8443, wifi_display(app, address, subnet, hostname), threaded=True, ssl_context=context) as web, \
             make_server(address, 8083, setup, threaded=True) as trust:
          for listener in (web, trust):
            Thread(target=listener.serve_forever, daemon=True).start()
          print(f'Wi-Fi display https://{hostname}:8443/ or https://{address}:8443/', flush=True)
          try:
            deadline = time.monotonic() + 86400
            while time.monotonic() < deadline and network() == current:
              time.sleep(3)
          finally:
            web.shutdown()
            trust.shutdown()
          continue
    except (OSError, ValueError, SystemExit) as e:
      print(f'Wi-Fi display unavailable, retrying: {e}', flush=True)
    time.sleep(3)
