"""Read-only prototype. Access through an authenticated SSH forward."""

import html
import socket
import subprocess
import sys
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import gi

gi.require_version('NM', '1.0')
from gi.repository import NM

sys.path.insert(0, str(Path(__file__).resolve().parent))
from setup.nmclient import client as network_client

PORT = 8443


def snapshot():
    client = network_client()
    devices = client.get_devices()

    def link(driver):
        for dev in devices:
            if dev.get_driver() == driver:
                cfg = dev.get_ip4_config()
                ips = [a.get_address() for a in cfg.get_addresses()] if cfg else []
                return (
                    ('Cable detected' if dev.get_carrier() else 'No carrier')
                    + ' · '
                    + (', '.join(ips) or 'No IPv4 address')
                )
        return 'Disconnected'

    radio = next((d for d in devices if d.get_device_type() == NM.DeviceType.WIFI), None)
    wifi = (
        'No Wi-Fi adapter detected. Connect a supported USB Wi-Fi adapter or use Ethernet.'
        if radio is None
        else 'Adapter present · ' + radio.get_state().value_nick
    )
    sockets = subprocess.check_output(
        ['ss', '-Htn', 'state', 'established', 'sport = :48751'], timeout=2, text=True
    )
    connected = any('10.77.5.2:48751 ' in line and '10.77.5.1:' in line for line in sockets.splitlines())
    peer = 'TCP connected' if connected else 'No TCP connection'
    return [
        ('Ethernet', link('rk_gmac-dwmac')),
        ('Wi-Fi', wifi),
        ('Comma USB', link('cdc_ncm')),
        ('Receiver', peer + ' · Paired heartbeat unverified'),
        ('Perception', 'Offline tests only'),
    ]


class Page(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.headers.get_all('Host') != [f'127.0.0.1:{PORT}'] or self.path != '/':
            self.send_error(404)
            return
        try:
            rows = snapshot()
        except Exception:
            rows = [('Status unavailable', 'Check NetworkManager and refresh.')]
        body = (
            """<!doctype html><html lang=en><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>RagePilot · Connection</title><style>
body{background:#10191f;color:#eef6fa;font:18px/1.5 system-ui;max-width:34em;margin:6vh auto;padding:1em}
b,dt,a{color:#7aebcf}dt{padding-top:1em;border-top:1px solid #365059}
dd{margin:4px 0 1em}a{display:inline-block;padding:12px 0}
</style><b>RagePilot / Vision</b><h1>"""
            + html.escape(socket.gethostname())
            + """</h1><p>Read-only · Local access via SSH tunnel<br>http://127.0.0.1:8443/</p><dl>"""
            + ''.join(f'<dt>{key}</dt><dd>{html.escape(value)}</dd>' for key, value in rows)
            + '</dl><a href="/">Refresh status</a></html>'
        ).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header(
            'Content-Security-Policy', "default-src 'none'; style-src 'unsafe-inline'; frame-ancestors 'none'"
        )
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)


class LocalServer(HTTPServer):
    def get_request(self):
        conn, addr = super().get_request()
        conn.settimeout(3)
        return conn, addr


if __name__ == '__main__':
    LocalServer(('127.0.0.1', PORT), Page).serve_forever()
