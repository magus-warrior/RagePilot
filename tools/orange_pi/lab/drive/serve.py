"""Serve the private drive player and recorded studies from a single TLS listener."""
from pathlib import Path
import os
from ipaddress import IPv4Address
import ssl
from flask import Flask, request, send_file, abort, Response
from werkzeug.serving import make_server

app = Flask(__name__, static_folder=None)
host = str(IPv4Address(os.getenv('APEX_PREVIEW_HOST', '127.0.0.1')))
viewer = str(IPv4Address(os.getenv('APEX_PREVIEW_VIEWER', host)))
if not all(IPv4Address(x).is_private and not IPv4Address(x).is_unspecified for x in (host, viewer)):
    raise ValueError('Select explicit private addresses for host and viewer')
port = 8790
allowed = {host, viewer}
root = Path(os.getenv('APEX_DRIVE', Path(__file__).resolve().parent)).resolve()
replays = root.parent.parent
v5 = replays / 'v5'
clips = ('night', 'queue', 'traffic', 'rain', 'turn', 'cross', 'walk', 'rider')
pages = {'index.html', 'lab/', 'compare', 'review'}
files = {
    'index.html': root / 'index.html',
    'drive.js': root / 'drive.js',
    'lab/': v5 / 'code/index.html',
    'lab/viewer.js': v5 / 'code/viewer.js',
    'compare': root.parent / 'preview/compare.html',
    'review': replays / 'codex-review-0101/review.html',
}
for name in ('rider', 'turn', 'rain', 'queue'):
    files[name + '.json'] = root / (name + '.json')
# Both players already request absolute /<clip>/ URLs, so video has a single address.
for name in clips:
    for item in ('view.mp4', 'drive.json'):
        files[name + '/' + item] = v5 / name / item
    files[name + '/replay.html'] = v5 / 'code' / (name + '.html')
for path in files.values():
    if not path.is_file():
        raise FileNotFoundError(path)

back = '<a href="/" style="color:#72efcf;font-weight:600;text-decoration:none">← 3D player</a>'
def linked_page(name, old):
    with files[name].open('rb') as stream:
        original = stream.read() if name=='lab/' else stream.read(32768)
    if original.count(old) != 1:
        raise ValueError('Check return link for ' + name)
    return original.replace(old, back.encode(), 1)

library = linked_page('lab/', b'<div class="tag">Recorded drive \xc2\xb7 Offline analysis</div>')
review_head = linked_page('review', b'<small>Apex Vision &nbsp; / &nbsp; Road lab</small>')
def review_content():
    yield review_head
    with files['review'].open('rb') as stream:
        stream.seek(32768)
        while True:
            part = stream.read(128 * 1024)
            if not part:
                break
            yield part

@app.get('/')
@app.get('/<path:name>')
def page(name='index.html'):
    if request.host != f'{host}:{port}' or request.remote_addr not in allowed:
        abort(403)
    if name not in files:
        abort(404)
    if request.headers.get('Sec-Fetch-Site') == 'cross-site' and name not in pages:
        abort(403)
    if name in ('lab/', 'review'):
        result = Response(library if name == 'lab/' else review_content(), mimetype='text/html')
    else:
        result = send_file(files[name], conditional=True, etag=True, as_attachment=name.endswith('replay.html'))
    script = "'unsafe-inline'" if name in ('compare', 'review') else "'self'"
    result.headers.update({
        'Cache-Control': 'private, no-store',
        'Referrer-Policy': 'no-referrer',
        'Content-Security-Policy': ("default-src 'none'; img-src data:; media-src 'self'; connect-src 'self'; "
                                    f"script-src {script}; style-src 'unsafe-inline'; frame-ancestors 'none'; "
                                    "base-uri 'none'; form-action 'none'"),
        'Cross-Origin-Resource-Policy': 'same-origin',
        'X-Content-Type-Options': 'nosniff',
        'X-Frame-Options': 'DENY',
    })
    return result

if __name__ == '__main__':
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain('/data/ragepilot-hal/server.pem')
    make_server(host, port, app, threaded=True, ssl_context=tls).serve_forever()
