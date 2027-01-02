"""Private, frame-accurate road replay over local HTTPS, SSH forwarding or direct HDMI."""

import argparse
import asyncio
import json
import logging
import os
import signal
import socket
import struct
import subprocess
import sys
from ipaddress import ip_address
from pathlib import Path

from partner.clip import CLASSES, Clip, protect
from setup.identity import STATE, Claims, tls_context
from vision.ipc import ROOT

HERE = Path(__file__).resolve().parent
PORT = 8788
RUNTIME = Path('/run/user') / str(os.getuid()) / 'ragepilot-replay'
COOKIE = '__Host-apex_replay'
RULES = {
    'Cache-Control': 'no-store, private',
    'Content-Security-Policy': "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' blob: data:; base-uri 'none'; form-action 'none'; frame-ancestors 'none'",
    'X-Content-Type-Options': 'nosniff',
    'Referrer-Policy': 'no-referrer',
    'Cross-Origin-Resource-Policy': 'same-origin',
}


def presentation():
    from setup.links import listeners

    options = [(dev, ip) for (dev, ip), role in listeners().items() if role == 'ethernet' and ip.version == 4]
    if len(options) != 1:
        raise ValueError('A single verified Ethernet address is required for viewing over LAN')
    return options[0]


async def serve(clip, lan, port=PORT, ready=None, limit=1800, viewer=None):
    from aiohttp import web

    from setup.server import bound_socket

    done = asyncio.Event()
    claims = Claims()
    network = None
    locked = lan and viewer is None
    hostname = socket.gethostname() + '.local'
    fingerprint = None
    if lan:
        device, address = presentation()
        network = address.network
        if viewer is not None and (
            viewer not in network
            or viewer in (address.ip, network.network_address, network.broadcast_address)
        ):
            raise ValueError('Select the laptop IPv4 address on this Ethernet subnet, distinct from the Pi')
        context, fingerprint = tls_context(STATE, hostname, [address.ip])
        sock = bound_socket(device, address, port)
        names = {hostname, str(address.ip)}
        protocol = 'https'
    else:
        context = None
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('127.0.0.1', port))
        sock.setblocking(False)
        names = {'127.0.0.1', 'localhost'}
        protocol = 'http'
    ip, actual_port = sock.getsockname()[:2]
    url = f'{protocol}://{ip}:{actual_port}/'
    hosts = {f'{name}:{actual_port}' for name in names}
    assets = {
        '/': ('player.html', 'text/html'),
        '/player.js': ('player.js', 'application/javascript'),
        '/player.css': ('player.css', 'text/css'),
    }

    async def local_code(reader, writer):
        try:
            _, uid, _ = struct.unpack(
                '3i', writer.get_extra_info('socket').getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
            )
            if uid != os.getuid():
                return
            value = {'url': url, 'fingerprint': fingerprint, 'code': claims.open()}
            writer.write(json.dumps(value).encode() + b'\n')
            await asyncio.wait_for(writer.drain(), 1)
        finally:
            writer.close()

    def answer(payload, status=200):
        return web.json_response(payload, status=status, headers=RULES)

    async def route(req):
        hosts_seen = req.headers.getall('Host', [])
        if len(hosts_seen) != 1 or hosts_seen[0] not in hosts or not req.remote:
            raise web.HTTPForbidden()
        if lan:
            if not req.secure or ip_address(req.remote) not in network:
                raise web.HTTPForbidden()
            if viewer is not None and ip_address(req.remote) not in (viewer, address.ip):
                return web.Response(
                    status=403, text='Open this recording on the laptop connected to the Pi.', headers=RULES
                )
        elif req.remote != '127.0.0.1':
            raise web.HTTPForbidden()
        origin = f'{protocol}://{hosts_seen[0]}'
        if (
            req.headers.getall('Origin', [origin]) != [origin]
            or req.headers.get('Sec-Fetch-Site', 'same-origin') == 'cross-site'
            and req.path != '/'
        ):
            raise web.HTTPForbidden()
        if req.method == 'GET' and req.path in assets:
            name, ct = assets[req.path]
            return web.Response(
                body=(HERE / name).read_bytes(), content_type=ct, charset='utf-8', headers=RULES
            )
        if req.query_string or req.headers.get('X-Apex-Replay') != '1':
            raise web.HTTPForbidden()
        if req.method == 'POST':
            if req.headers.getall('Origin', []) != [origin] or 'Content-Encoding' in req.headers:
                raise web.HTTPForbidden()
            if locked and req.path == '/unlock':
                if not req.content_length or req.content_length > 48 or req.content_type != 'text/plain':
                    raise web.HTTPBadRequest()
                async with asyncio.timeout(3):
                    code = await req.read()
                token = claims.exchange(code.decode('ascii', errors='replace').strip())
                if not token:
                    return answer(
                        {'error': 'That code is invalid or expired. Get a new code on the Pi.'}, 403
                    )
                response = answer({'ok': True})
                response.set_cookie(
                    COOKIE, token, secure=True, httponly=True, path='/', samesite='Strict', max_age=600
                )
                return response
            if req.path == '/lock' and claims.valid(req.cookies.get(COOKIE)):
                claims.logout()
                response = answer({'ok': True})
                response.del_cookie(COOKIE, path='/', secure=True, httponly=True, samesite='Strict')
                return response
            raise web.HTTPForbidden()
        if req.method != 'GET' or req.can_read_body:
            raise web.HTTPForbidden()
        if locked and not claims.valid(req.cookies.get(COOKIE)):
            return answer({'locked': True}, 401)
        if req.path == '/info' or req.path.startswith('/more/'):
            key = '0' if req.path == '/info' else req.path[6:]
            if not key.isascii() or not key.isdigit() or len(key) > 4 or int(key) > len(clip.frames):
                raise web.HTTPNotFound()
            offset = int(key)
            return answer(
                {
                    'ready': clip.finished,
                    'fps': 20,
                    'backend': clip.backend,
                    'lan': locked,
                    'expires': int(claims.until - claims.clock()) if locked else None,
                    'classes': CLASSES,
                    'count': clip.count,
                    'total': len(clip.frames),
                    'start': clip.start,
                    'offset': offset,
                    'frames': [v[0] for v in clip.frames[offset:]],
                }
            )
        if req.path.startswith('/frame/'):
            key = req.path[7:]
            if key.isascii() and key.isdigit() and len(key) <= 4 and 0 <= int(key) < len(clip.frames):
                return web.Response(body=clip.frames[int(key)][1], content_type='image/jpeg', headers=RULES)
        raise web.HTTPNotFound()

    logging.getLogger('aiohttp.server').disabled = True
    app = web.Application(client_max_size=128)
    app.router.add_route('*', '/{path:.*}', route)
    runner = web.AppRunner(app, access_log=None, shutdown_timeout=2, max_field_size=4096, max_line_size=4096)
    terminal = None
    await runner.setup()
    code_path = RUNTIME / 'view.sock'
    try:
        await web.SockSite(runner, sock, ssl_context=context, backlog=12).start()
        if locked:
            RUNTIME.mkdir(mode=0o700, exist_ok=True)
            if RUNTIME.is_symlink() or RUNTIME.stat().st_uid != os.getuid() or RUNTIME.stat().st_mode & 0o077:
                raise ValueError('Expected private run directory')
            code_path.unlink(missing_ok=True)
            terminal = await asyncio.start_unix_server(local_code, code_path)
        print(
            'Road replay at',
            url,
            '· one local viewer'
            if viewer
            else '· private access code required'
            if lan
            else '· SSH forward only',
            flush=True,
        )
        if fingerprint and ready is None:
            print('Verify server SHA-256', fingerprint, flush=True)
        if ready is not None:
            ready.set_result((url, done))
        else:
            for sig in (signal.SIGINT, signal.SIGTERM):
                asyncio.get_running_loop().add_signal_handler(sig, done.set)
        try:
            await asyncio.wait_for(done.wait(), limit)
        except TimeoutError:
            pass
    finally:
        if terminal:
            terminal.close()
            await terminal.wait_closed()
            code_path.unlink(missing_ok=True)
        await runner.cleanup()
        sock.close()


def hdmi_available():
    if not Path('/usr/bin/mpv').is_file() or not os.access('/dev/dri/card0', os.R_OK | os.W_OK):
        raise ValueError('mpv and display access required')
    if Path('/sys/class/drm/card0-HDMI-A-1/status').read_text().strip() != 'connected':
        raise ValueError('HDMI display absent')
    state = subprocess.check_output(
        ['/usr/bin/systemctl', 'show', 'display-manager', '-p', 'ActiveState', '--value'],
        text=True,
        timeout=3,
    ).strip()
    if state != 'inactive':
        raise ValueError('The login screen owns HDMI. Use the web player or enable headless mode first.')
    if os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'):
        raise ValueError('Close the desktop before using direct HDMI')


async def display(clip, test=False):
    if not test:
        hdmi_available()
    args = (
        ['--vo=null']
        if test
        else ['--vo=drm', '--drm-device=/dev/dri/card0', '--drm-connector=HDMI-A-1', '--fullscreen']
    )
    proc = await asyncio.create_subprocess_exec(
        '/usr/bin/mpv',
        '--no-config',
        '--no-audio',
        '--no-terminal',
        '--no-resume-playback',
        '--demuxer=lavf',
        '--demuxer-lavf-format=mjpeg',
        '--demuxer-lavf-o=framerate=20',
        *args,
        '-',
        stdin=asyncio.subprocess.PIPE,
    )
    try:
        for _, image in clip.frames:
            proc.stdin.write(image)
            await asyncio.wait_for(proc.stdin.drain(), 4)
        proc.stdin.close()
        if await asyncio.wait_for(proc.wait(), 12):
            raise RuntimeError('Unable to present HDMI video')
    finally:
        if proc.returncode is None:
            proc.kill()
            await proc.wait()


async def play(args):
    clip = Clip(args.backend, args.start * 20, args.seconds * 20)
    if args.hdmi:
        hdmi_available()
        await clip.prepare(args.path, burn=True)
        await display(clip)
        return
    async with asyncio.TaskGroup() as group:
        worker = group.create_task(clip.prepare(args.path))
        await serve(clip, args.lan or args.viewer is not None, limit=args.minutes * 60, viewer=args.viewer)
        if not worker.done():
            worker.cancel()


def main():
    protect()
    if (ROOT / 'manifest.json').is_file():
        from setup.boot import prepare

        prepare()
        backend = json.loads((ROOT / 'manifest.json').read_bytes())['backend']
    else:
        backend = 'int8'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--start', type=int, default=0, help='Starting second at the nominal 20 fps')
    parser.add_argument('--seconds', type=int, default=60, help='At most 60 seconds per run')
    parser.add_argument('--minutes', type=int, default=30, help='Local viewing window up to 120 minutes')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        '--viewer',
        type=ip_address,
        help='Serve HTTPS directly to one trusted laptop IPv4 address on Ethernet',
    )
    mode.add_argument(
        '--lan', action='store_true', help='Allow private, code-locked HTTPS access on the Ethernet subnet'
    )
    mode.add_argument('--hdmi', action='store_true', help='Direct DRM playback with no active desktop')
    args = parser.parse_args()
    if not (0 <= args.start <= 3600 and 1 <= args.seconds <= 60 and 1 <= args.minutes <= 120):
        parser.error('Invalid recording interval')
    args.backend = backend
    try:
        asyncio.run(play(args))
    except (ExceptionGroup, ValueError, RuntimeError, OSError) as e:
        if isinstance(e, ExceptionGroup):
            e = e.exceptions[0]
        print('Replay stopped:', str(e), file=sys.stderr)
        raise SystemExit(1) from None


if __name__ == '__main__':
    main()
