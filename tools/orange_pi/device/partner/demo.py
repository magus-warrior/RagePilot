"""One-shot local demonstration using a generated qRoad preview and disposable TLS."""

import asyncio
import json
import os
import signal
from pathlib import Path

from partner.simulation import produce
from tests.fixture import fixture
from tests.service import ROOT, laboratory

HERE = Path(__file__).resolve().parent
PORT = 8787
HEADERS = {
    'Cache-Control': 'no-store',
    'Content-Security-Policy': "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'",
    'Referrer-Policy': 'no-referrer',
    'X-Content-Type-Options': 'nosniff',
}


class Feed:
    def __init__(self):
        self.queue = asyncio.Queue(maxsize=4)

    def observation(self, packet):
        if self.queue.qsize() < 2:
            self.queue.put_nowait(packet)

    async def video(self, fid, stamp, packet):
        await asyncio.wait_for(self.queue.put(packet), 0.2)

    async def drain(self, response):
        while packet := await self.queue.get():
            await asyncio.wait_for(response.write(packet), 0.4)


async def run(root, backend, port=PORT, ready=None):
    from aiohttp import web

    if backend not in ('cpu', 'int8'):
        raise ValueError('Install a vision release to run the demo')
    done = asyncio.Event()
    started = False
    address = None
    resources = {
        '/': (
            'text/html',
            (HERE / 'demo.html')
            .read_bytes()
            .replace(b'$BACKEND', b'RK3588 INT8' if backend == 'int8' else b'CPU FP16'),
        ),
        '/demo.css': ('text/css', (HERE / 'demo.css').read_bytes()),
        '/demo.js': ('application/javascript', (HERE / 'demo.js').read_bytes()),
        '/apex-vision.js': ('application/javascript', (HERE / 'apex-vision.js').read_bytes()),
    }

    def local(request):
        if (
            request.remote != '127.0.0.1'
            or request.headers.getall('Host', []) not in ([address], [f'localhost:{port}'])
            or (request.path != '/' and request.query_string)
        ):
            raise web.HTTPForbidden()

    async def asset(request):
        local(request)
        kind, data = resources[request.path]
        return web.Response(body=data, content_type=kind, headers=HEADERS)

    async def stream(request):
        nonlocal started
        local(request)
        if (
            request.headers.getall('Origin', []) != ['http://' + request.headers['Host']]
            or request.headers.getall('X-Apex-Demo', []) != ['1']
            or request.can_read_body
        ):
            raise web.HTTPForbidden()
        if started:
            raise web.HTTPConflict()
        started = True
        try:
            async with asyncio.timeout(60):
                packets = await asyncio.to_thread(lambda: list(fixture(False, 40, root=root)))
                async with laboratory(root, backend=backend) as lab:
                    response = web.StreamResponse(
                        headers={**HEADERS, 'Content-Type': 'application/octet-stream'}
                    )
                    await response.prepare(request)
                    feed = Feed()
                    async with asyncio.TaskGroup() as jobs:
                        jobs.create_task(feed.drain(response))
                        _, _, _, stats, _ = await produce(lab, packets, feed)
                        await feed.queue.put(None)
                    await response.write_eof()
                    print(
                        'Preview complete. Matched observations',
                        stats['matched'],
                        'subscriptions',
                        stats['subscriptions'],
                        flush=True,
                    )
                    return response
        finally:
            done.set()

    app = web.Application(client_max_size=1)
    for path in resources:
        app.router.add_get(path, asset, allow_head=False)
    app.router.add_post('/stream', stream)
    runner = web.AppRunner(app, access_log=None, shutdown_timeout=2, max_field_size=2048, max_line_size=2048)
    await runner.setup()
    try:
        site = web.TCPSite(runner, '127.0.0.1', port, backlog=4)
        await site.start()
        port = runner.addresses[0][1]
        address = f'127.0.0.1:{port}'
        if ready is not None:
            ready.set_result(address)
        else:
            print(
                f'Open http://{address}/ via your SSH tunnel. Waiting up to two minutes for one demo.',
                flush=True,
            )
            for sig in (signal.SIGINT, signal.SIGTERM):
                asyncio.get_running_loop().add_signal_handler(sig, done.set)
        try:
            await asyncio.wait_for(done.wait(), 120)
        except TimeoutError:
            if started:
                await asyncio.wait_for(done.wait(), 65)
    finally:
        await runner.cleanup()


if __name__ == '__main__':
    os.umask(0o077)
    from setup.boot import prepare

    prepare()
    asyncio.run(run(ROOT, json.loads((ROOT / 'manifest.json').read_text())['backend']))
