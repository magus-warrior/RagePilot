"""Disposable paired preview, using actual MPP, inference, result link and Chromium H.264."""

import argparse
import asyncio
import json
import math
import secrets
import sys
from pathlib import Path

from partner.client import boottime_ns
from partner.simulation import produce
from tests.fixture import fixture
from tests.service import ROOT, laboratory

sys.path.append(str(ROOT / '.tools/lib/python3.11/site-packages'))
from playwright.async_api import async_playwright

PAGE = b"""<!doctype html><meta charset=utf-8><title>Apex Vision loopback</title>
<canvas width=526 height=330 id=live></canvas><canvas id=inset hidden></canvas>"""


async def demo(lab, packets, page, count, interrupt, immediate=True):
    path = '/' + secrets.token_hex(16)
    request = asyncio.Future()
    done = asyncio.Event()

    async def serve(reader, writer):
        try:
            raw = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), 2)
            url = raw.split(b' ')[1].decode('ascii')
            if url not in (path, path + '/stream'):
                writer.write(b'HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n')
                return
            headers = b'HTTP/1.1 200 OK\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Type: '
            if url == path:
                writer.write(headers + b'text/html\r\n\r\n' + PAGE)
            elif not request.done():
                writer.write(headers + b'application/octet-stream\r\n\r\n')
                request.set_result(writer)
                await done.wait()
            await writer.drain()
        except (TimeoutError, OSError, EOFError, ValueError, IndexError):
            pass
        finally:
            writer.close()

    server = await asyncio.start_server(serve, '127.0.0.1', 0, limit=4096)
    port = server.sockets[0].getsockname()[1]
    shown = []
    sources = {}

    def on_paint(fid):
        if fid not in sources:
            raise ValueError('Unknown painted frame')
        shown.append((boottime_ns() - sources.pop(fid)) / 1e6)

    def quantiles(values):
        ordered = sorted(values)
        return [round(ordered[math.ceil(q * len(ordered)) - 1], 2) for q in (0.5, 0.95, 0.99)]

    await page.expose_function('benchReport', on_paint)
    try:
        await page.goto(f'http://127.0.0.1:{port}{path}')
        await page.add_script_tag(path=ROOT / 'partner/apex-vision.js')
        await page.add_script_tag(path=ROOT / 'tests/dashboard_lab.js')
        browser = await asyncio.wait_for(request, 3)

        class Feed:
            def observation(self, packet):
                if not browser.is_closing() and browser.transport.get_write_buffer_size() <= 32768:
                    browser.write(packet)

            async def video(self, fid, stamp, packet):
                sources[fid] = stamp
                sources.pop(fid - 20, None)
                browser.write(packet)
                await asyncio.wait_for(browser.drain(), 0.1)

        fps, captured, receipt_ms, stats, peak = await produce(
            lab, packets, Feed(), count, interrupt, immediate
        )
        done.set()
        summary = await asyncio.wait_for(page.evaluate('window.report'), 5)
        summary.update(
            immediate=immediate,
            fps=round(fps, 3),
            browser_callbacks=len(shown),
            capture_to_browser_callback_ms=quantiles(shown),
            receipts=len(receipt_ms),
            receipt_ms=quantiles(receipt_ms),
            max_receipt_ms=round(max(receipt_ms), 3),
            metadata=captured,
            subscriber=dict(stats),
            max_temp=peak,
        )
        print(json.dumps(summary), flush=True)
        assert summary['frames'] == count and summary['cleared'] and summary['observations'] > 0
        assert summary['labels'] == summary['observations'] and len(shown) > 0 and 19.8 < fps < 20.2
        assert summary['observations'] <= stats['matched']
        if interrupt:
            assert stats['subscriptions'] >= 2 and summary['after_reconnect'] > 0
        return summary
    finally:
        done.set()
        server.close()
        await server.wait_closed()


async def main(args):
    packets = await asyncio.to_thread(lambda: list(fixture(False, 40, root=args.root)))
    async with async_playwright() as p:
        browser = await p.chromium.launch(
            executable_path='/usr/bin/chromium',
            chromium_sandbox=True,
            args=['--disable-gpu', '--disable-background-networking'],
        )
        try:
            page = await browser.new_page(viewport={'width': 526, 'height': 660})
            page.on('pageerror', lambda e: print('page error', str(e), flush=True))
            async with laboratory(args.root, backend=args.backend) as lab:
                await demo(lab, packets, page, args.frames, not args.uninterrupted, not args.piggyback)
        finally:
            await browser.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=200)
    parser.add_argument('--piggyback', action='store_true')
    parser.add_argument('--uninterrupted', action='store_true')
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--backend', choices=('cpu', 'int8'), default='cpu')
    arguments = parser.parse_args()
    if arguments.frames < 160 or arguments.frames % 40:
        parser.error('Use at least 160 frames in multiples of 40')
    asyncio.run(main(arguments))
