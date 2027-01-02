"""Check early playback, frame ordering and resizing using a local test server only."""

import argparse
import asyncio
import sys
import tempfile
import time
from pathlib import Path

from aiohttp import ClientSession

from partner.clip import Clip, protect
from partner.player import serve
from tests.fixture import fixture
from tests.service import ROOT

sys.path.append(str(ROOT / '.tools/lib/python3.11/site-packages'))
from playwright.async_api import async_playwright


async def exercise(path, backend, root, total):
    clip = Clip(backend, 0, total)
    ready = asyncio.Future()
    server = asyncio.create_task(serve(clip, False, port=0, ready=ready, limit=180))
    url, done = await asyncio.wait_for(ready, 3)
    try:
        async with ClientSession() as client:
            for headers in [
                {},
                {'X-Apex-Replay': '1', 'Host': 'fake.invalid'},
                {'X-Apex-Replay': '1', 'Origin': 'https://fake.invalid'},
            ]:
                async with client.get(url + 'info', headers=headers) as r:
                    assert r.status == 403
            async with client.get(url + 'info', headers={'X-Apex-Replay': '1'}) as r:
                assert (await r.json())['total'] == 0
        async with async_playwright() as p:
            browser = await p.chromium.launch(
                executable_path='/usr/bin/chromium',
                chromium_sandbox=True,
                args=['--disable-gpu', '--disable-background-networking'],
            )
            try:
                page = await browser.new_page(viewport={'width': 390, 'height': 844})
                errors = []
                page.on('pageerror', lambda e: errors.append(type(e).__name__))
                await page.goto(url + '?utm_source=example')
                await page.evaluate("""()=>{
                  window.presented=[];
                  new MutationObserver(()=>{
                    const n=Number(document.querySelector('#frame').textContent.split(' ')[1]);
                    if(n && n!==window.presented.at(-1))window.presented.push(n);
                  }).observe(document.querySelector('#frame'),{subtree:true,childList:true});
                }""")
                start = time.monotonic()
                job = asyncio.create_task(clip.prepare(path, root=root))
                try:
                    await page.wait_for_selector('#road:visible', timeout=12000)
                    print(
                        'first display s',
                        round(time.monotonic() - start, 2),
                        'ready frames',
                        len(clip.frames),
                        flush=True,
                    )
                    assert 0 < len(clip.frames) < total
                    await job
                    await page.get_by_text('Replay', exact=True).wait_for(timeout=20000)
                    seen = await page.evaluate('window.presented')
                    assert len(clip.frames) == total and seen == list(range(1, total + 1)), (
                        len(seen),
                        seen[:6],
                        seen[-6:],
                    )
                    assert not errors, errors
                    assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth')
                    print('Progressive playback passed', len(seen), 'frames in order, no skips')
                finally:
                    if not job.done():
                        job.cancel()
                    await asyncio.gather(job, return_exceptions=True)
            finally:
                await browser.close()
    finally:
        done.set()
        await server


async def main(args):
    if args.file:
        return await exercise(args.file, args.backend, args.root, args.frames)
    with tempfile.TemporaryDirectory(dir='/dev/shm') as folder:
        path = Path(folder) / 'generated.h264'
        data = b''.join(bits for _, bits in fixture(False, 40, root=args.root))
        path.write_bytes(data * ((args.frames + 39) // 40))
        await exercise(path, args.backend, args.root, args.frames)


if __name__ == '__main__':
    protect()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', type=Path)
    parser.add_argument('--frames', type=int, default=80)
    parser.add_argument('--backend', choices=['int8', 'cpu'], default='int8')
    parser.add_argument('--root', type=Path, default=ROOT)
    asyncio.run(main(parser.parse_args()))
