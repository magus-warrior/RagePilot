"""Drive the actual one-shot demo and test its local origin and replay limits."""

import argparse
import asyncio
import re
import sys

from aiohttp import ClientSession

from partner.demo import PORT, run
from tests.service import ROOT

sys.path.append(str(ROOT / '.tools/lib/python3.11/site-packages'))
from playwright.async_api import async_playwright


async def exercise(url, browser):
    errors = []
    page = await browser.new_page(viewport={'width': 1280, 'height': 875})
    page.on('pageerror', lambda e: errors.append(str(e)))
    async with ClientSession() as client:
        for verb, path, headers, code in [
            ('GET', '/', {'Host': 'unrelated.invalid'}, 403),
            ('GET', '/stream', {}, 405),
            ('POST', '/stream', {}, 403),
            ('POST', '/stream', {'Origin': 'https://example.invalid', 'X-Apex-Demo': '1'}, 403),
            ('GET', '/demo.js?x=1', {}, 403),
            ('GET', '/?utm_source=example', {}, 200),
            ('GET', '/', {'Host': 'localhost:' + url.rsplit(':', 1)[-1]}, 200),
        ]:
            async with client.request(verb, url + path, headers=headers) as r:
                assert r.status == code, (verb, path, r.status, code)
        response = await page.goto(url)
        assert "frame-ancestors 'none'" in response.headers['content-security-policy']
        assert response.headers['cache-control'] == 'no-store'
        await page.click('#start')
        await page.locator('#matches').filter(has_text=re.compile(r'^[1-9][0-9]+$')).wait_for()
        async with client.post(url + '/stream', headers={'Origin': url, 'X-Apex-Demo': '1'}) as r:
            assert r.status == 409
        folder = ROOT / 'baseline'
        folder.mkdir(mode=0o700, exist_ok=True)
        await page.wait_for_selector('#inset:visible')
        await page.screenshot(path=folder / 'replay-wide.png', full_page=True)
        await page.set_viewport_size({'width': 390, 'height': 844})
        await page.wait_for_selector('#inset:visible')
        await page.screenshot(path=folder / 'replay-mobile.png', full_page=True)
        assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        await page.get_by_text('Simulated unplug.', exact=False).wait_for()
        assert await page.is_hidden('#inset') and await page.is_visible('#live')
        await (
            page.locator('#start')
            .filter(has_text=re.compile(r'^(Complete|Stopped)$'))
            .wait_for(timeout=35000)
        )
        data = await page.evaluate(
            "['start','frames','matches','recovered','status'].map(id=>document.getElementById(id).textContent)"
        )
        print(data, errors, flush=True)
        assert not errors and data[:2] == ['Complete', '400'] and int(data[3]) > 1
        assert await page.is_hidden('#inset') and await page.is_hidden('#live')


async def main(args):
    async with async_playwright() as p:
        browser = await p.chromium.launch(
            executable_path='/usr/bin/chromium',
            chromium_sandbox=True,
            args=['--disable-gpu', '--disable-background-networking'],
        )
        process = task = None
        try:
            if args.installed:
                process = await asyncio.create_subprocess_exec(
                    str(ROOT / 'apex'), 'demo', stdout=asyncio.subprocess.PIPE
                )
                line = await asyncio.wait_for(process.stdout.readline(), 6)
                assert b'Open http://127.0.0.1:' in line, line
                addr = f'127.0.0.1:{PORT}'
            else:
                ready = asyncio.Future()
                task = asyncio.create_task(run(ROOT, args.backend, 0, ready))
                addr = await asyncio.wait_for(ready, 4)
            await exercise('http://' + addr, browser)
            if process:
                out, _ = await asyncio.wait_for(process.communicate(), 15)
                assert process.returncode == 0 and b'Preview complete' in out
            else:
                await asyncio.wait_for(task, 15)
        finally:
            if task:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            if process and process.returncode is None:
                process.terminate()
                await process.wait()
            await browser.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=['cpu', 'int8'], default='int8')
    parser.add_argument('--installed', action='store_true')
    asyncio.run(main(parser.parse_args()))
