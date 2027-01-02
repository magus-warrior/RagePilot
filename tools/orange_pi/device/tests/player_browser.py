"""Verify playback without saving the recording, screenshots or credentials."""

import asyncio
import base64
import hashlib
import subprocess
from pathlib import Path

from playwright.async_api import async_playwright


def website_key():
    pem = Path.home() / '.local/state/ragepilot-setup/setup.pem'
    pub = subprocess.check_output(['/usr/bin/openssl', 'x509', '-in', str(pem), '-pubkey', '-noout'])
    der = subprocess.check_output(['/usr/bin/openssl', 'pkey', '-pubin', '-outform', 'DER'], input=pub)
    return base64.b64encode(hashlib.sha256(der).digest()).decode()


async def inspect_page(url):
    errors = []
    async with async_playwright() as p:
        browser = await p.chromium.launch(
            executable_path='/usr/bin/chromium',
            chromium_sandbox=True,
            args=[
                '--disable-gpu',
                '--disable-background-networking',
                '--ignore-certificate-errors-spki-list=' + website_key(),
            ],
        )
        try:
            page = await browser.new_page(viewport={'width': 1300, 'height': 910})
            page.on('pageerror', lambda e: errors.append(type(e).__name__))
            page.on(
                'response',
                lambda response: (
                    errors.append(response.status)
                    if response.status >= 400 and 'favicon' not in response.url
                    else None
                ),
            )
            result = await page.goto(url + '?utm_source=chatgpt.com')
            assert result.status == 200 and 'no-store' in result.headers['cache-control']
            await page.wait_for_selector('#road:visible', timeout=220000)
            await page.wait_for_timeout(3000)
            assert await page.text_content('#play') == 'Pause', await page.text_content('#progressText')
            await page.click('#road')
            assert await page.text_content('#play') == 'Play'
            await page.wait_for_timeout(100)
            label = await page.text_content('#frame')
            print('Playback', label, flush=True)
            assert int(label.split()[1]) > 12
            maximum = await page.locator('#seek').get_attribute('max')
            assert int(maximum) == 1199

            async def seek(n):
                await page.locator('#seek').evaluate(
                    '(s,i)=>{s.value=i;s.dispatchEvent(new Event("input"))}', n
                )
                await page.get_by_text(f'Frame {n + 1} / 1200', exact=True).wait_for(timeout=4000)

            await seek(0)
            pixels = """() => {
              const c=document.getElementById('road');
              const data=c.getContext('2d').getImageData(0,0,c.width,c.height).data;
              let colored=0, sum=0;
              for(let i=0;i<data.length;i+=4){
                if(data[i]===255&&data[i+1]===213&&data[i+2]===127)colored++;
                sum+=data[i]+data[i+1]+data[i+2];
              }
              return [colored,sum,c.width,c.height]
            }"""
            on = await page.evaluate(pixels)
            await page.click('#boxes')
            off = await page.evaluate(pixels)
            assert on[0] > off[0] + 20 and on[1] != off[1] and on[2:] == [1280, 802]
            await page.click('#boxes')
            assert await page.evaluate(pixels) == on
            await page.click('#next')
            await page.get_by_text('Frame 2 / 1200', exact=True).wait_for(timeout=4000)
            await page.click('#back')
            await page.get_by_text('Frame 1 / 1200', exact=True).wait_for(timeout=4000)
            await page.click('#speed')
            assert await page.text_content('#speed') == '0.5×'
            if await page.is_visible('#full'):
                await page.click('#full')
                await page.wait_for_timeout(300)
                assert await page.evaluate(
                    'document.querySelector("#stage").classList.contains("expanded") && document.querySelector("#stage").clientHeight>=innerHeight-2'
                )
                await page.click('#full')
            await page.set_viewport_size({'width': 390, 'height': 844})
            assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth')
            await seek(775)
            await seek(1199)
            await page.click('#play')
            await page.wait_for_timeout(600)
            assert int((await page.text_content('#frame')).split()[1]) < 25
            assert not errors, errors
            print(
                'Checked native overlay pixels on/off, frame stepping, speed, two viewports, seeking, replay and errors',
                errors,
            )
        finally:
            await browser.close()


if __name__ == '__main__':
    import sys

    asyncio.run(inspect_page(sys.argv[1]))
