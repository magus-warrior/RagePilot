"""Use only temporary certificates, an isolated Chromium profile and loopback."""

import asyncio
import sys
from pathlib import Path

sys.path.append(str(Path('.tools/lib/python3.11/site-packages').resolve()))
from playwright.async_api import async_playwright

from tests.test_setup import Loopback


async def run():
    async with Loopback() as test, async_playwright() as automation:
        browser = await automation.chromium.launch(
            executable_path='/usr/bin/chromium',
            headless=True,
            chromium_sandbox=True,
            args=['--disable-gpu', '--disable-background-networking', '--no-first-run'],
        )
        try:
            for width, height in ((375, 812), (1280, 800)):
                page = await browser.new_page(
                    ignore_https_errors=True, viewport={'width': width, 'height': height}
                )
                errors = []
                page.on('pageerror', errors.append)
                page.set_default_timeout(5000)
                await page.goto(test.origin, wait_until='networkidle')
                assert await page.locator('#pair').is_visible()
                await page.fill('#code', test.app.claims.open())
                await page.get_by_role('button', name='Unlock').click()
                await page.wait_for_selector('#home')
                assert await page.evaluate('document.documentElement.scrollWidth <= window.innerWidth')
                assert await page.evaluate('document.cookie === ""')
                await page.click('#refresh')
                await page.wait_for_load_state('networkidle')
                await page.screenshot(path=f'baseline/setup-{width}.png', full_page=True)
                await page.get_by_text('Advanced', exact=True).click()
                await page.select_option('#addressMode', 'manual')
                await page.fill('#ip', '10.77.5.1')
                await page.get_by_text('Preview address', exact=True).click()
                await page.wait_for_function(
                    'document.getElementById("plan").textContent.includes("comma USB")'
                )
                await page.fill('#ip', '192.168.11.20')
                await page.get_by_text('Preview address', exact=True).click()
                await page.wait_for_function(
                    'document.getElementById("plan").textContent.includes("192.168.11.20")'
                )
                assert not await page.locator('#tryWired').is_visible()
                await page.click('#lock')
                await page.wait_for_selector('#pair')
                await page.reload(wait_until='networkidle')
                assert not await page.locator('#home').is_visible()
                assert not errors, errors
                await page.close()
                print(width, 'unlock, status, layout, logout passed')
        finally:
            await browser.close()


if __name__ == '__main__':
    asyncio.run(run())
