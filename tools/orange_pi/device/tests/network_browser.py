"""Offline fixtures only. Drive the actual HTTPS page with an emulated radio."""

import asyncio
import sys
from pathlib import Path
from unittest.mock import patch

sys.path.append(str(Path('.tools/lib/python3.11/site-packages').resolve()))
from playwright.async_api import async_playwright

from tests.test_setup import Loopback

SSID = 'Test / 日本 & <em>Road</em>'
ID = 'a' * 32


async def main():
    sent = []
    state = {'pending': None}

    async def helper(op, token, address, body):
        if op in ('networks', 'scan'):
            return {'networks': [{'ssid': SSID, 'security': 'sae', 'signal': 77}], 'saved': []}
        if op == 'start':
            sent.append(body)
            state['pending'] = {
                'id': ID,
                'seconds': 60,
                'ready': False,
                'reachable': False,
                'state': 'testing',
                'manual': None,
                'addresses': [],
            }
            return state['pending']
        if op == 'pending':
            return state
        if op in ('revert', 'confirm'):
            assert body == {'id': ID}
            state['pending'] = None
            return {'kept': op == 'confirm'}
        raise AssertionError('Unexpected operation')

    def inventory():
        return dict(
            hostname='lab',
            radio_enabled=True,
            temperature=28,
            tcp='No TCP connection',
            links={
                'ethernet': dict(carrier=True, state='activated', ips=['192.168.0.1']),
                'wifi': dict(state='disconnected', ips=[], associated=False),
            },
        )

    async with Loopback() as server, async_playwright() as p:
        server.app.host = '127.0.0.1'
        browser = await p.chromium.launch(
            executable_path='/usr/bin/chromium',
            chromium_sandbox=True,
            args=['--disable-gpu', '--disable-background-networking'],
        )
        try:
            with (
                patch('setup.server.inventory', inventory),
                patch('setup.client.available', return_value=True),
                patch('setup.client.call', helper),
            ):
                page = await browser.new_page(
                    ignore_https_errors=True, viewport={'width': 375, 'height': 812}
                )
                page.set_default_timeout(6000)
                await page.goto(server.origin, wait_until='networkidle')
                await page.fill('#code', server.app.claims.open())
                await page.get_by_role('button', name='Unlock').click()
                await page.wait_for_selector('#networks button')
                assert await page.locator('#networks em').count() == 0
                assert await page.evaluate('document.documentElement.scrollWidth <= window.innerWidth')
                for op in ('revert', 'confirm'):
                    await page.click('#networks button')
                    assert await page.input_value('#ssid') == SSID
                    assert await page.input_value('#security') == 'sae'
                    await page.fill('#passphrase', 'fake-test-password')
                    await page.check('#show')
                    await page.check('#hidden')
                    await page.get_by_role('button', name='Test and connect').click()
                    await page.wait_for_selector('#trial')
                    assert await page.input_value('#passphrase') == ''
                    assert await page.is_disabled('#keep')
                    assert await page.text_content('#seconds') in ('60 s', '59 s')
                    assert sent[-1]['hidden'] and sent[-1]['ssid'] == SSID
                    if op == 'revert':
                        await page.click('#revert')
                    else:
                        state['pending'].update(
                            ready=True,
                            reachable=True,
                            state='activated',
                            addresses=['192.168.4.2'],
                            seconds=52,
                        )
                        await page.wait_for_selector('#keep:enabled')
                        await page.click('#keep')
                    await page.wait_for_selector('#trial', state='hidden')
                    await page.wait_for_load_state('networkidle')
                assert len(sent) == 2
                print(
                    'Mobile network selection, escaping, secret clearing, countdown, revert and keep passed'
                )
        finally:
            await browser.close()


if __name__ == '__main__':
    asyncio.run(main())
