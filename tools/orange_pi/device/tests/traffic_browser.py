"""Check the traffic filter against actual index metadata without retaining any frames."""

import asyncio
import re
import sys

from playwright.async_api import async_playwright

from tests.player_browser import website_key


async def test(url):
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
            page = await browser.new_page(viewport={'width': 390, 'height': 844})
            errors = []
            page.on('pageerror', lambda e: errors.append(type(e).__name__))
            await page.goto(url + '#traffic')
            await page.wait_for_selector('#only[aria-pressed="true"]', timeout=5000)
            await page.evaluate("""()=>{
              window.framesSeen=[];
              new MutationObserver(()=>{
                const n=Number(document.querySelector('#frame').textContent.split(' ')[1]);
                if(n && n!==window.framesSeen.at(-1))window.framesSeen.push(n);
              }).observe(document.querySelector('#frame'),{subtree:true,childList:true});
            }""")
            assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth')
            marks = await page.locator('#chapters button').all_text_contents()
            print('Traffic chapters', marks, flush=True)
            assert len(marks) >= 4
            await page.get_by_text('Replay', exact=True).wait_for(timeout=35000)
            seen = await page.evaluate('window.framesSeen')
            assert 100 < len(seen) < 600
            assert all(b > a for a, b in zip(seen, seen[1:]))
            assert any(b - a > 100 for a, b in zip(seen, seen[1:]))
            assert any(414 < i < 445 for i in seen)
            assert any(974 < i < 1020 for i in seen)
            await page.click('#only')
            await page.wait_for_selector('#only[aria-pressed="false"]')
            await page.goto(url + '#t=20')
            await (
                page.locator('#frame')
                .filter(has_text=re.compile(r'^Frame 4[012][0-9] / '))
                .wait_for(timeout=3000)
            )
            await page.click('#road')
            await page.locator('#chapters button').first.click()
            await (
                page.locator('#frame')
                .filter(has_text=re.compile(r'^Frame [12]?[0-9] / '))
                .wait_for(timeout=3000)
            )
            assert not errors, errors
            print('Traffic filter passed', len(seen), 'frames, time link and direct jumps')
        finally:
            await browser.close()


if __name__ == '__main__':
    asyncio.run(test(sys.argv[1]))
