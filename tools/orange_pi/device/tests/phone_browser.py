"""Browser regression using generated canvas frames and real typed metadata."""

import asyncio
import sys
from pathlib import Path

sys.path.append(str(Path('.tools/lib/python3.11/site-packages').resolve()))
from playwright.async_api import async_playwright

from tests.test_partner import SRC, Preview, envelope, observation


async def main():
    preview = Preview()
    preview.bind(SRC.session)
    first = envelope(preview.metadata(SRC.frame, SRC.seq, SRC.eof_ns, SRC.eof_ns))
    assert preview.receive(observation(), SRC.eof_ns + 30_000_000)
    second = envelope(
        preview.metadata(SRC.frame + 1, SRC.seq + 1, SRC.eof_ns + 50_000_000, SRC.eof_ns + 55_000_000)
    )
    async with async_playwright() as p:
        browser = await p.chromium.launch(
            executable_path='/usr/bin/chromium',
            chromium_sandbox=True,
            args=['--disable-gpu', '--disable-background-networking'],
        )
        try:
            page = await browser.new_page(viewport={'width': 526, 'height': 330})
            await page.set_content('<canvas id="inset" hidden></canvas>')
            await page.add_script_tag(path='partner/apex-vision.js')
            tests = await page.evaluate(
                """([a,b])=>{
              const view=document.getElementById("inset");
              const api=window.apexVision(view);
              const frame=document.createElement("canvas");
              frame.width=frame.displayWidth=526;
              frame.height=frame.displayHeight=330;
              frame.timestamp=a.frame_id;
              const ctx=frame.getContext('2d');
              const tests=[];
              function check(x){if(!x)throw Error("Failed browser case "+tests.length);tests.push(true)}
              function begin(){
                api.clear();
                api.metadata(a.frame_id,a);
                ctx.fillStyle="#cc1100";
                ctx.fillRect(0,0,526,330);
                api.remember(frame);
                ctx.fillStyle="#0000ee";
                ctx.fillRect(0,0,526,330);
              }
              for (const change of [{session:'b'.repeat(32)},{frame_id:7},{encode_id:9},
                    {timestamp_eof_ns:(BigInt(a.timestamp_eof_ns)+1n).toString()},
                    {stream:'road'},{camera:'wide'},{model:'different'},{pad:[0,0,0,0]},
                    {resized:[640,640]},{crop:[1,0,526,330]},{tracks:Array(65).fill(b.result.tracks[0])},
                    {tracks:[{...b.result.tracks[0],xyxy:[NaN,0,1,1]}]}]) {
                begin();
                api.metadata(b.frame_id,{...b,result:{...b.result,...change}});
                check(view.hidden);
              }
              for (const changes of [{score:0.24},{class:71}]) {
                begin();
                const tracks=[{...b.result.tracks[0],...changes}];
                api.metadata(b.frame_id,{...b,result:{...b.result,tracks}});
                check(view.hidden);
              }
              begin();
              api.metadata(b.frame_id,{...b,result_age_us:250001});
              check(view.hidden);
              begin();
              api.metadata(b.frame_id,b);
              check(!view.hidden);
              begin();
              const immediate={...b,kind:'observation',frame_id:a.frame_id};
              check(!api.metadata(a.frame_id+1,immediate));
              check(!api.metadata(a.frame_id,{...immediate,session:'b'.repeat(32)}));
              check(api.metadata(a.frame_id,immediate));
              check(!api.metadata(a.frame_id,immediate));
              const out=view.getContext('2d');
              check(out.getImageData(5,5,1,1).data[0]===204);
              check(out.getImageData(80,120,1,1).data[1]>160);
              api.clear();
              check(view.hidden);
              begin();
              api.metadata(b.frame_id,b);
              return tests.length;
            }""",
                [first, second],
            )
            await page.wait_for_selector('#inset', state='hidden', timeout=1000)
            print(tests, 'browser checks and automatic timeout passed')
        finally:
            await browser.close()


if __name__ == '__main__':
    asyncio.run(main())
