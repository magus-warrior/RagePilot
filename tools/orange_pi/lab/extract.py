from pathlib import Path
import asyncio,json,sys,time
from partner.clip import Clip,protect
protect()
folder=Path(sys.argv[1])
c=Clip('int8',0,1200)
asyncio.run(c.prepare(folder/'approach.hevc'))
(folder/'frames').mkdir(exist_ok=True)
for meta,jpg in c.frames:
 (folder/'frames'/('%04d.jpg'%meta['frame'])).write_bytes(jpg)
(folder/'objects.json').write_text(json.dumps([meta for meta,_ in c.frames]))
