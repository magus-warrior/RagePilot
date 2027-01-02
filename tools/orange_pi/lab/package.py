import base64,json,sys
from pathlib import Path
for clip in sys.argv[1:]:
 folder=Path('..')/clip
 html=Path('index.html').read_text()
 js=Path('viewer.js').read_text()
 d=json.dumps(json.loads((folder/'drive.json').read_bytes()),separators=(',',':')).replace('<','\\u003c')
 html=html.replace('id="video"', 'id="video" src="data:video/mp4;base64,'+base64.b64encode((folder/'view.mp4').read_bytes()).decode()+'"')
 html=html.replace('<script src="viewer.js"></script>','<script>window.clipName='+json.dumps(clip)+';window.embedded='+d+';</script><script>'+js+'</script>')
 Path(clip+'.html').write_text(html)
