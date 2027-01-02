from pathlib import Path
import json
obs=json.loads(Path('../edition-7/inputs/obs-turn.json').read_bytes())
time=json.loads(Path('../stage/crossing-input/turn.json').read_bytes())
for r,(i,k,ts,ref,_) in zip(obs['rows'],time['rows'],strict=True):
    assert (r['i'],r['key'])==(i,k)
    for tag in list(r):
        if tag not in ('i','key','pose','path'):del r[tag]
    r.update(time=ts,ref=ref)
Path('meta.json').write_text(json.dumps(obs,separators=(',',':')))
