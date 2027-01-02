"""Reconstruct only the inputs available on time. Auxiliary model rate is half the review rate.
No reuse, catch-up, interpolation, later frames or substitution from the larger rendering input.
"""
import csv,sys,json
from collections import Counter
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'drive'))
from across import cues
from crossing import decode_mask,assess,advance,forecast
from timing import records,valid


def compare(name):
    stats,cam,aux=records(name)
    meta=json.loads(Path('meta.json').read_bytes())
    ref={r['i']:r for r in json.loads(Path('../stage/turn.json').read_bytes())}
    for r in meta['rows']:
        i=r['i']
        ok=i in cam and cam[i]['returned']-cam[i]['stamp']<=250_000_000
        r['ok']=ok
        r['t']=[]
        if not ok:continue
        for uid,k,score,l,t,u,b in cam[i]['objects']:
            if score<.35:continue
            r['t'].append(dict(u=uid,k=k,det=uid,box=[l,t,u,b],age=0,seen=True,cut=l<.01 or u>.99))
        for q in r['t']:
            l,t,u,b=q['box']
            q['hid']=any(min(u,R)-max(l,L)>.3*(u-l) and B>b+.004 and T<b and not (l<=L and u>=R)
                         for L,T,R,B in [z['box'] for z in r['t']])
    flags=cues(meta)
    state={}
    rows=[]
    count=Counter()
    hits=[i for i,v in flags.items() if v]
    print(name,'10Hz camera only',len(hits),'first',min(hits,default=None),'last',max(hits,default=None))
    step=6 if stats['end']=='six' else 4
    for r in meta['rows']:
        i=r['i']
        if i%step:continue
        current={}
        seen=flags[i]
        base=bool(ref[i].get('across'))
        count[('candidate present on preview',bool(seen),'high res',base)]+=1
        if not seen or i not in aux or not valid(cam,aux[i]):
            state={}
            continue
        pack=aux[i]
        reports={x[0]:x[1:] for x in pack['estimates']}
        path=forecast(r,meta['ego'],r['time'],r['ref'])
        for uid in seen:
            q,=[q for q in r['t'] if q['u']==uid]
            q['rd'],q['rg'],fit=reports.get(uid,(None,None,None))
            x=assess(r,q,path,decode_mask(pack['mask']))
            current[uid]=advance(x,state.get(uid),r['ref'])
            rows.append(dict(i=i,uid=uid,ms=pack['ms'],fit=fit,**x))
        state=current
    print('phase counts',dict(count))
    print('matched evidence samples',len(rows), Counter(r['state'] for r in rows),Counter(r['path'] for r in rows), Counter(r['road'] for r in rows))
    print('range supported',[(r['i'],r['depth'],r['contact']) for r in rows if r['rangeMatch']])
    if rows:
        with open(name+'/matched.csv','w') as f:
            w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            w.writeheader()
            w.writerows(rows)
if __name__=='__main__':
    for name in sys.argv[1:]:compare(name)
