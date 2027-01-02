"""Receive a single local recording stream in source order. No endpoint or control output.
Run from the private chip directory using the Pi numeric environment.
"""
import json,sys,time
from pathlib import Path
from collections import Counter
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'drive'))
from crossing import decode_mask,forecast,assess,advance
from incremental import Motion

TTL=250_000_000
def camera_row(meta,cam):
    r=dict(meta,ok=True,t=[])
    for uid,k,score,l,t,u,b in cam['objects']:
        if score>=.35:
            r['t'].append(dict(u=uid,k=k,det=uid,box=[l,t,u,b],age=0,seen=True,cut=l<.01 or u>.99))
    for q in r['t']:
        l,t,u,b=q['box']
        q['hid']=any(min(u,R)-max(l,L)>.3*(u-l) and B>b+.004 and T<b and not (l<=L and u>=R)
                     for L,T,R,B in (z['box'] for z in r['t']))
    return r

class StreamReview:
    def __init__(self, step=4):
        data=json.loads(Path('meta.json').read_bytes())
        self.ego=data['ego']
        self.meta={r['i']:r for r in data['rows']}
        self.motion=Motion(self.ego)
        self.flags={}
        self.step=step
        self.last=-1
        self.rows={}
        self.history={}
        self.sources={}
        self.last_camera=-1
        self.last_aux=-1

    def accept(self,event,clock=time.monotonic_ns):
        i=event['i']
        if i not in self.meta:return
        now=event['returned']
        if event['kind']=='camera':
            if i<=self.last_camera:raise ValueError('Camera replay out of order')
            self.last_camera=i
            if 0<=now-event['stamp']<=TTL:
                self.sources[i]=(event['stamp'],event['decoded'])
                self.rows[i]=camera_row(self.meta[i],event)
                self.flags[i]=self.motion.update(self.rows[i])
                # Only retain frames which might still have a timely auxiliary return.
                while self.sources and i-next(iter(self.sources))>12:
                    j=next(iter(self.sources))
                    del self.sources[j], self.rows[j], self.flags[j]
            return
        if event['kind']!='aux' or i<=self.last_aux or i%self.step:
            raise ValueError('Unscheduled model update')
        self.last_aux=i
        def reject(reason):
            self.history={}
            event['review']={'reason':reason}
        if not 0<=now-event['stamp']<=TTL:return reject('late models')
        if not event['matched'] or i not in self.rows:return reject('camera absent')
        if self.sources[i]!=(event['stamp'],event['decoded']):return reject('wrong frame')
        if i-self.last!=self.step:self.history={}
        seen=self.flags[i]
        r=self.rows[i]
        estimates={x[0]:x[1:3] for x in event['estimates']}
        path=forecast(r,self.ego,r['time'],r['ref'])
        mask=decode_mask(event['mask'])
        new,info={},{}
        for uid in seen:
            q,=[q for q in r['t'] if q['u']==uid]
            rd,rg=estimates.get(uid,(None,None))
            x=assess(r,dict(q,rd=rd,rg=rg),path,mask)
            new[uid]=advance(x,self.history.get(uid),r['ref'])
            info[str(uid)]=x
        done=clock()
        if not now<=done<=event['stamp']+TTL:return reject('review late')
        self.last=i
        self.history=new
        event['review']=dict(done=done,actors=info)

def audit(folder):
    replay=StreamReview()
    stages=Counter()
    times=[]
    values=[]
    for line in (Path(folder)/'records.jsonl').read_bytes().splitlines():
        e=json.loads(line)
        if 'kind' not in e: continue
        prior=e.pop('review',None)
        t=(prior or {}).get('done',e['stamp']+TTL+1)
        replay.accept(e,lambda:t)
        assert e.get('review')==prior
        if not prior:continue
        stages[prior.get('reason','timely')]+=1
        if 'actors' not in prior:continue
        times.append(round((t-e['stamp'])/1e6,2))
        for uid,r in prior['actors'].items():
            values.append((e['i'],r['state'],r['path'],r['depth'],r['contact'],times[-1]))
    import numpy as np
    print(folder,dict(stages),'of 114 scheduled','ms of timely reviews p50/p95',np.percentile(times,[50,95]),'evidence',len(values))
    print('range and road', [r for r in values if r[1]!='camera'])
    assert not any(r[1]=='overlap' for r in values)
if __name__=='__main__':
    for folder in sys.argv[1:]:audit(folder)
