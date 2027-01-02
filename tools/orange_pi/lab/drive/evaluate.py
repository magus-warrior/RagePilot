"""Check the actual packed poses and the camera car footprint. A sample is one 0.1 s scene."""
import json, math, sys
import numpy as np
from pathlib import Path
from itertools import combinations
from pack_drive import SOURCE
root=SOURCE.parent
from place import SIZE,local,corners,sat,wrap
read=lambda name:json.loads((root/name).read_bytes())
def metrics(name):
    rows=read(name)
    old=read('stop/new-queue.json')
    lead=read('inputs/leads-queue.json')
    obs=read('inputs/obs-queue.json')['rows']
    ego_box=corners(-.75,0,0,4.6,1.85)
    merged=other=wrong=flips=wrong_lead=0
    egotimes=[]; trace=[]; jumps=[]; err=[]; seen=[]; count=0
    for row,before,o in zip(rows,old,obs,strict=True):
        i=row['i'];e=np.array(row['e'])
        assert i==o['i']==before['i']
        assert set(a[0] for a in row['a'])==set(a[0] for a in before['a'])
        actors={a[0]:a for a in row['a'] if a[1] in (2,3,5,7)}
        boxes={}
        for uid,a in actors.items():
            count+=1
            x,y=local(e,a[2:4]); yaw=wrap(a[4]-e[2]); L,W,_=SIZE[a[1]]
            boxes[uid]=corners(x,y,yaw,L,W)
            if sat(boxes[uid],ego_box)[0]>.1:
                merged+=1; egotimes.append((i,uid))
            if uid==6 and 260<=i<=400:
                trace.append((i,x,y,yaw))
                wrong+=int(x<=0 or y>=-.8)
            if uid==1:
                wrong_lead+=int(math.cos(yaw)<0)
                ld=lead.get(str(i)) or {}
                if ld.get('source')=='radar' and 3<ld['gap']<15:
                    err.append(x-L/2-ld['gap']-1.52)
        for a,b in combinations(boxes.values(),2):
            other+=int(sat(a,b)[0]>.1)
        if seen:
            for u in actors.keys() & seen.keys():
                a,b=actors[u],seen[u]
                flips+=int(abs(wrap(a[4]-b[4]))>math.pi/2)
                jumps.append((math.hypot(a[2]-b[2],a[3]-b[3]),i,u))
        seen=actors
    print(name,'updates',len(rows),'placements',count,'other overlaps',other,'ego overlaps',merged,egotimes[:1],egotimes[-1:],
          'backwards lead',wrong_lead,'heading flips',flips,'track 6 left-side samples',len(trace),'wrong side/behind',wrong,
          'min forward',round(min(r[1] for r in trace),2),'lateral range',np.round([min(r[2] for r in trace),max(r[2] for r in trace)],2),
          'max step',max(jumps),'steps >1.5m',sum(j[0]>1.5 for j in jumps),'lead radar 3-15 m n',len(err),
          'p90 abs error',round(np.percentile(abs(np.array(err)),90),2),flush=True)
    return merged, other, wrong_lead, flips, wrong, len(trace)
if __name__=='__main__':
    for n in ['stop/new-queue.json','fit/motion.json','fit/glare.json','fit/v2/queue.json']:
        if (root/n).exists(): metrics(n)
