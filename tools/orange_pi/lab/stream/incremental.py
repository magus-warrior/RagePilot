"""Process one 10 Hz camera result. Same entry/clear logic as drive/across.cues, bounded history."""
import math
from across import measure, slopes, transverse

class Motion:
    def __init__(self,ego):
        self.ego=ego
        self.recent={}
        self.last=-1

    def update(self,row):
        i=row['i']
        if i<=self.last:raise ValueError('Duplicate or earlier camera observation')
        old=self.recent if i-self.last==2 else {}
        self.recent={}
        self.last=i
        if i<2:return []
        a,b=self.ego[i-2],self.ego[i]
        speed=10*math.hypot(b[0]-a[0],b[1]-a[1])
        if not (.45<speed<7 and abs(math.remainder(b[2]-a[2],math.tau))<.027):return []
        out=[]
        for q in row['t']:
            value=measure(row,q)
            if value is None:continue
            ratio,span,overlap=value
            key=(q['u'],q['det'])
            samples,active=old.get(key,([],False))
            r,s,o=(1.85,.125,.20) if active else (2.10,.15,.55)
            if ratio>=r and span>=s and overlap>=o:
                left,right=slopes(row['pose'],q['box'])
                mid=(left+right)*.5
                point=(i,b,b[2]+math.atan(mid),math.hypot(1,mid)/(right-left))
                samples=samples[-6:]+[point]
                active=active or bool(transverse(samples))
                self.recent[key]=samples,active
                if active:out.append(q['u'])
        return out
