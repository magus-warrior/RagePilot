"""Scene file for the 3D player: world-fixed cars, lane paint with memory, smoothed roadside. pack3d.py clip"""
import json,sys; from place import *
n=sys.argv[1]; obs=json.load(open(f'obs-{n}.json')); ego,out=place(obs,face=json.load(open(f'face-{n}.json'))); old={r['i']:r for r in json.load(open(f'old-{n}.json'))}
g=np.arange(-2,76,2.); G=np.arange(-12,66,3.); smooth=lambda v:(lambda q:np.round(q-np.interp(0,np.arange(len(q))*2-8,q),2).tolist())(np.convolve(np.pad(np.array(v,float),4,'reflect',reflect_type='odd'),np.hanning(11)[1:-1]/np.hanning(11).sum(),'valid')); R=[]; trail=[[] for _ in range(6)]; ema=[None]*6; vis=np.zeros(6); life={}
for (i,_,A,L,p,E,ep,mid) in out:
    e=ego[i]; o=old[i]; lines=[]
    for j,(l,q) in enumerate(zip([*L,*E],[*p,*ep])):
        ok=l is not None and q>(.22 if j<4 else .3); vis[j]+=.25*((min(1,(q-.1)*2.2) if ok else 0)-vis[j])
        if l is not None:
            ema[j]=l.copy() if ema[j] is None or vis[j]<.05 else ema[j]+.35*(l-ema[j])
            if vis[j]>.15: trail[j].append((*world(e,[4.,np.interp(4.,g,ema[j])]),))
        if vis[j]<.06 or ema[j] is None: lines.append(0); continue
        y=np.interp(G,g,ema[j]); t=np.array(trail[j][-90:])
        if len(t)>2:
            q_=local(e,t); k=np.argsort(q_[:,0]); q_=q_[k]; b=G<3; y[b]=np.where(G[b]>=q_[0,0],np.interp(G[b],q_[:,0],q_[:,1]),y[b])
        lines.append([round(float(vis[j]),2),np.round(y,2).tolist()])
    W=[]
    for w in o['w']:
        w=np.array(w,float)
        if len(w)<5: continue
        k=np.array([1,2,3,2,1.]); f=lambda v:np.convolve(np.pad(v,2,'edge'),k/k.sum(),'valid'); W.append(np.round(np.stack([w[:,0],f(w[:,1]),np.minimum(1.2,f(w[:,2]))],1),2).tolist())
    P=[a for a in A if a['k']==0]; B=[a for a in A if a['k'] in (1,3)]; drop=set()
    for b in B:
        for a in P:
            qa,qb=local(e,[a['x'],a['y']]),local(e,[b['x'],b['y']])
            if abs(np.arctan2(*qa[::-1])-np.arctan2(*qb[::-1]))<.05 and .72<qa[0]/max(qb[0],1)<1.4: drop.add(a['u']); b['rider']=1
    K=[]
    for a in A:
        if a['u'] in drop: continue
        f=0 if a['age']<.05 else min(1,a['age']/(.45 if a['mv'] or a['k']<2 else 6))
        K.append([a['u'],a['k'],round(a['x'],2),round(a['y'],2),round(a['a'],3),a['mv'],int(a['sg']),round(1-.75*f,2),int(a.get('rider',0))])
    R.append(dict(i=i,v=o['v'],e=[round(float(v),4) for v in e],e1=[round(float(v),4) for v in ego[min(i+1,len(ego)-1)]],L=lines,w=W,a=K,signal=o['signal'],travel=o['travel'],road=smooth(o['road'])))
Path=__import__('pathlib').Path; Path(f'new-{n}.json').write_text(json.dumps(R,separators=(',',':'),allow_nan=False)); print(n,len(R),sum(len(r['a']) for r in R),Path(f'new-{n}.json').stat().st_size)
