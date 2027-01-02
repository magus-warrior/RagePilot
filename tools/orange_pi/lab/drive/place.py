"""Place car-sized boxes so that they agree with the picture, the road and each other. Causal: step N uses steps <= N.

Parked: one fixed position and angle has to explain the box edges and range from every viewpoint so far.
Moving: a track aligned with its direction of travel, with a soft pull to the lane centre that distant, noisy
sightings lean on and close, precise ones override.
"""
import json,sys,numpy as np
SIZE={0:(.5,.6,1.7),1:(1.75,.6,1.6),2:(4.6,1.85,1.5),3:(2.1,.8,1.4),5:(11.,2.5,3.1),7:(5.7,2.0,1.85)}
VEH=(2,3,5,7); SLOPE=.6
TALL={2:(1.58,.10),3:(1.35,.15),5:(3.1,.12),7:(1.9,.12)}          # height and its spread
wrap=lambda a:(a+np.pi)%(2*np.pi)-np.pi
def axis(a,b): d=abs(wrap(a-b)); return min(d,np.pi-d)          # difference ignoring front/back
def basis(pose):
    sr,sp,sy=np.sin(pose[:3]); cr,cp,cy=np.cos(pose[:3])
    return np.array([[cp*cy,cp*sy,-sp],[-cr*sy+sr*sp*cy,cr*cy+sr*sp*sy,sr*cp],[sr*sy+cr*sp*cy,-sr*cy+cr*sp*sy,cr*cp]])
def project(pose,x,y,z):
    """Road frame (forward,right,up) -> normalized image u,v. The matrix rows are road axes."""
    q=basis(pose).T@np.stack([np.ravel(x),np.ravel(y),np.ravel(pose[3]-np.asarray(z)*np.ones_like(x))]); d=np.maximum(q[0],.3)
    return (q[1]/d*2648/1928+.5).reshape(np.shape(x)),(q[2]/d*2648/1208+.5).reshape(np.shape(x)),q[0].reshape(np.shape(x))
def local(ego,p): c,s=np.cos(ego[2]),np.sin(ego[2]); d=np.asarray(p,float)-ego[:2]; return np.stack([d[...,0]*c+d[...,1]*s,-d[...,0]*s+d[...,1]*c],-1)
def world(ego,p): c,s=np.cos(ego[2]),np.sin(ego[2]); p=np.asarray(p,float); return np.stack([ego[0]+p[...,0]*c-p[...,1]*s,ego[1]+p[...,0]*s+p[...,1]*c],-1)
def corners(x,y,a,L,W):
    a,x,y=[np.asarray(v,float) for v in (a,x,y)]; c,s=np.cos(a),np.sin(a); return np.stack([np.stack([x+u*L/2*c-w*W/2*s,y+u*L/2*s+w*W/2*c],-1) for u,w in ((1,1),(1,-1),(-1,-1),(-1,1))],-2)
def face(x,y,a,L,W,b):
    """Forward distance at which the ray with slope b=y/x meets the box. Smooth fallback when it misses."""
    n=np.hypot(1,b); dx,dy=1/n,b/n; c,s=np.cos(a),np.sin(a); ox,oy=-(x*c+y*s),(x*s-y*c); ux,uy=dx*c+dy*s,-dx*s+dy*c
    f=lambda o,u,h:(lambda u:np.minimum((-h-o)/u,(h-o)/u))(np.where(abs(u)<1e-3,1e-3,u))
    return np.maximum(f(ox,ux,L/2),f(oy,uy,W/2))*dx
class Road:
    """Lane lines and direction at one step, in the world frame, with memory of how sure we have been."""
    def __init__(s): s.p=np.zeros(4); s.edge=np.zeros(2); s.key=None; s.axis=None
    def step(s,r,ego):
        s.ego=ego[r['i']]; e=ego[r['key']]; o=ego[max(0,r['i']-20)]      # parking rows are square to where we last drove straight
        if s.axis is None or (np.hypot(*(s.ego[:2]-o[:2]))>2.5 and abs(wrap(s.ego[2]-o[2]))<.03): s.axis=s.ego[2]
        L=[r['outer'][0][1],*r['lines'],r['outer'][1][1]]; p=[r['outer'][0][0],*r['p'],r['outer'][1][0]]
        if r['key']!=s.key: s.p+=.22*(np.array(p)-s.p); s.edge+=.22*(np.array([q[0] for q in r['edges']])-s.edge); s.key=r['key']
        s.g=np.arange(-2,76,2.); s.L=[]; s.E=[]
        def conv(l):
            if len(l)<4: return None
            q=local(s.ego,world(e,np.array(l)[:,:2])); o=np.argsort(q[:,0]); return np.interp(s.g,q[o,0],q[o,1]) if np.ptp(q[:,0])>10 else None
        s.L=[conv(l) for l in L]; s.E=[conv(q[1]) for q in r['edges']]; path=conv(r['path']); w=[(l,p) for l,p in zip(s.L[1:3],s.p[1:3]) if l is not None and p>.15]
        base=sum(l*p for l,p in w)/sum(p for _,p in w) if w else path; s.conf=max([p for _,p in w],default=0.); s.mid=path if path is not None else base
        s.tan=np.arctan(np.gradient(base,s.g)) if base is not None else s.g*0
        z=[l for l in r['lines'] if len(l)>3]; s.z=np.mean([np.interp(s.g,[q[0] for q in l],[q[2] for q in l])-l[0][2] for l in z],0) if z else s.g*0
    def heading(s,x): return float(np.interp(x,s.g,s.tan))
    def centre(s,x,y):
        """Nearest lane centre and how much to trust it."""
        best=None
        for j in range(3):
            a,b=s.L[j],s.L[j+1]
            if a is None or b is None: continue
            l,r=np.interp(x,s.g,a),np.interp(x,s.g,b); w=r-l; p=min(s.p[j],s.p[j+1])
            if 2.6<w<4.6 and p>.12 and (best is None or abs(y-(l+r)/2)<abs(y-best[0])): best=((l+r)/2,p)
        if best is None:      # only one line known: assume a 3.4 m lane beside it
            for j in range(4):
                if s.L[j] is None or s.p[j]<.35: continue
                l=np.interp(x,s.g,s.L[j])
                for k in (-1.7,1.7):
                    if best is None or abs(y-l-k)<abs(y-best[0]): best=(l+k,s.p[j]*.5)
        return best
def ground(r,road,pose):
    """Undo the flat-road assumption in a contact range."""
    if r is None: return None
    h=np.interp(r,road.g,road.z)*SLOPE; return r*np.clip((pose[3]+h)/pose[3],.7,1.3)   # z grows downward, a climb makes h negative
def merge(t,road,pose):
    """Measured range: contact and depth share the flat road plane, so both get the slope."""
    r,sd=ground(t.get('r'),road,pose),(t.get('sr') or 2); b=t['box']; h=(b[3]-b[1])*1208; H,f=TALL.get(t['k'],(1.6,.12))
    if b[3]>.985 or b[1]<.01 or h<14: return r,sd
    rs=2648*H/h; ss=rs*np.hypot(f,3/h)*(1.6 if t['hid'] else 1); sd=np.hypot(sd,.06*r); e=abs(r-rs)
    if e>2*np.hypot(sd,ss): sd=np.hypot(sd,e/2)          # contact can sit on a kerb or a neighbour; known height cannot
    k=sd*sd/(sd*sd+ss*ss); return r+(rs-r)*k,float(sd*ss/np.hypot(sd,ss))
class Car:
    def __init__(s,t): s.u=t['u']; s.kind=t['k']; s.V=[]; s.pose=None; s.yaw=None; s.K=None; s.sign=0; s.cost=None; s.n=0; s.out=None; s.seen=None; s.ever=False; s.stat=0; s.first=None; s.turn=0.
    def growth(s,r,ego,i):
        """Speed along the road from how fast the car grows in the picture. No absolute range bias."""
        G=[g for g in s.G if not g[2]]
        if len(G)<4 or G[-1][0]-G[0][0]<.25: return None
        t,h=np.array([g[:2] for g in G]).T; d=t-t.mean(); w=np.exp(h[-1]-h); k=-(d@w)/(d@d); k/=max(.3,w.mean()-k*d[-1]); sd=(1.5/np.exp(h[-1])+.008)/np.sqrt(d@d); j=max(0,int(round(G[0][0]*20))); own=np.hypot(*(ego[i,:2]-ego[j,:2]))/max(.05,(i-j)/20)
        return own-r*k,float(r*sd)
    def dims(s): return SIZE.get(s.kind,SIZE[2])
def view(t,r,sr,ego,pose,road=None):
    b=t['box']; w=b[2]-b[0]; su=.0025+.03*w; h=3. if t['hid'] else 1.
    f=t.get('side'); f=np.array(f,float) if f and all(f) else None; good=f is not None and (f[:,0]>1).all() and np.ptp(f[:,0])<9
    sb=f[:,1]/f[:,0] if good else np.zeros(7); sx=f[:,0]*(r/np.median(f[:,0])) if good else np.full(7,r); ss=(.15+.014*r)*h*1.6 if good else 1e3
    return dict(sb=sb,sf=sx,ss=ss,e=ego,p=pose,B=basis(pose),l=b[0],r=b[2],sl=1e3 if b[0]<.01 else su*h,sr_=1e3 if b[2]>.99 else su*h,x=r,sx=max(sr,.3+.05*r)*h,c=(b[0]+b[2])/2,q=1/max(r,4)/h)
def pack(V):
    """Views as arrays once per solve, so every hypothesis and view is evaluated together."""
    B=np.stack([v['B'] for v in V]); g=lambda k:np.array([v[k] for v in V]); e=np.stack([v['e'] for v in V]); o=np.einsum('nij,nj->ni',B,np.stack([np.ones(len(V)),(g('c')-.5)*1928/2648,np.zeros(len(V))],1))
    return dict(B=B,e=e,ce=np.cos(e[:,2]),se=np.sin(e[:,2]),h=np.array([v['p'][3] for v in V])-.55,l=g('l'),r=g('r'),x=g('x'),sl=g('sl'),sr=g('sr_'),sx=g('sx'),sb=g('sb'),sf=g('sf'),ss=g('ss'),b=o[:,1]/o[:,0])
def shape(x,y,a,L,W,Q):
    """Slant of the visible side across the box. The mean is removed: only its shape counts here."""
    h=face(x[...,None],y[...,None],a[...,None],L,W,Q['sb'][None])-Q['sf'][None]; h=np.clip(h-np.median(h,-1,keepdims=True),-2.5,2.5); return (h/Q['ss'][None,:,None]).reshape(len(x),-1)
def residual(P,Q,L,W):
    """P: (m,3) hypotheses in world. Returns (m,3n) residuals."""
    dx,dy=P[:,:1]-Q['e'][:,0],P[:,1:2]-Q['e'][:,1]; x=dx*Q['ce']+dy*Q['se']; y=-dx*Q['se']+dy*Q['ce']; a=P[:,2:]-Q['e'][:,2]; c=np.cos(a)[...,None]; s=np.sin(a)[...,None]
    fu=np.array([1,1,-1,-1])*L/2; fw=np.array([1,-1,-1,1])*W/2; X=x[...,None]+fu*c-fw*s; Y=y[...,None]+fu*s+fw*c; B=Q['B'][None,:,:,:]; h=Q['h'][None,:,None]
    d=np.maximum(B[...,0,0,None]*X+B[...,1,0,None]*Y+B[...,2,0,None]*h,.3); u=(B[...,0,1,None]*X+B[...,1,1,None]*Y+B[...,2,1,None]*h)/d*2648/1928+.5
    return np.concatenate([(u.min(-1)-Q['l'])/Q['sl'],(u.max(-1)-Q['r'])/Q['sr'],(face(x,y,a,L,W,Q['b'])-Q['x'])/Q['sx'],shape(x,y,a,L,W,Q)],1)
def solve(P,V,L,W,prior=None,free=3,it=6):
    """Parallel robust Gauss-Newton from every hypothesis."""
    V=pack(V); P=np.array(P,float); m=len(P); eps=np.array([.03,.03,.01])
    def full(P):
        r=residual(P,V,L,W); r=np.clip(r,-40,40); r=np.sign(r)*np.sqrt(np.where(abs(r)<2,r*r,4*abs(r)-4)); ex=prior(P) if prior else np.zeros((len(P),0)); return np.concatenate([r,ex],1)
    r=full(P); c=(r*r).sum(1); lam=np.full(m,.05)
    for _ in range(it):
        J=np.stack([(full(P+np.eye(3)[k]*eps[k])-r)/eps[k] for k in range(free)],-1); H=np.einsum('mni,mnj->mij',J,J); g=np.einsum('mni,mn->mi',J,r); D=np.einsum('mii->mi',H)
        st=np.linalg.solve(H+(lam[:,None]*D+1e-4)[:,:,None]*np.eye(free),-g[...,None])[...,0]; n=np.hypot(st[:,0],st[:,1]); st[:,:2]*=np.minimum(1,4/np.maximum(n,1e-6))[:,None]
        if free==3: st[:,2]=np.clip(st[:,2],-.35,.35)
        Q=P.copy(); Q[:,:free]+=st; r2=full(Q); c2=(r2*r2).sum(1); ok=c2<c; P[ok]=Q[ok]; r[ok]=r2[ok]; c=np.where(ok,c2,c); lam=np.where(ok,lam/4,lam*8)
    return P,c
def thin(V,n=14):
    """Keep views that add parallax: spread over where the camera was, favouring close clear ones."""
    if len(V)<=n: return V
    k=np.unique(np.round(np.linspace(0,len(V)-1,n*2)).astype(int)); V=[V[i] for i in k]; o=sorted(range(len(V)),key=lambda i:-V[i]['q'])[:n-3]; o=sorted(set(o)|{0,len(V)//2,len(V)-1}); return [V[i] for i in o]
def parked(s,road,quick=False):
    L,W,_=s.dims(); V=[]; now=s.V[-1]['t']
    for q in thin(s.V):      # our own motion estimate drifts, so older viewpoints count for less
        k=1+max(0,now-q['t']-.3)/1.5; z=1.+min(1.,.35*q['x']*(q['r']-q['l'])*.728/1.85)      # long sides vary more than widths
        V.append({**q,'sl':q['sl']*k*z,'sr_':q['sr_']*k*z,'sx':q['sx']*k,'ss':q['ss']*k})
    v=V[-1]; e=road.ego; x=s.first
    near=local(e,x); rh=road.heading(np.clip(near[0],0,60))+e[2]; lc=road.centre(near[0],near[1]) if 2<near[0]<60 else None
    inlane=lc is not None and abs(near[1]-lc[0])<1.5 and road.conf>.25 and lc[1]>.28; on=road.conf>.3 and road.mid is not None and abs(near[1]-np.interp(near[0],road.g,road.mid))<14
    old=s.pose; hold=min(len(s.V),40)/40
    def prior(P):
        a=P[:,2]-(rh if inlane or on else road.axis); d=(a+np.pi/2)%np.pi-np.pi/2 if inlane else np.sin(2*a)/2; w=.05 if inlane else .07 if on else .16
        R=[np.clip(d/w,-6,6) if inlane else np.clip(d/w,-2.5,2.5),(abs(np.sin(a))*(4 if inlane else 1.6) if on else a*0)]
        if old is not None: R.append(np.sin(P[:,2]-old[2])/.12*hold*(1 if s.cost is not None and s.cost<3 else .3))
        if inlane: q=local(e,P[:,:2]); R.append((q[:,1]-lc[0])/.6)
        return np.stack(R,1)
    H=[]
    for a in ([old[2],old[2]+np.pi/2] if old is not None and quick else rh+np.arange(0,np.pi,np.pi/8)):
        c=old[:2] if old is not None else x+(x-e[:2])/max(np.hypot(*(x-e[:2])),1)*1.5; H.append([*c,a])
    P,c=solve(H,V,L,W,prior); j=int(np.argmin(c))
    if old is not None:      # angle only flips when clearly better
        d=[axis(p[2],old[2]) for p in P]; near_=[k for k in range(len(P)) if d[k]<.5]
        if near_:
            k=min(near_,key=lambda k:c[k])
            if c[k]<c[j]+6: j=k
    p=P[j].copy()
    if old is not None and abs(wrap(p[2]-old[2]))>np.pi/2: p[2]+=np.pi
    p[2]=wrap(p[2]); s.cost=float(c[j]/max(1,3*len(V)))
    if s.cost>4 and len(V)>6 and not quick: s.V=s.V[-6:]      # one fixed box no longer explains the history: trust what we see now
    s.pose=p
def place(obs,name='',lane=True,face={}):
    ego=np.array(obs['ego']); road=Road(); C={}; out=[]; trail=[]
    for n,r in enumerate(obs['rows']):
        i=r['i']; pose=np.array(r['pose']); road.step(r,ego); e=ego[i]; t=i/20; F=[]
        for q in r['t']:
            s=C.setdefault(q['u'],Car(q)); s.kind=q['k']; kk=face.get('kind',{}).get(str(i),{}).get(str(q['det'])) if q['seen'] and q['k'] in VEH else None; s.kv={k:.84*v for k,v in getattr(s,'kv',{}).items()}
            if kk in VEH: s.kv[kk]=s.kv.get(kk,0)+1
            if s.kv: s.kind=max(s.kv,key=lambda k:s.kv[k]+(1.5 if k==getattr(s,'kept',0) else 0)); s.kept=s.kind      # recent sightings decide car or truck
            s.hits=q['hits']; s.age=q['age']; L,W,H=s.dims(); X=np.array(q['X'])
            if s.kind in (0,1):
                s.mv=q['mv']; s.raw=X; s.P2=X if s.out is None else s.out[:2]+.5*(X-s.out[:2]); hd=np.arctan2(q['v'][1],q['v'][0]) if np.hypot(*q['v'])>.7 else (s.out[2] if s.out is not None else e[2]); s.out=np.array([*s.P2,hd]); F.append(s); continue
            if q['seen'] and q['r'] and not q['cut'] and q['box'][1]>.01:
                s.G=[g for g in getattr(s,'G',[]) if t-g[0]<.85]+[(t,np.log((q['box'][3]-q['box'][1])*1208),q['hid'])]
                v=s.growth(merge(q,road,pose)[0],ego,i)
                s.vr=v; z=abs(v[0])>max(3.5,3*v[1]) and not (v[0]<0 and getattr(s,'lamp',0)>2) and not (v[0]>0 and getattr(s,'lamp',0)<-2) if v else False; s.fast=min(9,getattr(s,'fast',0)+1) if z else max(0,getattr(s,'fast',0)-1)
            if getattr(s,'fast',0)>=3 and not q['mv'] and road.conf>.25:
                q={**q,'mv':1}
                if s.vr: a=road.heading(np.clip(local(e,X)[0],0,60))+e[2]; q['v']=[s.vr[0]*np.cos(a),s.vr[0]*np.sin(a)]
            s.stat=min(15,s.stat+1) if not q['mv'] else max(0,s.stat-3) if q['mv'] else 0; s.ever|=bool(q['mv']) and q['hits']>6; was=getattr(s,'mv',0); s.mv=q['mv']
            if s.first is None: s.first_t=t
            if s.first is None or not q['mv']: s.first=X
            if q['seen'] and q['r']:
                rr,sr=merge(q,road,pose); v=view(q,rr,sr,e,pose); s.box=q['box']; s.hid=q['hid']; s.cut=q['cut']; b=basis(pose)@np.array([1,(v['c']-.5)*1928/2648,0]); z=world(e,np.array([rr,rr*b[1]/b[0]]))
                if was!=s.mv: s.V=[]                                  # starting or stopping invalidates older viewpoints
                v['t']=t; s.V.append(v); s.V=s.V[-90:]; s.n+=1; s.drove=getattr(s,'drove',0)+s.mv; s.seen=t
                if s.mv:
                    near=local(e,z); tan=road.heading(np.clip(near[0],0,60))+e[2]; vel=np.array(q['v']); sp=np.hypot(*vel); a=np.arctan2(vel[1],vel[0]) if sp>1.2 else (s.yaw if s.yaw is not None else tan)
                    if s.K is not None and np.hypot(*s.K[0][2:])>2.5: a=np.arctan2(s.K[0][3],s.K[0][2])
                    al=road.conf>.2 and axis(a,tan)<np.radians(28) and near[0]<65; s.turn+=.25*((0 if al else 1)-s.turn); w=np.clip(1-s.turn*1.6,0,1)
                    dirn=tan if abs(wrap(a-tan))<np.pi/2 else tan+np.pi; goal=a+wrap(dirn-a)*(.85*w)
                    s.yaw=goal if s.yaw is None else s.yaw+np.clip(wrap(goal-s.yaw),-.35,.35)*(.5 if sp>2 else .2); s.yaw=wrap(s.yaw)
                    c0=z+np.array([np.cos(np.arctan2(*(z-e[:2])[::-1])),np.sin(np.arctan2(*(z-e[:2])[::-1]))])*W/2 if s.K is None else s.K[0][:2]
                    p,_=solve([[*c0,s.yaw]],[v],L,W,None,2,8); m=p[0,:2]; ra=np.arctan2(*(m-e[:2])[::-1]); dr=np.hypot(*(m-e[:2]))
                    U=lambda a:np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]]); S=U(ra)@np.diag([v['sx']**2,(.12+.012*dr+(1. if s.cut else 0)+(.5 if s.hid else 0))**2])@U(ra).T
                    if s.K is None:
                        x0=np.r_[m,vel]; s.K=[x0,np.diag([0,0,9.,9.])]; s.K[1][:2,:2]=S; s.kt=t
                    x,Pk=s.K; dt=t-s.kt; s.kt=t; A=np.eye(4); A[0,2]=A[1,3]=dt; ql=.5+1.8*(1-w); Q2=U(s.yaw)@np.diag([2.5**2,ql**2])@U(s.yaw).T; G=np.vstack([np.eye(2)*dt*dt/2,np.eye(2)*dt]); x=A@x; Pk=A@Pk@A.T+G@Q2@G.T
                    def upd(x,Pk,H,z,R,gate=None):
                        y=z-H@x; S_=H@Pk@H.T+R
                        if gate: R=R*max(1,float(y@np.linalg.solve(S_,y))/gate); S_=H@Pk@H.T+R
                        K=Pk@H.T@np.linalg.inv(S_); return x+K@y,(np.eye(4)-K@H)@Pk
                    far_=m-x[:2]; s.miss=getattr(s,'miss',0)+1 if far_@np.linalg.solve(Pk[:2,:2]+S,far_)>12 else 0
                    if s.miss>=3: x=np.r_[m,vel]; Pk=np.diag([0,0,9.,9.]); Pk[:2,:2]=S; s.miss=0; s.out=None      # the box belongs to another car now: start over there
                    x,Pk=upd(x,Pk,np.eye(4)[:2],m,S,6.)
                    nn=np.array([-np.sin(s.yaw),np.cos(s.yaw)]); x,Pk=upd(x,Pk,np.r_[0,0,nn][None],np.zeros(1),np.array([[(.35+1.5*(1-w))**2]]))      # cars don't slide sideways
                    qn=local(e,x[:2]); lc=road.centre(qn[0],qn[1]) if lane and w>.6 and 2<qn[0]<60 else None
                    if lc and abs(qn[1]-lc[0])<1.35:
                        ne=np.array([-np.sin(tan),np.cos(tan)]); off=lc[0]-qn[1]; x,Pk=upd(x,Pk,np.r_[ne,0,0][None],np.array([ne@x[:2]+off]),np.array([[(.45/np.sqrt(min(1,lc[1]*1.6)))**2]]))
                    s.K=[x,Pk]; s.pose=np.r_[x[:2],s.yaw]
                else:
                    s.K=None; s.yaw=None; old=None if s.pose is None else s.pose.copy()
                    if s.pose is not None and len(s.V)<4 and was: s.V[0:0]=[]          # just stopped: start from where it was driving
                    if len(s.V)<4 and old is not None: pass
                    elif len(s.V)>=2:
                        parked(s,road,quick=len(s.V)>12 and len(s.V)%5!=0)
                        if s.drove>=15 and s.turn<.3 and old is not None and axis(s.pose[2],old[2])>.2: s.pose[2]=old[2]   # a car that drove here keeps its heading
            elif s.K is not None and s.mv:
                x,Pk=s.K; dt=t-s.kt; s.kt=t; x=np.r_[x[:2]+x[2:]*dt,x[2:]]; s.K=[x,Pk+np.diag([.3,.3,.3,.3])*dt]; s.pose=np.r_[x[:2],s.yaw]
            if s.pose is None: continue
            if s.out is None or (not s.mv and len(s.V)<4 and not s.ever): s.out=s.pose.copy()
            else:
                if abs(wrap(s.pose[2]-s.out[2]))>np.pi/2: s.out[2]=wrap(s.out[2]+np.pi)      # front/back correction is a flip, never a spin
                k=.75 if s.mv else .3; mvd=k*(s.pose[:2]-s.out[:2])
                if not s.mv:      # a parked car must not glide while its distance firms up: quick sideways, slow along the line of sight
                    ray=s.out[:2]-e[:2]; rr_=np.hypot(*ray); ray=ray/max(rr_,1e-6); al=mvd@ray; sd_=mvd-al*ray; lq=local(e,s.out[:2]); front=road.mid is not None and 0<lq[0]<32 and abs(lq[1]-np.interp(lq[0],road.g,road.mid))<1.7; c1=9. if front else (.05+.004*rr_)*(1+.25*max(0,abs(al)/k-2))+.13*max(0,abs(al)/k-.09*rr_); c2=.10+.004*rr_; h=np.hypot(*sd_); mvd=ray*np.clip(al,-c1,c1)+sd_*min(1,c2/max(h,1e-6))
                s.out=np.r_[s.out[:2]+mvd,wrap(s.out[2]+np.clip(wrap(s.pose[2]-s.out[2])*(.6 if s.mv else .3),-.3,.3))]
            f=face.get(str(i),{}).get(str(q['det'])) if q['seen'] else None; ray=np.arctan2(*(s.pose[:2]-e[:2])[::-1]); s.fv=.97*getattr(s,'fv',0.)
            s.lamp=.97*getattr(s,'lamp',0.)+(0 if not f else 1 if f=='tail' else -1)
            if f: s.fv+=np.sign(np.cos(s.pose[2]-ray))*(1 if f=='tail' else -1)            # lamps: +1 means the fitted axis already points the right way
            if s.mv and s.K and np.hypot(*s.K[0][2:])>3: s.fv=np.clip(s.fv+1.5,-9,9)
            if s.fv<-3 and not s.mv: s.pose[2]=wrap(s.pose[2]+np.pi); s.out[2]=wrap(s.out[2]+np.pi); s.fv=-s.fv
            lq=local(e,s.out[:2]); rd=road.heading(np.clip(lq[0],0,60))+e[2]
            if not s.mv and abs(s.fv)<=2 and road.conf>.3 and road.mid is not None and -1.7<lq[1]-np.interp(lq[0],road.g,road.mid)<12 and axis(s.out[2],rd)<.5 and abs(wrap(s.out[2]-rd))>np.pi/2:
                s.pose[2]=wrap(s.pose[2]+np.pi); s.out[2]=wrap(s.out[2]+np.pi); s.fv=-s.fv      # our side of the road, no lamp evidence: assume it faces our way
            s.signed=abs(s.fv)>2; F.append(s)
        A_=[]; now=[s for s in F if s.kind in VEH and s.age<.05 and s.pose is not None]
        def gone(s):
            """Not seen now. Keep it only if we could not expect to see it, and nothing seen now is the same car."""
            if s.age<.25: return False
            if any(k.first_t>s.seen-.3 and np.hypot(*(k.out[:2]-s.out[:2]))<6 for k in now): return True
            q=local(e,s.out[:2]); L,W,_=s.dims(); c=corners(q[0],q[1],s.out[2]-e[2],L,W)
            if c[:,0].min()<2: return False
            u,_,_=project(pose,c[:,0],c[:,1],np.full(4,.6)); m=(max(0,u.min())+min(1,u.max()))/2
            if u.max()<.06 or u.min()>.94: return False
            hid=any(k.box[0]<m<k.box[2] and np.hypot(*(k.out[:2]-e[:2]))<np.hypot(*q) for k in now); return s.age>(3 if hid else .5)
        for s in F:
            q=local(e,s.out[:2]); far=q[0]>62 or q[0]<-22 or abs(q[1])>32; old=s.age>.8
            if s.kind in VEH:
                if s.seen is None or gone(s): continue
                sure=s.n>=3
                if far or not sure or (old and (s.mv or s.ever or s.n<12)) or (s.mv and s.age>.45): continue
            elif far or s.hits<3 or s.age>.5: continue
            A_.append(s)
        A_=apart(A_,e); out.append((i,road,[dict(u=s.u,k=s.kind,x=float(s.at[0]),y=float(s.at[1]),a=float(s.out[2]),mv=int(s.mv),age=s.age,sure=s.n,ever=int(s.ever),sg=int(getattr(s,'signed',False)),v=float(np.hypot(*s.K[0][2:])) if s.mv and s.K else 0.,box=getattr(s,'box',None) if s.age<.01 else None,hid=getattr(s,'hid',0),cut=getattr(s,'cut',0),pose=pose) for s in A_],[None if l is None else l.copy() for l in road.L],road.p.copy(),[None if l is None else l.copy() for l in road.E],road.edge.copy(),road.mid.copy() if road.mid is not None else None))
    return ego,out
def sat(a,b):
    """Overlap depth of two footprints, and the axis to separate along (0 when apart)."""
    best=(9e9,None)
    for q in (a,b):
        for k in (0,1):
            d=q[k+1]-q[k]; d=d/np.hypot(*d); pa,pb=a@d,b@d; o=min(pa.max(),pb.max())-max(pa.min(),pb.min())
            if o<=0: return 0,None
            if o<best[0]: best=(o,d*np.sign(pb.mean()-pa.mean() or 1))
    return best
def apart(A,e):
    """Two boxes for one car become one; two cars that touch get nudged apart, the less certain one moving."""
    A=sorted(A,key=lambda s:(s.kind not in VEH,s.age>.01,-min(s.n,40),np.hypot(*(s.out[:2]-e[:2])))); keep=[]
    for s in A:
        s.at=s.out[:2].copy()
        if s.kind in VEH:
            L,W,_=s.dims(); dup=False
            for _ in range(2):
                for k in keep:
                    if k.kind not in VEH: continue
                    l,w,_=k.dims(); o,d=sat(corners(*k.at,k.out[2],l,w),corners(*s.at,s.out[2],L,W))
                    if o<=0: continue
                    if o>.55*min(W,w) and np.hypot(*(k.at-s.at))<2.6: dup=True; break
                    s.at=s.at+d*(o+.25)
                if dup: break
            if dup or np.hypot(*(s.at-s.out[:2]))>3.5 or any(k.kind in VEH and sat(corners(*k.at,k.out[2],*k.dims()[:2]),corners(*s.at,s.out[2],L,W))[0]>.05 for k in keep): continue
        keep.append(s)
    return keep
def score(ego,out,leads):
    """Against the picture, the paint and the radar."""
    I=[];cross=[];ov=0;cars=0;E=[];lat=[];yaws={};jit={}
    for (i,_,A,L,p,*_r) in out:
        e=ego[i]; V=[a for a in A if a['k'] in VEH]; cars+=len(V); g=np.arange(-2,76,2.)
        for a,s in enumerate(V):
            LL,W,H=SIZE[s['k']]; q=local(e,[s['x'],s['y']]); c=corners(q[0],q[1],s['a']-e[2],LL,W)
            for b in V[a+1:]: ov+=sat(corners(s['x'],s['y'],s['a'],LL,W),corners(b['x'],b['y'],b['a'],*SIZE[b['k']][:2]))[0]>.1
            if s['box'] and not s['cut'] and not s['hid'] and c[:,0].min()>1:
                u,v,_=project(s['pose'],c[:,0],c[:,1],np.full(4,.5)); l,r=u.min(),u.max(); B=s['box']; I.append((max(0,min(r,B[2])-max(l,B[0]))/(max(r,B[2])-min(l,B[0])),s['mv']))
            if s['mv'] and 2<q[0]<45:
                hit=False;known=False
                for l,pp in zip(L,p):
                    if l is None or pp<.3: continue
                    known=True; d=c[:,1]-np.interp(c[:,0],g,l); hit|=min(d.max(),-d.min())>.15
                if known: cross.append(hit)
            (yaws if not s['mv'] else jit).setdefault(s['u'],[]).append((s['a'],s['x'],s['y']))
        ld=leads.get(str(i)) or {}
        if ld.get('source')=='radar' and 3<ld['gap']<45:
            m=[(q,s) for s in V for q in [local(e,[s['x'],s['y']])] if s['mv']+1 and abs(q[1]-ld['right'])<1.6 and q[0]>0]
            if m: q,s=min(m,key=lambda m:m[0][0]); E.append((ld['gap'],q[0]-SIZE[s['k']][0]/2-ld['gap']-1.52)); lat.append(q[1]-ld['right'])
    I=np.array(I); E=np.array(E).reshape(-1,2); sp=[np.degrees(np.std(np.unwrap(2*np.array([q[0] for q in v]))/2)) for v in yaws.values() if len(v)>8]; mvp=[np.hypot(*np.std(np.array(v)[:,1:],0)) for v in yaws.values() if len(v)>8]
    f=lambda m:f'{np.mean(I[m,0]):.2f} (n{m.sum()})' if m.any() else '-'
    R=dict(cars=cars,overlap_pairs=ov,width_match_moving=f(I[:,1]>0),width_match_parked=f(I[:,1]==0),touching_paint=f'{np.mean(cross):.1%} of {len(cross)}' if cross else '-',parked_yaw_sd=f'{np.median(sp):.1f}°' if sp else '-',parked_wander_m=f'{np.median(mvp):.2f}' if mvp else '-',lead_side=f'{np.median(lat):+.2f} p90 {np.percentile(abs(np.array(lat)),90):.2f}' if lat else '-')
    for lo,hi in ((3,15),(15,27),(27,45)):
        m=(E[:,0]>=lo)&(E[:,0]<hi)
        if m.sum()>5: R[f'radar {lo}-{hi}']=f'med {np.median(E[m,1]):+.1f} p90 {np.percentile(abs(E[m,1]),90):.1f} n{m.sum()}'
    return R
