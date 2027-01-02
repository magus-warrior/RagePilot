"""Road surface map from camera labels. Causal: update N uses labels and poses from updates <= N only.
surface.py clip [stop] -> surf-<clip>.npz and added to out/<clip>.json as `s` (one packed tile per update)

Each ground cell ahead is looked up in the label image and keeps a running score, so a surface stays known
after a car covers it or after it passes behind us. Pixels on a detected vehicle or person say nothing."""
import sys,json,base64,zlib,time,numpy as np,cv2
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'drive')); from place import project,local,corners,SLOPE
C=.25; N=224           # 56 m square tile, 0.25 m cells
FAR=42; VEH=(0,1,2,3,5,7)
def boxmask(r,shape,row,grow=.006,below=0):
    m=np.zeros(shape,bool); h,w=shape
    for t in r['t']:
        if not t['seen'] or t['k'] not in VEH: continue
        b=t['box']; g=(b[3]-b[1])*below; m[max(0,int(row(b[1]-grow))):max(0,int(row(b[3]+grow+g))+1),max(0,int((b[0]-grow)*w)):int((b[2]+grow)*w)+1]=1
    return m
def height(r,f):
    """Road height ahead from the driving model's lane lines, same share as vehicle placement uses."""
    z=[l for l in r['lines'] if len(l)>3]
    return -np.mean([np.interp(f,[q[0] for q in l],[q[2] for q in l])-l[0][2] for l in z],0)*SLOPE if z else f*0
class Map:
    def __init__(s,ego):
        s.o=np.floor((ego[:,:2].min(0)-60)/C).astype(int); n=np.ceil((ego[:,:2].max(0)+60)/C).astype(int)-s.o
        s.road=np.zeros(n,np.float32); s.paint=np.zeros(n,np.float32); s.soft=np.zeros(n,np.float32)
    def add(s,r,ego,A,P):
        """A: bit0 area, bit1 line (640x384 padded view). P: 19-class daytime labels or None."""
        e=ego[r['i']]; c,si=np.cos(e[2]),np.sin(e[2]); k=int(FAR/C)+4; cx,cy=(np.floor(np.array([e[0]+c*FAR/2,e[1]+si*FAR/2])/C)).astype(int)
        gx,gy=np.meshgrid(np.arange(cx-k,cx+k),np.arange(cy-k,cy+k),indexing='ij'); q=local(e,np.stack([(gx+.5)*C,(gy+.5)*C],-1)); f,l=q[...,0],q[...,1]
        ok=(f>2.6)&(f<FAR)&(abs(l)<20); gx,gy,f,l=gx[ok],gy[ok],f[ok],l[ok]; u,v,_=project(r['pose'],f,l,height(r,f))
        q=np.stack(np.meshgrid(np.arange(-3.2,1.8,C/2),np.arange(-1.2,1.21,C/2)),-1).reshape(-1,2); t=np.floor(np.stack([e[0]+q[:,0]*c-q[:,1]*si,e[1]+q[:,0]*si+q[:,1]*c],1)/C).astype(int)-s.o; s.road[t[:,0],t[:,1]]=np.maximum(s.road[t[:,0],t[:,1]],2)   # we are standing on it
        row=lambda v:v*400-28; x=(u*640).astype(int); y=row(v).astype(int); ok=(x>=2)&(x<638)&(y>14)&(y<370); gx,gy,f,l,x,y,u,v=[a[ok] for a in (gx,gy,f,l,x,y,u,v)]
        hide=boxmask(r,(384,640),row)[y,x]; near=boxmask(r,(384,640),row,.012,.45)[y,x];   # the network avoids the gap at a bumper, which is still road
        area=(A&1)>0; line=(A&2)>0
        # a line has width zero for driving purposes, count it as surface when surface lies on both sides of it
        fill=cv2.morphologyEx(area.astype(np.uint8),cv2.MORPH_CLOSE,np.ones((5,9),np.uint8))>0
        a=(area|(line&fill))[y,x]; p=line[y,x]; w=np.clip(10/f,.25,1.4)*~hide; i=(gx-s.o[0],gy-s.o[1])
        b=None if P is None else P[np.minimum(511,(v*512).astype(int)),np.minimum(511,(u*512).astype(int))]
        no=np.where(near|(b==0 if b is not None else False),0,-.45)      # by day, pavement seen by the second model is not a verge
        old=s.road[i]; old=np.where(near&(old<0),old*.8,old)      # a car standing there disproves an earlier 'not road'
        s.road[i]=np.clip(old+np.where(a,.55,no)*w,-3,3); s.paint[i]=np.clip(s.paint[i]+np.where(p,.9,-.35)*w*(f<30),0,3)
        if P is not None:
            g=np.isin(b,(1,8,9)); o=b==0   # sidewalk, plants, grass / pavement
            s.soft[i]=np.clip(s.soft[i]+(np.where(o,.5,0)-np.where(g,.5,0))*w,-3,3)
    def tile(s,e):
        """Cells around the car, 4 bits each for surface and paint (and pavement/verge by day)."""
        x,y=(np.floor(np.array([e[0]+14*np.cos(e[2]),e[1]+14*np.sin(e[2])])/C)).astype(int)-N//2; a,b=x-s.o[0],y-s.o[1]; c=lambda m:np.pad(m[max(0,a):a+N,max(0,b):b+N],((max(0,-a),0),(max(0,-b),0)))
        out=[]
        for m,lo,hi in ((s.road,-2,2),(s.paint,0,2.4),(s.soft,-2,2)):
            t=c(m); z=np.zeros((N,N),np.float32); z[:t.shape[0],:t.shape[1]]=t; out.append(z)
        return x,y,out
def tidy(m,g=1.7,reach=4.):
    """Smooth the edge and bridge gaps of about a metre that a car hid. Larger unknown areas stay unknown."""
    k=(abs(m)>.3).astype(np.float32); f=lambda a,q:cv2.GaussianBlur(a,(0,0),q); near=f(m,g); wide=f(m,reach)/np.maximum(f(k,reach),.05); seen=np.clip(f(k,g)*1.6,0,1); fill=np.clip(f(k,reach)*3-1.15,0,1)
    return near*seen+wide*fill*(1-seen)
def unlined(p,r_,x,y):
    """Drop paint beside a lane line the driving model already draws, so a line never shows twice."""
    e=r_['e']; m=np.zeros((N,N),np.uint8); G=np.arange(len(next((l[1] for l in r_['L'] if l),[])))*3.-12; c,s_=np.cos(e[2]),np.sin(e[2])
    for l in r_['L']:
        if not l: continue
        q=np.array(l[1]); X=(e[0]+G*c-q*s_)/C-x; Y=(e[1]+G*s_+q*c)/C-y; cv2.polylines(m,[np.round(np.stack([Y,X],1)).astype(np.int32)],False,1,7)
    return np.where(m>0,0,p)
def quant(m,signed): return np.clip(np.round(m/2*7)+8,1,15).astype(np.uint8) if signed else np.clip(np.round(m/2.4*15),0,15).astype(np.uint8)
def main(clip,stop=None,out='out'):
    d=json.load(open(f'in/obs-{clip}.json')); ego=np.array(d['ego']); scene={r['i']:r for r in json.load(open(f'in/{clip}.json'))}; M=Map(ego); R=[]; T=[]; keep=[]
    for r in d['rows']:
        i=r['i']
        if stop and i>stop: break
        q=Path(f'{clip}-twin-medium-fp/{i:04}.png'); pp=Path(f'{clip}-pp-fp/{i:04}.png'); t=time.perf_counter()
        M.add(r,ego,cv2.imread(str(q),0),cv2.imread(str(pp),0) if pp.exists() else None); x,y,(a,p,o)=M.tile(ego[i]); s=scene[i]; a,o=tidy(a),tidy(o); p=cv2.GaussianBlur(unlined(p,s,x,y),(0,0),.7)
        T.append((time.perf_counter()-t)*1e3); b=np.concatenate([(quant(a,1)|quant(p,0)<<4).ravel(),quant(o,1).ravel()]) if pp.exists() else (quant(a,1)|quant(p,0)<<4).ravel()
        keep.append(b.copy()); s['s']=[int(x),int(y),base64.b64encode(zlib.compress(b.tobytes(),9)).decode()]; R.append(s)
    if stop: return keep
    Path(out).mkdir(exist_ok=True); Path(f'{out}/{clip}.json').write_text(json.dumps(R,separators=(',',':'),allow_nan=False)); np.savez_compressed(f'surf-{clip}.npz',road=M.road,paint=M.paint,soft=M.soft,o=M.o)
    print(clip,len(R),f'map step p50 {np.median(T):.0f} p95 {np.percentile(T,95):.0f} ms',Path(f'{out}/{clip}.json').stat().st_size//1024,'KB'); return keep
if __name__=='__main__': main(sys.argv[1])
