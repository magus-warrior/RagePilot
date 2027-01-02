"""Relative depth -> metres, using the calibrated road plane directly ahead of the car.

Axes: x forward, y right, z up from the road. Origin is the road point below the camera.
The pose maths matches lab/map_scene.project (1928x1208 image, 2648 px focal length).
"""
import numpy as np
W,H=504,322

def rays(pose,w=W,h=H):
    """Per pixel direction scaled so direction * optical depth is the metric point."""
    sr,sp,sy=np.sin(pose[:3]); cr,cp,cy=np.cos(pose[:3])
    u=((np.arange(w)+.5)/w-.5)*1928/2648; v=((np.arange(h)+.5)/h-.5)*1208/2648
    u,v=np.meshgrid(u,v)
    c,a=cy+sy*u,cy*u-sy
    x,b=cp*c-sp*v,sp*c+cp*v
    return x,cr*a+sr*b,cr*b-sr*a            # forward, right, down

def boxes(shape,objects,grow=.01):
    m=np.zeros(shape,bool); h,w=shape
    for o in objects:
        if o[2]<.3: continue
        l,t,r,b=o[3:7]
        m[max(0,int((t-grow)*h)):int((b+grow)*h)+1,max(0,int((l-grow)*w)):int((r+grow)*w)+1]=1
    return m

def fit(d,pose,objects,near=4.5,far=22,half=1.4):
    """Robust a,b in disparity = a/depth + b over visible road in the car's own corridor."""
    x,y,z=rays(pose,d.shape[1],d.shape[0]); height=pose[3]
    down=z>1e-3; s=np.where(down,height/np.where(down,z,1),0)
    road=down&(s*x>near)&(s*x<far)&(abs(s*y)<half)&~boxes(d.shape,objects)
    inv=(z/height)[road]; val=d[road]
    if road.sum()<250 or np.ptp(inv)<.04: return None
    w=np.ones(len(inv))
    for _ in range(12):
        A=np.stack([inv,np.ones_like(inv)],1)*w[:,None]
        a,b=np.linalg.lstsq(A,val*w,rcond=None)[0]
        e=abs(val-a*inv-b); k=max(1.5*np.median(e),.02); w=np.sqrt(np.where(e<k,1,k/np.maximum(e,k)))
    if a<=0: return None
    err=np.median(abs(a/np.maximum(val-b,1e-3)*inv-1))
    return a,b,float(err),int(road.sum())

def points(d,pose,a,b,limit=60):
    x,y,z=rays(pose,d.shape[1],d.shape[0]); depth=a/np.maximum(d-b,a/200)
    return np.stack([x*depth,y*depth,pose[3]-z*depth],-1),depth<limit
