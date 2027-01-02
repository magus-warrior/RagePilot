"""Same robust regression as geometry.fit. Compute the narrow road strip while the NPU is working."""
import numpy as np

def strip(shape, pose):
    h,w=shape
    sr,sp,sa=np.sin(pose[:3]); cr,cp,ca=np.cos(pose[:3])
    u=((np.arange(w)+.5)/w-.5)*1928/2648
    v=(((np.arange(h)+.5)/h-.5)*1208/2648)[:,None]
    c,a=ca+sa*u,ca*u-sa
    x,b=cp*c-sp*v,sp*c+cp*v
    y,z=cr*a+sr*b,cr*b-sr*a
    inv=z/pose[3]
    mask=(z>1e-3)&(x>4.5*inv)&(x<22*inv)&(np.abs(y)<1.4*inv)
    j,i=np.nonzero(mask)
    return j,i,inv[j,i]

def fit(d,cells,objects):
    j,i,inv=cells
    h,w=d.shape
    keep=np.ones(i.shape,bool)
    for o in objects:
        if o[2]<.3:continue
        l,t,r,b=o[3:7]
        keep&=(j<int((t-.01)*h))|(j>int((b+.01)*h))|(i<int((l-.01)*w))|(i>int((r+.01)*w))
    x=inv[keep]; y=d[j[keep],i[keep]].astype(float)
    if len(x)<250 or np.ptp(x)<.04:return None
    # Solve the same two-parameter weighted least squares using centered moments.
    y0=y.mean()
    w=np.ones_like(x)
    for _ in range(12):
        n=w.sum()
        mean=(w*x).sum()/n
        dx=x-mean
        wx=w*dx
        a=(wx*(y-y0)).sum()/(wx*dx).sum()
        b=(w*y).sum()/n-a*mean
        e=abs(y-(a*x+b))
        k=max(1.5*np.median(e),.02)
        w=np.minimum(1.,k/np.maximum(e,k))
    if not a>0:return None
    return a,b,float(np.median(abs(a/np.maximum(y-b,1e-3)*x-1))),len(x)
