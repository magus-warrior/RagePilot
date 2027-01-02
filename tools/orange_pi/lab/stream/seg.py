"""Surface labels on the NPU.
seg.py bench model.rknn core            timing and agreement with the full-precision model on the sample frames
seg.py run model.rknn clip start stop step core    saves one label image per frame in <clip>-<model>/"""
import sys,time,subprocess,ctypes as c,numpy as np,cv2
from pathlib import Path
sys.path.insert(0,str(Path.home()/'vision-pi'))
from vision.rockchip import api,call,Handle,Tensor,Input,Output,Run,U32
SDK=Path.home()/'vision-pi/baseline/sdk'
def pad(x640): # 640x400 frame -> the 16:9 view with grey bars this network was trained on. Image row = v*400-28
    y=np.full((384,640,3),114,np.uint8); y[12:372]=x640[40:400]; return y
def temp(): return max(int(q.read_text()) for q in Path('/sys/class/thermal').glob('thermal_zone*/temp'))/1000
class Net:
    def __init__(self,path,core=1):
        self.lib=api(SDK/'librknnrt.so'); self.ctx=Handle(); b=Path(path).read_bytes()
        call(self.lib.rknn_init,c.byref(self.ctx),b,len(b),0,None); call(self.lib.rknn_set_core_mask,self.ctx,core)
        n=(U32*2)(); call(self.lib.rknn_query,self.ctx,0,c.byref(n),8); q=lambda k,i:(lambda t:(call(self.lib.rknn_query,self.ctx,k,c.byref(t),c.sizeof(t)),t.metadata())[1])(Tensor(index=i))
        self.inp=q(1,0); self.out=[q(2,i) for i in range(n[1])]; _,self.h,self.w,_=self.inp['shape']; self.lane='lane' in Path(path).name or 'twin' in Path(path).name
    def prep(self,im): # rgb frame, any size
        if self.lane: return pad(cv2.resize(im,(640,400),interpolation=cv2.INTER_AREA))
        return cv2.resize(im,(self.w,self.h),interpolation=cv2.INTER_AREA)
    def raw(self,x):
        call(self.lib.rknn_inputs_set,self.ctx,1,c.byref(Input(0,x.ctypes.data,x.nbytes,0,3,1))); call(self.lib.rknn_run,self.ctx,c.byref(Run(0,0,5000,-1)))
        n=len(self.out); Y=[np.empty(o['shape'],np.float32) for o in self.out]; o=(Output*n)(*[Output(1,1,i,y.ctypes.data,y.nbytes) for i,y in enumerate(Y)]); call(self.lib.rknn_outputs_get,self.ctx,n,o,None)
        us=c.c_int64(); call(self.lib.rknn_query,self.ctx,4,c.byref(us),8); self.ms=us.value/1e3; call(self.lib.rknn_outputs_release,self.ctx,n,o); return Y
    def __call__(self,im): return self.raw(self.prep(im))
    def close(self): call(self.lib.rknn_destroy,self.ctx)
def labels(Y): # area/class map, lane map or None
    return (Y[0][0].argmax(0).astype(np.uint8),Y[1][0].argmax(0).astype(np.uint8)) if len(Y)==2 else (Y[0][0].argmax(0).astype(np.uint8),None)
if __name__=='__main__':
    path=sys.argv[2]
    if sys.argv[1]=='bench':
        n=Net(path,int(sys.argv[3])); print(path,n.inp['shape'],[o['shape'] for o in n.out]); d=[];w=[];agree=[];iou=[]
        import onnxruntime as ort; name=Path(path).stem.rsplit('-',1)[0]; o=ort.SessionOptions(); o.intra_op_num_threads=4
        ref=ort.InferenceSession({'pp':'get/pp_liteseg_cityscapes.onnx','pid':'get/pidnet_s.onnx'}.get(name,f'model/{name}.onnx'),o)
        M,S=(np.array([123.675,116.28,103.53]),np.array([58.395,57.12,57.375])) if not n.lane else (0,255)
        for p in sorted(Path('frames').glob('*.png'))[::2]:
            x=n.prep(cv2.imread(str(p))[:,:,::-1]);
            for _ in range(6): t=time.perf_counter(); Y=n.raw(x); w.append((time.perf_counter()-t)*1e3); d.append(n.ms)
            Z=ref.run(None,{ref.get_inputs()[0].name:((x-M)/S).astype(np.float32).transpose(2,0,1)[None]}); a,b=Y[0][0].argmax(0),Z[0][0].argmax(0); r,s=(a==0,b==0) if not n.lane else (a>0,b>0)
            agree.append((a==b).mean()); iou.append((r&s).sum()/max(1,(r|s).sum()))
        print(f'device p50 {np.median(d):.1f} p95 {np.percentile(d,95):.1f} ms, with copy p50 {np.median(w):.1f} ms, all-label agreement {np.mean(agree):.3f}, road overlap mean {np.mean(iou):.3f} worst {min(iou):.3f}, {temp():.0f} C'); n.close()
    else:
        from trial import SRC
        clip=sys.argv[3]; a,b,s,core=map(int,sys.argv[4:8]); n=Net(path,core); out=Path(f'{clip}-{Path(path).stem}'); out.mkdir(exist_ok=True); W,H=(640,400) if n.lane else (n.w,n.h); T=[]
        p=subprocess.Popen(['ffmpeg','-v','error','-r','20','-i',str(SRC[clip]),'-vf',f'scale={W}:{H}:flags=area','-frames:v',str(b),'-f','rawvideo','-pix_fmt','rgb24','-'],stdout=subprocess.PIPE)
        for i in range(b):
            r=p.stdout.read(W*H*3)
            if len(r)<W*H*3: break
            if i<a or (i-a)%s: continue
            x=np.frombuffer(r,np.uint8).reshape(H,W,3); x=pad(x) if n.lane else x; A,B=labels(n.raw(x)); T.append(n.ms)
            cv2.imwrite(str(out/f'{i:04}.png'),A if B is None else A+2*B)
            if temp()>75: raise SystemExit('hot')
        p.stdout.close(); p.wait(); print(clip,len(T),f'p50 {np.median(T):.1f} p95 {np.percentile(T,95):.1f} ms {temp():.0f} C'); n.close()
