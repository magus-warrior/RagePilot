"""One MPP decode. Detector gets its own original latest frame slot. Auxiliary models sample at fixed phase."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from threading import Thread, Event, Lock
import sys, os, time, json, resource, math, base64, zlib, queue
from vision.child import isolate
from vision.mailbox import Stream
from vision.decoder import decode_loop, random_access
from vision.worker import inference_loop
from vision.results import Display
from vision.transport import Source, KEY, LIMIT
from vision.thermal import peak_temp
import numpy as np
import crossing
mode, n=sys.argv[1], int(sys.argv[2])
step={'solo':0,'four':4,'six':6}[mode]
wire,detector=isolate('int8')
lock=Lock()
ns=time.monotonic_ns
def emit(**values):
    raw=json.dumps(values,separators=(',',':'),allow_nan=False).encode()+b'\n'
    with lock:
        wire.write(raw)
        wire.flush()

def packets():
    data=Path('turn.h264').read_bytes()
    index=json.loads(Path('turn.json').read_bytes())
    video,=index['streams']
    assert [video[x] for x in ('width','height','has_b_frames')]==[526,330,0]
    pos=0
    out=[]
    for packet in index['packets']:
        size=int(packet['size'])
        assert int(packet['pos'])==pos and 0<size<=LIMIT
        bits=data[pos:pos+size]
        flags=KEY if 'K' in packet['flags'] else 0
        assert not flags or random_access(bits,'h264')
        out.append((flags,bits))
        pos+=size
    assert len(out)==720 and pos==len(data) and out[0][0]
    return out

frames=packets()
meta=json.loads(Path('meta.json').read_bytes())
ego=meta['ego']
ref={r['i']:r for r in meta['rows']}
ready=Event()
fault=Event()
session=os.urandom(16).hex()
display=Display()
display.bind(session)
stream=Stream()
slots=queue.Queue(1)
boxes={}
aux_drops=0
def decoded(frame,layout):
    global aux_drops
    if step and frame.source.seq%step==0:
        try:slots.put_nowait(frame)
        except queue.Full:aux_drops+=1

def completed(frame,packet,fresh,timing):
    if not fresh:return
    src=frame.source
    now=ns()
    if not display.accept(packet,src,(526,330),now):return
    obj=[[o['id'],o['class'],o['score'],*o['xyxy']] for o in display.visible(src,now)
         if o['observation_age_us']==0 and o['class'] in (0,1,2,3,5,7)]
    boxes[src.seq]=(src.eof_ns,obj)
    assert stream.take_result(frame.epoch)==packet
    emit(kind='camera',i=src.seq,stamp=src.eof_ns,decoded=frame.decoded_ns,objects=obj)

if step:
    import seg,geometry,fast_fit
    from vision.fast import Color
    from vision.rockchip import Input,Output,Run,call,Handle
    import ctypes as c
    seg.SDK=Path('/app/rk')
    seg.cv2.setNumThreads(1)
    color=Color()
    class Checked(seg.Net):
        def measure(self,rgb):
            start=ns()
            x=self.prep(rgb)
            assert x.flags.c_contiguous and x.dtype==np.uint8
            run=Run(0,0,1000,-1)
            stamp=Handle()
            y=[np.empty(o['shape'],np.float32) for o in self.out]
            m=len(y)
            buf=(Output*m)(*[Output(1,1,j,v.ctypes.data,v.nbytes) for j,v in enumerate(y)])
            call(self.lib.rknn_inputs_set,self.ctx,1,c.byref(Input(0,x.ctypes.data,x.nbytes,0,3,1)))
            call(self.lib.rknn_run,self.ctx,c.byref(run))
            call(self.lib.rknn_outputs_get,self.ctx,m,buf,c.byref(stamp))
            try:
                assert run.frame==stamp.value
                assert all(o.buf==v.ctypes.data and o.size==v.nbytes for o,v in zip(buf,y,strict=True))
            finally:call(self.lib.rknn_outputs_release,self.ctx,m,buf)
            data=(y[0][0,1]>y[0][0,0]).astype(np.uint8) if self.lane else y[0].reshape(self.h,self.w)
            assert np.isfinite(data).all()
            return data,start,ns()
    depth=Checked('depth.rknn',2)
    surface=Checked('twin.rknn',4)
    blank=np.zeros((330,526,3),np.uint8)
    assert depth.measure(blank)[0].shape==(210,336)
    assert surface.measure(blank)[0].shape==(384,640)

def metric(d,pose,obj,cells):
    # Same calibrated corridor and robust disparity fit as the full-resolution replay.
    fit=fast_fit.fit(d,cells,obj)
    if not fit:return []
    a,b,err,count=fit
    out=[]
    for uid,k,score,l,t,r,v in obj:
        if k not in (2,7) or score<.35:continue
        h,w=d.shape
        x0,x1=int((.7*l+.3*r)*w),int((.3*l+.7*r)*w)+1
        y0,y1=int((.65*t+.35*v)*h),int((.2*t+.8*v)*h)+1
        u=(np.arange(x0,x1)+.5)/w
        z=(np.arange(y0,y1)+.5)/h
        sr,sp,sa=map(math.sin,pose[:3])
        cr,cp,ca=map(math.cos,pose[:3])
        def ray(u,v):
            x=(u-.5)*1928/2648
            y=(v-.5)*1208/2648
            c=ca+sa*x
            return cp*c-sp*y,cr*(sp*c+cp*y)-sr*(ca*x-sa)
        X,Z=ray(u[None,:],z[:,None])
        rd=np.median(X*a/np.maximum(d[y0:y1,x0:x1]-b,a/200))
        X,Z=ray((l+r)/2,v)
        rg=pose[3]*X/Z if Z>.001 and v<.985 else None
        out.append([uid,round(float(rd),3),round(rg,3) if rg else None,round(err,4)])
    return out

def joined(frame,depth_data,surface_data,cells):
    src=frame.source
    i=src.seq
    d,ds,de=depth_data
    mask,ss,se=surface_data
    match=boxes.get(i)
    out=[]
    start=ns()
    if match and i in ref:
        assert match[0]==src.eof_ns
        out=metric(d,ref[i]['pose'],match[1],cells)
    emit(kind='aux',i=i,stamp=src.eof_ns,decoded=frame.decoded_ns,
         depth=[ds,de],surface=[ss,se],fit=[start,ns()],matched=bool(match),estimates=out,
         mask=base64.b64encode(zlib.compress(np.packbits(mask),1)).decode())

def auxiliary():
    try:
        os.sched_setaffinity(0,os.sched_getaffinity(0)&{4,5,6,7})
        with ThreadPoolExecutor(2) as pool, ThreadPoolExecutor(1) as post:
            last=None
            while (frame:=slots.get()) is not None:
                i=frame.source.seq
                rgb=color(frame.image)
                fd=pool.submit(depth.measure,rgb)
                fs=pool.submit(surface.measure,rgb)
                cells=fast_fit.strip((210,336),ref[i]['pose']) if i in ref else None
                d,s=fd.result(),fs.result()
                if last:last.result()
                last=post.submit(joined,frame,d,s,cells)
            if last:last.result()
    except Exception:
        import traceback
        traceback.print_exc()
        fault.set()

def cpu():
    ticks=[int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
    return np.array([sum(ticks),sum(ticks[3:5])])

workers=[Thread(target=decode_loop,args=(stream,decoded)),Thread(target=inference_loop,args=(stream,ready,completed,detector))]
if step:workers.append(Thread(target=auxiliary))
for t in workers:t.daemon=True;t.start()
try:
    assert ready.wait(8) and not stream.stats['model_unavailable']
    emit(start=mode,count=n)
    time.sleep(.07)
    temp=[]
    ticks=cpu()
    wall=time.monotonic()
    proc=time.process_time()
    for i,(flags,bits) in enumerate(frames[:n]):
        if i%20==0:
            temp.append(peak_temp())
            assert temp[-1]<58 and not fault.is_set()
        time.sleep(max(0.,wall+.05*i-time.monotonic()))
        now=ns()
        src=Source(session,40082+i,i,now,flags,now)
        assert stream.offer(src,bits)
    elapsed=time.monotonic()-wall
    total,idle=cpu()-ticks
    time.sleep(.40)
finally:
    stream.close()
    if step and not fault.is_set():slots.put(None,timeout=1.)
    for t in workers:t.join(3)
    if step:surface.close();depth.close()
assert not fault.is_set() and not any(t.is_alive() for t in workers)
emit(end=mode,stats=dict(stream.stats),drops=aux_drops,peak=max(temp),fps=round((n-1)/elapsed,3),
     cpu=round(float(100*(1-idle/total)),2),cores=round((time.process_time()-proc)/elapsed,2),
     rssMiB=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,1))
