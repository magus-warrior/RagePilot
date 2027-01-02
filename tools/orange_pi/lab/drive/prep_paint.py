"""Extract paint, glass and one-sided lamps from recorded video. Only aggregate features are retained."""
import sys
from pathlib import Path
import subprocess,json
import numpy as np
from hashlib import sha256
def extract(clip, records, video):
    width,height=964,604
    target={x['i']:x for x in records}
    frames={}
    with subprocess.Popen(['ffmpeg','-v','error','-nostdin','-threads','2','-i',str(video),'-filter_threads','1','-pix_fmt','rgb24','-threads','1','-f','rawvideo','-'],stdout=subprocess.PIPE) as job:
        for i in range(max(target)+1):
            raw=job.stdout.read(width*height*3)
            if len(raw)!=width*height*3: raise ValueError('end of video')
            if i not in target:continue
            frame=np.frombuffer(raw,np.uint8).reshape(height,width,3)
            frames[i]={}
            for q in target[i]['t']:
                if q['k'] not in (2,7,5) or not q['seen']:continue
                l,t,r,b=np.rint(np.array(q['box'])*[width,height,width,height]).astype(int)
                if r-l<25 or b-t<16:continue
                color=frame[t:b,l:r].astype(np.float32)
                h,w,_=color.shape
                rr,gg,bb=color.transpose(2,0,1)
                body=color[int(.51*h):int(.76*h),int(.24*w):int(.76*w)]
                glass=color[int(.22*h):int(.39*h),int(.3*w):int(.66*w)]
                p=np.median(body,axis=(0,1)); g=np.median(glass,axis=(0,1))
                light=((rr>135)&(rr>1.8*gg)&(rr>1.65*bb))[int(.18*h):int(.7*h)]
                amber=((rr>140)&(gg>55)&(rr>1.18*gg)&(gg>1.9*bb))[int(.38*h):int(.75*h)]
                def edges(a):return [int(a[:,:w//4].sum()),int(a[:,-w//4:].sum())]
                frames[i][q['det']]=[int(p.mean()),int(p.max()-p.min()),int(g.mean()),*edges(light),*edges(amber)]
        job.stdout.read()
        if job.wait(): raise RuntimeError('decoder failed')
    return {'video':sha256(video.read_bytes()).hexdigest(),'frames':frames}
if __name__=='__main__':
    name=sys.argv[1]
    inp=Path('../edition-7/inputs')/f'obs-{name}.json'
    video=Path('../../v5')/name/'view.mp4'
    data=extract(name,json.loads(inp.read_bytes())['rows'],video)
    Path(name+'-features.json').write_text(json.dumps(data,separators=(',',':')))
    print(name,data['video'],len(data['frames']))
