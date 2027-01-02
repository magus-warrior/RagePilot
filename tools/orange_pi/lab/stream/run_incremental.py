"""Bench only. Reuse installed worker isolation and models, no network or service changes."""
import hashlib,json,os,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
DATA=Path.cwd()
BASE=DATA.parents[1]
LAB=BASE.parent/'claude-world-0101'
AVC=BASE/'night-turn/turn192solo'
PKG=Path.home()/'vision-pi/baseline/sdk/build/lib/python3.11/site-packages'
ROOT=Path.home()/'.local/share/ragepilot-apex/versions/7a12a010ac518c21fd98'
sys.path.insert(0,str(ROOT))
from vision.ipc import worker_command

def command(mode,count):
    cmd=worker_command(ROOT,'int8')
    assert cmd[-5:]==['/usr/bin/python3','-EsB','-m','vision.child','int8']
    mounts={
        'sequence.py':HERE/'sequence.py','crossing.py':HERE.parent/'drive/crossing.py',
        'across.py':HERE.parent/'drive/across.py',
        'turn.h264':AVC/'turn.h264','turn.json':AVC/'turn.json',
        'meta.json':DATA/'meta.json'}
    if mode!='solo':
        mounts.update({'fast_fit.py':HERE/'fast_fit.py','seg.py':HERE/'seg.py','geometry.py':HERE/'geometry.py',
           'cv2':PKG/'cv2','opencv_python.libs':PKG/'opencv_python.libs',
           'depth.rknn':LAB/'model/depth-336x210-fp16.rknn',
           'twin.rknn':LAB/'surface/model/twin-medium-fp.rknn'})
    expected={
       'depth.rknn':'b7181ce0070bc6d11c77af79c8283b5ad41adacad55d965ee5966771a6780b06',
       'twin.rknn':'2dc0a60329c65ab5119ac47bfa855a84f5568d59808f44d340563896c6f3431b',
       'seg.py':'1cf0bf9bfbeaea20abaddec43b12869de31d2e3c621c14233771b9bed35f9d31',
       'geometry.py':'48fbd54672b113dbe928afd11dc33a933c62c2b2dcd67da34c0fc06155936539',
       'turn.h264':'3b19ed3aa5f1616e82d5e864203138e2d51a1ef4eff2d3c4e83526c8f6da32d7',
       'turn.json':'c80ec77c5ecb618a786ec2dbed29888aaf970c7083a3ffa8e2437106ff8aa9f6'}
    args=cmd[:-5]
    for name,path in mounts.items():
        if name in expected:
            assert hashlib.sha256(path.read_bytes()).hexdigest()==expected[name], name
        assert path.exists() and not path.is_symlink()
        args+=['--ro-bind',str(path),'/app/'+name]
    return args+cmd[-5:-2]+['sequence',mode,str(count)]

def irq():
    lines=Path('/proc/interrupts').read_text().splitlines()
    return [sum(map(int,l.split()[1:len(lines[0].split())+1])) for l in lines if 'fdab0000.npu' in l]

def main():
    mode,count,name=sys.argv[1:]
    count=int(count)
    assert mode in ('solo','four','six') and 0<count<=720
    cmd=command(mode,count)
    if name=='check':print('inputs verified');return
    if not name or Path(name).name != name or name in ('.', '..'):
        raise ValueError('Use a fresh output directory name')
    out=DATA/name
    out.mkdir()
    subprocess.run([sys.executable,'-B',HERE/'npu_window.py'],check=True)
    from incremental_review import StreamReview
    assert mode=='four'
    review=StreamReview()
    totals={}
    with (out/'records.jsonl').open('x') as log,subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE) as child:
        try:
            for raw in child.stdout:
                now=time.monotonic_ns()
                r=json.loads(raw)
                if 'start' in r:
                    before=irq()
                    print(time.strftime('%T'),name,r,flush=True)
                if 'kind' in r:
                    r['returned']=now
                    r['ms']=round((now-r['stamp'])/1e6,3)
                    review.accept(r)
                if 'end' in r:
                    totals=r
                    totals['irq']=[x-y for x,y in zip(irq(),before,strict=True)]
                    print(time.strftime('%T'),name,totals,flush=True)
                    (out/'summary.json').write_text(json.dumps(totals))
                log.write(json.dumps(r,separators=(',',':'))+'\n')
        finally:
            if child.wait(timeout=10):raise SystemExit('sequence failed')
    assert totals['stats']['decoded']==count
if __name__=='__main__':main()
