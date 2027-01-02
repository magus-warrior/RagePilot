from pathlib import Path
import numpy as np,json,sys
def records(here):
    log=[json.loads(s) for s in (Path(here)/'records.jsonl').read_bytes().splitlines()]
    assert log[0]['count']==720 and log[-1]['stats']['decoded']==720
    items={}
    for row in log[1:-1]:
        mode=row['kind']
        assert row['i'] not in items.setdefault(mode,{})
        assert row['stamp']<=row['decoded']<row['returned']
        items[mode][row['i']]=row
    return log[-1],items['camera'],items.get('aux',{})
def q(v):
    return [round(float(y),1) for y in np.percentile(v,[50,95,99])] if len(v) else []
def valid(camera,row):
    i=row['i']
    c=camera.get(i)
    if not c or not row['matched']:return False
    assert row['stamp']==c['stamp'] and row['decoded']==c['decoded']
    return max(row['returned'],c['returned'])-row['stamp']<=250_000_000
def show(name):
    summary,camera,aux=records(name)
    print(name,'camera',sum(r['ms']<=250 for r in camera.values()),q([r['ms'] for r in camera.values()]),'board CPU %',summary['cpu'],'peak C',summary['peak'])
    for a,b in [(0,720),(264,720),(546,720)]:
        data=[r for i,r in aux.items() if a<=i<b]
        if not data:continue
        good=[r for r in data if valid(camera,r)]
        print(' ',a,b,'returned',len(data),'valid matched',len(good),'latency',q([r['ms'] for r in data]),'timely metric',sum(bool(r['estimates']) for r in good))
        if a==264:
            for k in ('depth','surface','fit'):
                if k in data[0]:print(' ',k,q([(r[k][1]-r[k][0])*1e-6 for r in data]))
if __name__=='__main__':
    for name in sys.argv[1:]:show(name)
