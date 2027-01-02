from pathlib import Path
import json,collections,statistics
total=collections.Counter()
for clip in ['night','queue','traffic','rain','turn','cross','walk','rider']:
 rows=json.loads((Path(clip)/'drive.json').read_text())['frames']
 a,b={},{}
 changes=collections.Counter()
 raw,fit=[],[]
 for i,r in enumerate(rows):
  for kind,tracks in [('objects',a),('smooth',b)]:
   last=set(tracks)
   tracks.clear()
   tracks.update({o[0]:o[9][:2] for o in r[kind] if o[9]})
   changes[kind]+=len(last^tracks.keys())
   total[kind+' samples']+=len(tracks)
  raw.append(a.copy());fit.append(b.copy())
  total['interpolated']+=sum(1 for o in r['smooth'] if o[11] and o[9])
  total['frames']+=1
  if i>=2:
   ids=set.intersection(*(set(x) for x in raw[-3:]+fit[-3:]))
   for key in ids:
    for name, series in [('raw',raw),('fit',fit)]:
     diff=sum((r[key][0]*w for r,w in zip(series[-3:],[1,-2,1])))
     changes[name+'-sum']+=abs(diff)
    changes['triples']+=1
 print(clip,len(rows),min(s['speed'] for s in rows if 'speed' in s),max(s['speed'] for s in rows if 'speed' in s),changes)
 total.update(changes)
print(total)
print('matched mean absolute longitudinal second difference (m)',total['raw-sum']/total['triples'],total['fit-sum']/total['triples'])
