"""Offline fit using adjacent frames on both sides. Never used by a live process."""
import collections
import math
from statistics import median


def spans(samples, gap):
  group=[]
  for p in samples:
    if group and p[0]-group[-1][0]>gap:
      yield group
      group=[]
    group.append(p)
  if group: yield group


def fit(data, frame, radius):
  # Local linear regression avoids the constant-speed lag of a trailing average.
  # Reweight large residuals to limit the effect of wobbly contact points.
  samples=[(i-frame,v) for i,v in data if abs(frame-i)<=radius]
  tt=[t for t,_ in samples]
  ww=[(1-(abs(t)/(radius+1))**3)**3 for t in tt]
  def line(y,weights):
    s=sum(weights)
    x0=sum(w*t for w,t in zip(weights,tt))/s
    y0=sum(w*z for w,z in zip(weights,y))/s
    slope=sum(w*(t-x0)*(z-y0) for w,t,z in zip(weights,tt,y))/max(1e-10,sum(w*(t-x0)**2 for w,t in zip(weights,tt)))
    return y0-x0*slope,slope
  result=[]
  for values in zip(*(v for _,v in samples)):
    intercept,slope=line(values,ww)
    resid=[abs(y-intercept-slope*t) for t,y in zip(tt,values)]
    tol=max(.0001,2*median(resid))
    intercept,_=line(values,[w*min(1,tol/max(.0001,r)) for w,r in zip(ww,resid)])
    result.append(min(max(values),max(min(values),intercept)))
  return result


def duplicate_contact(o, other):
  x,y=o[9]
  a,b=other[9]
  if abs(y-b)>=1.15 or abs(x-a)>=max(2.8,.11*x):
    return False
  # Ground contact alone cannot separate side-by-side walkers. Require two
  # observed tracks separated in the image by half their mean box width.
  if o[1]==other[1]==0 and not o[11] and not other[11]:
    centers=abs(o[3]+o[5]-other[3]-other[5])/2
    return centers < ((o[5]-o[3])+(other[5]-other[3]))/4
  return True


def paired_riders(frame):
  """Keep the person track while a separate, observed bicycle overlaps its lower half."""
  boxes={o[0]:o for o in frame['objects']}
  people=[boxes[o[0]] for o in frame['smooth'] if o[1]==0 and o[9] and not o[11]]
  for bike in frame['smooth']:
    if bike[1]!=1 or bike[0] not in boxes:continue
    l,t,r,b=boxes[bike[0]][3:7]
    matches=[]
    for person in people:
      a,c,d,e=person[3:7]
      h=e-c
      if (min(r,d)-max(l,a)>=.65*min(r-l,d-a) and
          c+.2*h<=t<=c+.8*h and e-.15*h<=b<=e+.25*h):
        matches.append(person)
    if len(matches)==1:
      frame.setdefault('riders',{})[matches[0][0]]=bike[0]
      bike[9]=None


def stabilize(frames):
  ids=collections.defaultdict(list)
  for i,frame in enumerate(frames):
    frame['smooth']=[]
    frame.pop('riders',None)
    for o in frame['objects']:
      ids[o[0],o[1]].append((i,o))
  for (ident,kind),samples in ids.items():
    for group in spans(samples,5):
      if len(group)<5 or group[-1][0]-group[0][0]>2*len(group): continue
      boxes=[(i,o[3:7]) for i,o in group]
      observations={}
      for i,o in group:
        item=o.copy()
        item[3:7]=[round(x,5) for x in fit(boxes,i,5)]
        item[9]=None
        item.extend([1,False])
        observations[i]=item
        frames[i]['smooth'].append(item)
      for points in spans([(i,o[9][:2]) for i,o in group if o[9]],5):
        if len(points)<6:continue
        start,end=points[0][0],points[-1][0]
        observed=dict(points)
        for i in range(start,end+1):
          x,y=fit(points,i,10)
          if i not in observations:
            ghost=observations[max(j for j,_ in points if j<i)].copy()
            ghost[8]=False
            frames[i]['smooth'].append(ghost)
            item=ghost
          else: item=observations[i]
          item[9]=[round(x,3),round(y,3)]
          item[10]=round(min(1,(i-start+1)/5,(end-i+1)/5),2)
          item[11]=i not in observed

  # Keep a single high-support projection when duplicate detections occupy the same ground point.
  for i,f in enumerate(frames):
    paired_riders(f)
    placed=[]
    for obj in sorted(f['smooth'],key=lambda o:-o[2]):
      if obj[9] is None:continue
      if any(duplicate_contact(obj,other) for other in placed):
        obj[9]=None
      else: placed.append(obj)
    # Reproduce the same confidence boundary and rounding on Pi and comma.
    f['lines']=[]
    for side in range(2):
      samples=[(j,frames[j]['lanes'][side]) for j in range(max(0,i-10),min(len(frames),i+11))
               if frames[j].get('lanes') and frames[j]['lanes'][side]]
      if len(samples)<7:
        f['lines'].append([]);continue
      weights=[11-abs(j-i) for j,_ in samples]
      f['lines'].append([[points[0][0],round(math.fsum(w*p[1] for w,p in zip(weights,points))/sum(weights),3)]
                         for points in zip(*(line for _,line in samples))])
    # Only combine supported boundaries from the same side and longitudinal grid.
    # An absent observation has no draw strength. Never create a parallel lane.
    for key in ('outer','edges'):
      blend=[]
      for side in range(2):
        lines=[(j,frames[j][key][side]) for j in range(max(0,i-7),min(len(frames),i+8)) if frames[j].get(key)]
        weights=[8-abs(i-j) for j,_ in lines]
        norm=sum(weights)
        conf=math.fsum(w*line[0] for w,(_,line) in zip(weights,lines))/max(1,norm)
        good=[(w*line[0],line[1]) for w,(_,line) in zip(weights,lines) if line[0]>.18]
        points=[]
        if conf>.24 and len(good)>=4 and f.get(key) and f[key][side][0]>.1:
          total=math.fsum(w for w,line in good)
          for group in zip(*(line for w,line in good)):
            if group[0][0]!=group[-1][0]:break
            points.append([group[0][0],round(math.fsum(p[1]*w for p,(w,line) in zip(group,good))/total,3)])
        blend.append([round(conf,3),points])
      f[key+'Fit']=blend


def metrics(frames,key):
  tracks=collections.defaultdict(dict)
  changes=0
  last=set()
  for i,f in enumerate(frames):
    active=set()
    for o in f[key]:
      if o[9]:
        tracks[o[0]][i]=o[9][:2]
        active.add(o[0])
    changes+=len(active^last)
    last=active
  jitter=[]
  for t in tracks.values():
    for i,p in t.items():
      if i-1 in t and i+1 in t:
        jitter.append(math.hypot(*(x+z-2*y for x,y,z in zip(t[i-1],p,t[i+1]))))
  print(key,'placements',sum(map(len,tracks.values())),'appear/disappear',changes,
        'p50/p95 second difference',*[round(sorted(jitter)[int(len(jitter)*p)],3) for p in (.5,.95)] if jitter else [])
