"""Pair Pi boxes by presentation index. Reuse the narrow-camera pose in road-renderer.js."""
import json, math, collections
from pathlib import Path


def project(pose, u, v):
  roll, pitch, yaw, height = pose
  u, v = (u-.5)*1928/2648, (v-.5)*1208/2648
  sr,sp,sy=map(math.sin,pose[:3])
  cr,cp,cy=map(math.cos,pose[:3])
  c,a=cy+sy*u,cy*u-sy
  x,b=cp*c-sp*v,sp*c+cp*v
  y,z=cr*a+sr*b,cr*b-sr*a
  if z <= 0 or x <= 0: return None
  return height*x/z, height*y/z


def position(pose, obj):
  ident, kind, confidence, l,t,r,b = obj[:7]
  if kind not in (0,1,2,3,5,7) or b>=.993 or confidence<.35 or l<=.003 or r>=.997:
    return None
  p = project(pose, (l+r)/2, b)
  if not p or not 2 <= p[0] <= 55 or abs(p[1])>14: return None
  # A few pixels of contact error grow quickly close to the horizon.
  far, near = (project(pose,(l+r)/2,b+off/1208) for off in (-6,6))
  if not far or not near: return None
  span=(r-l)*1928*p[0]/2648
  height=(b-t)*1208*p[0]/2648
  if kind in (0,1,3):
    if not .18<=span<=1.9 or not .7<=height<=2.8:return None
  else:
    # Broadside projected length can exceed the old frontal width limit.
    # Also check height to exclude flat reflection boxes and merged regions.
    if not .75<=height<=4.8:return None
    broad=span/height>=1.9 and height>=1.0
    if not .8<=span<=(8.8 if broad else 4.2) or span/height>4.6:return None
  return [round(x,2) for x in (p[0],p[1],near[0],far[0])]


def inside_vehicle(obj,objects):
  """A small person box high inside a vehicle lacks an independent ground contact."""
  if obj[1]!=0:return False
  l,t,r,b=obj[3:7]
  return any(k in (2,5,7) and score>=.5 and x<=l<r<=u and y<=t<b<y+.8*(v-y)
             for _,k,score,x,y,u,v,*_ in objects)


def compact(points):
  return [[round(x,2),round(y,2)] for x,y,z in points if x<=65]


def run():
  rows=json.loads(Path('lights.json').read_text())
  scenes={int(k):v for k,v in json.loads(Path('scene.json').read_text()).items()}
  base, = {s['road']['frame']-j for j,s in scenes.items()}
  assert len(rows) in (720,1200) and all(r['frame']==i for i,r in enumerate(rows))
  plan=Path('plan.json')
  plans=json.loads(plan.read_bytes()) if plan.is_file() else {}
  frames=[]
  stats=collections.defaultdict(collections.Counter)
  previous={}
  for i,row in enumerate(rows):
    key=min(scenes,key=lambda t:abs(i-t))
    state=scenes[key] if abs(key-i)<=3 else None
    frame={'objects':[]}
    if state:
      road=state['road']
      assert road['frame']==base+key
      frame.update(sample=key, speed=round(state['speed']*2.236936,1),
        lanes=[compact(line) if state[side]>.5 else [] for side,line in zip(('left','right'),road['lines'])],
        path=compact(road['path']), gap=state['gap'], right=state['lead_right'])
      frame.update(accel=state.get('accel'),brake=state.get('brake_pressed'),assist=state.get('longitudinal'))
      if str(key) in plans:
        frame['plan']=plans[str(key)]
      streets=state.get('streets') or {}
      if streets.get('crossings'):frame['junctions']=streets['crossings']
      if streets.get('limit'):frame['limit']=round(streets['limit']*2.236936)
      frame.update(blinkers=state.get('blinkers'),blindspots=state.get('blindspots'),
                   contacts=[[c['id'],c['gap'],c['right']] for c in state.get('traffic',[])
                             if 0<c['gap']<70 and abs(c['right'])<16])
      for name in ('outer','edges'):
        frame[name]=[[round(line['strength'],3),compact(line['points'])] for line in road[name]]
    latest={}
    speed=frame.get('speed')
    band='unknown' if speed is None else '0–10' if speed<10 else '10–30' if speed<30 else '30+'
    st=stats[band];st['frames']+=1
    for obj in row['objects']:
      ident,kind,score,*_=obj
      color=obj[7] if kind==9 else ''
      box=[round(x,5) for x in obj[3:7]]
      # Experimental consecutive confirmation. Never carry a stale position or color forward.
      old=previous.get(ident)
      confirmed=bool(old and old[0]==kind and old[1]==color and color!='?')
      latest[ident]=(kind,color)
      pos=position(road['pose'],obj) if state and road.get('pose') and not inside_vehicle(obj,row['objects']) else None
      frame['objects'].append([ident,kind,round(score,3),*box,color,confirmed,pos])
      if kind==9:
        st['lights']+=1
        if color!='?':
          st['color']+=1
          st['confirmed']+=int(confirmed)
      if pos:
        st['projected']+=1
    previous=latest
    frames.append(frame)
  from direction import estimate
  from smooth import stabilize,metrics
  stabilize(frames)
  trace=Path('motions.json')
  lamps=Path('lamps.json')
  evidence=json.loads(lamps.read_bytes()) if lamps.exists() else [{} for _ in frames]
  assert len(evidence)==len(frames)
  estimate(frames,base,json.loads(trace.read_bytes()) if trace.exists() else {},evidence)
  from context import analyze
  analyze(frames, scenes, evidence)
  metrics(frames,'objects')
  metrics(frames,'smooth')
  out=dict(frames=frames,stats=stats,base=base)
  Path('drive.json').write_text(json.dumps(out,allow_nan=False,separators=(',',':')))
  print(stats)
  if len(rows)!=1200:return
  for ident in (150,106,231,326):
    for confirm in (False,True):
      a=[(i,o[7]) for i,f in enumerate(frames) for o in f['objects'] if o[0]==ident and (not confirm or o[8])]
      print(ident,confirm,'samples',len(a),'first G',next((i for i,k in a if k=='G'),None),
            'adjacent color changes',sum(x!=y and j==i+1 for (i,x),(j,y) in zip(a,a[1:])))
  print('max placement count',max(sum(o[-1]!=None for o in f['objects']) for f in frames))
  for i in (260,300,330,355,380,480,650,835,837,950,1100):
    print(i,[(o[0],o[-1][:2]) for o in frames[i]['objects'] if o[-1]], 'lead',frames[i].get('gap'))
  for i in range(440,835):
    lamps={o[0]:o[7] for o in frames[i]['objects'] if o[1]==9}
    if lamps.get(231)=='G' and lamps.get(150)=='R' and lamps.get(106)=='R':
      print('simultaneous',i)
      break


if __name__=='__main__': run()
