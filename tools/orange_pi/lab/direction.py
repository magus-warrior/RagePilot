"""Coarse display pose from recorded evidence. Never used in a driving process.

Coordinates are forward and right. The part facing the camera isn't identifiable
from box width alone. Keep an unsigned axis separate from a resolved facing.
"""
from math import atan2, cos, degrees, hypot, isfinite, pi, sin
from statistics import median
from collections import defaultdict

from smooth import spans

K=1928/1208


def valid_rate(m):
  return (m.get('yaw') is not None and m.get('location') and m.get('std') is not None
          and 0 <= m['std'] < .08 and abs(m['yaw']) < 1.5
          and abs(m['time'] - m['location']) < 100_000_000
          and not set(m.get('bad',[])).intersection(('carState','liveLocationKalman','modelV2')))


def ego_path(frames, base, trace):
  """Integrate short local arcs for offline motion compensation only."""
  path=[]
  x=y=yaw=distance=0.
  previous=None
  segment=0
  for i,f in enumerate(frames):
    m=trace.get(str(base+i),{})
    odom=f.get('speed')
    timed=(m.get('frame')==base+i and m.get('time') and m.get('speed') is not None
           and not set(m.get('bad',[])).intersection(('carState','modelV2')))
    v=m['speed'] if timed else odom/2.236936 if odom is not None else None
    dt=.05
    if timed and previous:
      dt=(m['time']-previous)*1e-9
      if not .025<dt<.075:
        segment+=1
        dt=.05
    previous=m['time'] if timed else None
    # No integrated turn through a gap in the IMU record. A stopped
    # camera can still establish direction from motion across the image.
    if timed and valid_rate(m):
      omega=m['yaw']
      lateral=m['vy'] or 0
    elif v is not None and abs(v)<.12:
      omega=lateral=0
    else:
      segment+=1
      path.append(None)
      distance+=max(v or 0,0)*dt
      f['travel']=round(distance,3)
      continue
    angle=yaw+.5*omega*dt
    x+=(v*cos(angle)-lateral*sin(angle))*dt
    y+=(v*sin(angle)+lateral*cos(angle))*dt
    yaw+=omega*dt
    distance+=max(v,0)*dt
    f['travel']=round(distance,3)
    path.append((segment,x,y,yaw))
  return path


def velocity(samples, path, i):
  """Robust signed motion from several separated contacts in a common frame."""
  pose=path[i]
  if not pose:return None
  run,x0,y0,a=pose
  xy=[]
  for j,o in samples:
    if not path[j] or path[j][0]!=run or o[11] or not o[9]:continue
    _,x,y,b=path[j]
    u,v=o[9][:2]
    dx=x-x0+cos(b)*u-sin(b)*v
    dy=y-y0+sin(b)*u+cos(b)*v
    xy.append((j,cos(a)*dx+sin(a)*dy,cos(a)*dy-sin(a)*dx))
  if len(xy)<6 or xy[-1][0]-xy[0][0]<5:return None
  n=len(xy)//2
  pairs=[((t-s)*.05,ex-bx,ey-by) for (s,bx,by),(t,ex,ey) in zip(xy[:n],xy[-n:]) if t-s>=3]
  if len(pairs)<3:return None
  vx=median(x/t for t,x,y in pairs)
  vy=median(y/t for t,x,y in pairs)
  spread=median(abs(y/t-vy) for t,x,y in pairs)
  if not isfinite(vx+vy) or hypot(vx,vy)>55:return None
  return vx,vy,spread


def lamp_vote(color):
  if not color:return None
  (rl,rr,rpair),(wl,wr,wpair)=color
  if wpair and min(wl,wr)>=12 and wl+wr>2*(rl+rr+1):return 'front'
  if rpair and min(rl,rr)>=7 and rl+rr>.55*(wl+wr):return 'rear'
  return None


def image_sweep(rows,path,i):
  """A short broadside crossing with a stationary camera.

  Both edges must translate together in five contiguous, unclipped images.
  Isotropic growth, partial crops and a gap in ego samples do not qualify.
  """
  if not path[i]:return 0
  segment,x,y,a=path[i]
  usable=[(j,o) for j,o in rows if path[j] and path[j][0]==segment and
          hypot(path[j][1]-x,path[j][2]-y)<.025 and abs(path[j][3]-a)<.001
          and .01<o[3]<o[5]<.99 and o[2]>=.5]
  for group in spans(usable,1):
    if len(group)<5 or not group[0][0]<=i<=group[-1][0]:continue
    deltas=[[b[k]-a[k] for k in (3,5)] for (_,a),(_,b) in zip(group,group[1:])]
    for sign in (1,-1):
      if (all(sign*delta>.002 for pair in deltas for delta in pair)
          and min(sign*sum(d) for d in zip(*deltas))>=.1):
        return sign
  return 0


def heading(items, path, lamps, i, raw=None):
  """Return angle, cue and aspect. 'axis' lacks a signed facing."""
  rows=[(j,o) for j,o in items if not o[11] and o[9] and o[1] in (2,5,7)]
  if len(rows)<4:return None
  ratios=[K*(o[5]-o[3])/max(o[6]-o[4],.001) for _,o in rows]
  ratio=median(ratios)
  width=median((o[5]-o[3])*1928/2648*o[9][0] for _,o in rows)
  lights=[lamps[j].get(str(o[0])) for j,o in rows]
  votes=[lamp_vote(c) for c in lights]
  front,rear=votes.count('front'),votes.count('rear')
  motion=velocity(rows,path,i)
  sweep=0
  if motion:
    vx,vy,spread=motion
    # Lateral movement must persist after accounting for the recorder's own turn.
    if abs(vy)>=max(2.35,spread*2.2) and abs(vy)>.48*abs(vx):
      sweep=1 if vy>0 else -1
  def result(angle,reason):
    return [round(degrees(angle),1),reason,round(ratio,2)]
  broad=width>=2.75 and ratio>=2.06
  if broad or (width>=2.45 and ratio>1.72 and sweep and front<3 and rear<3):
    if sweep:
      return result(sweep*pi/2,'cross')
    images=rows if raw is None else [(j,raw[j][o[0]]) for j,o in rows if o[0] in raw[j]]
    shift=image_sweep(images,path,i)
    if shift:
      return result(shift*pi/2,'sweep')
    # Red at one end of a broad vehicle is a weak rear cue. Require several
    # consistent crops. With no consensus render a symmetric side profile.
    bias=[]
    for col in lights:
      if not col:continue
      left,right,_=col[0]
      if max(left,right)>=22 and max(left,right)>4*min(left,right):
        bias.append(1 if left>right else -1)
    if len(bias)>=max(5,len(rows)*.35) and abs(sum(bias))>.8*len(bias):
      return result(pi/2 if sum(bias)>0 else -pi/2,'end')
    return result(pi/2,'axis')
  if ratio<.65 or width<.95 or ratio>2.15:return None
  # Motion refines lane-aligned poses only within a modest bound. No velocity
  # arrow is drawn for a stopped vehicle. A wrong sign can't be fixed by shape.
  axis=0
  if motion and abs(motion[0])>4 and motion[2]<1.6:
    axis=max(-.3,min(.3,atan2(motion[1]*(1 if motion[0]>0 else -1), abs(motion[0]))))
  if front>=max(3,len(rows)*.22) and front>rear*2:
    return result(pi+axis,'head')
  if rear>=max(3,len(rows)*.22) and rear>front*2:
    return result(axis,'tail')
  if motion and abs(motion[0])>5 and abs(motion[1])<2.4 and motion[2]<1.2 and ratio<1.8:
    return result((pi if motion[0]<0 else 0)+axis,'motion')
  return result(0,'axis') if ratio<1.78 else None


def estimate(frames, base, trace, lamps):
  path=ego_path(frames,base,trace)
  recent_lines(frames,path)
  raw=[{o[0]:o for o in f['objects'] if o[9]} for f in frames]
  tracks=defaultdict(list)
  for i,f in enumerate(frames):
    f['headings']={}
    for o in f['smooth']:
      if o[9] and o[1] in (2,5,7):
        tracks[(o[0],o[1])].append((i,o))
  for (ident,kind),samples in tracks.items():
    for group in spans(samples,2):
      # Estimate before drawing. One isolated vote cannot reverse a body.
      proposals=[]
      for j,(i,o) in enumerate(group):
        nearby=[p for p in group[max(0,j-16):j+17] if abs(p[0]-i)<=16]
        proposals.append(heading(nearby,path,lamps,i,raw))
      for j,(i,o) in enumerate(group):
        if o[11]:continue
        neighbors=[p for p in proposals[max(0,j-4):j+5] if p]
        current=proposals[j]
        if not current or len(neighbors)<3:continue
        theta,cue,aspect=current
        similar=[p for p in neighbors if cos((p[0]-theta)*pi/180)>.82 and (p[1]=='axis')==(cue=='axis')]
        if len(similar)*2<=len(neighbors):continue
        frames[i]['headings'][ident]=[round(median(p[0] for p in similar),1),cue,aspect]


def recent_lines(frames,path):
  """Project previously observed line origins into today's local view, up to six metres behind.

  End at missing motion, weak lines or discontinuities. Never extend a line
  behind the camera by assuming that the road was straight.
  """
  for i,f in enumerate(frames):
    if not path[i]:continue
    run,x0,y0,a=path[i]
    for side in (0,1):
      for key in ('lines','outerFit','edgesFit'):
        def get(j):
          item=frames[j][key][side]
          return item if key=='lines' else item[1]
        line=get(i)
        if not line:continue
        tail=[]
        u,v=line[0]
        for j in range(i-1,max(-1,i-101),-1):
          if not path[j] or path[j][0]!=run or not get(j):break
          _,x,y,b=path[j]
          # Always reference the measured origin even if the prior frame
          # has already received its own history.
          point=next((p for p in get(j) if p[0]>=0),None)
          if point is None:break
          dx,dy=x-x0-sin(b)*point[1],y-y0+cos(b)*point[1]
          px=cos(a)*dx+sin(a)*dy
          py=cos(a)*dy-sin(a)*dx
          if px < -6 or abs(py-v)>.6:break
          if px>u-.45:continue
          tail.append([round(px,2),round(py,3)])
          u,v=px,py
        line[:0]=reversed(tail)
