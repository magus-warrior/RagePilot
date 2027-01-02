"""Measure bright saturated pixels inside detected signal housings. No temporal hold."""
import json, time, statistics, collections
from pathlib import Path
from PIL import Image
import numpy as np


def lamp(rgb, box):
  h,w = rgb.shape[:2]
  l,t,r,b = box
  a = rgb[round(t*h):round(b*h), round(l*w):round(r*w)]
  if min(a.shape[:2]) < 4:
    return '?'
  red,green,blue = a.astype(np.int16).transpose(2,0,1)
  # Evidence from a lit lens and its immediate halo. Allow blue-green LED lamps.
  masks = [(red>155)&(red-green>66)&(red-blue>54),
           (green>150)&(green-red>48)&(green-blue>=-15),
           (red>185)&(green>118)&(green-blue>60)&(red-green<=66)&(red-green>10)]
  weights = [int(m.sum()) for m in masks]
  high,second,_=sorted(weights,reverse=True)
  if high < max(5, a.shape[0]*a.shape[1]*.009) or high < 2.5*second:
    return '?'
  return 'RGY'[weights.index(high)]


if __name__=='__main__':
  data=json.loads(Path('objects.json').read_text())
  times=[]
  for row in data:
    i=row['frame']
    targets=[o for o in row['objects'] if o[1]==9]
    if not targets: continue
    rgb=np.asarray(Image.open('frames/%04d.jpg'%i))
    start=time.perf_counter_ns()
    for o in targets: o.append(lamp(rgb,o[3:7]))
    times.append((time.perf_counter_ns()-start)/1e6)
  Path('lights.json').write_text(json.dumps(data))
  print('frames with lights',len(times),'crop-only ms median/p95',statistics.median(times),sorted(times)[int(.95*len(times))])
  print(collections.Counter(o[1] for row in data for o in row['objects']))
  print(collections.Counter(o[-1] for row in data for o in row['objects'] if o[1]==9))
