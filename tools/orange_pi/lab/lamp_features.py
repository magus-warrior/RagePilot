"""Offline crop features for estimated vehicle orientation. Never assign signal state here."""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image


def lamps(rgb, box):
  """Count red or near-white luminous pixels by end, with a separate measure of aligned pairs."""
  h,w=rgb.shape[:2]
  l,t,r,b=box
  crop=rgb[round(t*h):round(b*h), round(l*w):round(r*w)]
  height,width=crop.shape[:2]
  if width<16 or height<10:
    return None
  crop=crop[round(height*.22):round(height*.82)]
  red,green,blue=crop.astype(np.int16).transpose(2,0,1)
  masks=[(red>145)&(red-green>60)&(red-blue>55), (red>=235)&(green>=215)&(blue>170)]
  features=[]
  for mask in masks:
    left=mask[:,:round(width*.32)]
    right=mask[:,round(width*.68):]
    # A luminous pair should share a horizontal band and occur at opposite ends.
    low,high=sorted([left.sum(),right.sum()])
    paired=False
    if low>=max(4,mask.size*.0012) and high<low*12:
      ys=np.nonzero(left)[0]
      zs=np.nonzero(right)[0]
      paired=abs(np.median(ys)-np.median(zs))<height*.14
    features.append([int(left.sum()),int(right.sum()),int(paired)])
  return features


def scan(folder):
  crops=[]
  for r in json.loads((folder/'lights.json').read_bytes()):
    image=None
    values={}
    for o in r['objects']:
      if o[1] not in (2,5,7):continue
      if image is None:
        image=np.asarray(Image.open(folder/'frames'/('%04d.jpg'%r['frame'])).convert('RGB'))
      value=lamps(image,o[3:7])
      if value:values[o[0]]=value
    crops.append(values)
  (folder/'lamps.json').write_text(json.dumps(crops,separators=(',',':')))
  print(folder,len(crops),flush=True)


if __name__=='__main__':
  for path in sys.argv[1:]:
    scan(Path(path))
