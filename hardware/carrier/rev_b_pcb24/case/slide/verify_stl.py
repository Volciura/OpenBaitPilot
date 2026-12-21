"""Release check for the P5 STL pair with the original 24 mm stroke. Requires shapely, numpy and trimesh."""
import numpy as np
from pathlib import Path
import trimesh
from shapely import affinity
from shapely.geometry import Polygon

p=Path(__file__).resolve().parent
def read(n,origin):
 m=trimesh.load_mesh(p/(n+'.stl'))
 assert m.is_volume and m.body_count==1
 m.apply_translation(origin)
 print(n, 'bounds', m.bounds.round(3).tolist(),flush=True)
 return m
tray=read('base_slide',(-19,-7,0))
frame=read('frame',(-24,0,-6))
def section(m,z):
 path=m.section((0,0,1),(0,0,z))
 assert path is not None
 loops=sorted([Polygon(c[:,:2]).buffer(0) for c in path.discrete],key=lambda x:-x.area)
 part=loops[0]
 for other in loops[1:]:
  part=part.symmetric_difference(other)
 return part
tests=0
for z in np.arange(.1,12.8,.2):
 a=section(frame,z)
 b=section(tray,z)
 for dt in range(25):
  assert a.intersection(affinity.translate(b,yoff=-dt)).area<.0001,(z,dt)
  tests+=1
 # A vertical exit envelope at the release position for both side wings and walls.
 for x0,x1 in [(-19,-11),(101,109)]:
  for y0,y1 in [(13,37),(75,95)]:
   q=Polygon([(x0,y0-24),(x1,y0-24),(x1,y1-24),(x0,y1-24)])
   assert a.intersection(q).area<.0001,(z,x0,y0)
print(tests,'STL cross-sections and slide positions pass. Clear release path.')
print('P5 sliding base and frame checked at nominal dimensions. No mechanical or adhesive load test.')
