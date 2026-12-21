"""Illustration for the roof mount. Assembly STEP files remain at actual coordinates."""
from pathlib import Path
import build123d as c
from model import PADS, LID_FAST, MOUNT_FAST, TOP, colours, models
stack=[]
def part(name, z, x=0, y=0, angle=0):
    p=c.Pos(x,y,z)*c.Rot(X=angle)*c.import_step(models/(name+'.step'))
    p.color=c.Color(colours[name])
    p.label=name
    stack.append(p)

part('tray',0)
part('board',14)
for x,net,_ in PADS:
    part('wire',14,x)
    stack[-1].color=c.Color(colours[net])
    stack[-1].label=net
part('lid',26)
part('roof',42)
for x,y in LID_FAST:
    part('short',TOP+35,x,y)
for x,y in MOUNT_FAST:
    part('long',-19,x,y,180)
out=Path(__file__).parent/'.pcbkit/out'
out.mkdir(parents=True,exist_ok=True)
c.export_step(c.Compound(children=stack),out/'exploded.step')
