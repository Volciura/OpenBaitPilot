"""OpenBaitPilot BNO086. Millimetres, right-handed X bow, Y port, Z up.
Run with build123d 0.15 and trimesh 5. Reference dimensions from SparkFun
SEN-22857 Eagle, commit fc8ed693a5193c8faec3098f29d206dea171958e.
The board, wire ends and Qwiic plug are clearance models only.
"""
from pathlib import Path
import json
from itertools import combinations
import build123d as c
import trimesh

root = Path(__file__).resolve().parent
models, stls = root/'cad', root/'print'
for d in models, stls:
    d.mkdir(exist_ok=True)
C, LO = c.Align.CENTER, c.Align.MIN
# PCB centre is XY zero. The Eagle mounting holes are (2.54,22.86)
# and (27.94,22.86) relative to a lower left corner at (0,0).
W, D, T = 30.48, 25.40, 1.60
HOLES = [(-12.7, 10.16), (12.7, 10.16)]
# The opposite edge has bare PTHs at y=-11.43. Stop on the bare strip
# inboard of the pads, leaving the jumpers and the resistor bank clear.
STOPS = [(-4.0, -8.8), (4.0, -8.8)]
PIN = 2.95
PCB_Z, SPLIT, TOP, PLATE = 3.6, 9.6, 12., 7.2
LID_FAST = [(-12, 17.8), (9, -17.8)]
MOUNT_FAST = [(12, 17.8), (-9, -17.8)]
PILOT, PASS = 2.50, 3.50
PORT_W, PORT_Z = 10.4, 4.4
# SparkFun J3 plated holes from stern to bow (Eagle x=11.43...19.05).
# Each entry gives the position, the net, then the contact on carrier J13.
PADS = [(-3.81,'GND',2), (-1.27,'3V3',1), (1.27,'SDA',4), (3.81,'SCL',3)]
WIRE_D, WIRE_SLOT = 1.6, 11.2
PAD_Y = -11.43
colours = dict(tray='#16877a', lid='#334861', roof='#ee9639',
               board='#c74648', short='#e8e4da', long='#e8e4da', wire='#596572',
               GND='#2b2e35', SDA='#3489db', SCL='#f1ab21', **{'3V3':'#e03444'})


def box(x,y,z,w,d,h):
    return c.Pos(x,y,z)*c.Box(w,d,h,align=(C,C,LO))


def roundbox(x,y,z,w,d,h,r):
    return c.Pos(x,y,z)*c.extrude(c.RectangleRounded(w,d,r),amount=h)


def cyl(x,y,z,d,h):
    return c.Pos(x,y,z)*c.Cylinder(d/2,h,align=(C,C,LO))


def marks(z, flipped=False, caption='BNO086'):
    # Arrow always points along +X. Flip about X for the underside.
    arrow = c.Polygon((-11, -0.75),(5,-0.75),(5,-2.8),(11,0),
                      (5,2.8),(5,0.75),(-11,0.75),align=None)
    tool = c.extrude(arrow,amount=0.8)
    for y, line, size in [(6,caption,3.8),(-6,'+X  BOW',3.3)]:
        tag = c.Text(line,size,font='DejaVu Sans',font_style=c.FontStyle.BOLD)
        tool += c.Pos(0,y,0)*c.extrude(tag,amount=0.8)
    return c.Pos(0,0,z)*c.Rot(X=180 if flipped else 0)*tool


def outline(z,h):
    solid = roundbox(0,0,z,36.8,31.2,h,2.6)
    for x,y in LID_FAST+MOUNT_FAST:
        solid += roundbox(x,y*0.87,z,9.2,13.8,h,4.4)
    return solid


def sensor():
    board = box(0,0,PCB_Z,W,D,T)
    for i in range(8):
        for y in (-11.43,11.43):
            x=(i-3.5)*2.54
            board -= cyl(x,y,PCB_Z-0.1,1.016,T+0.2)
            for sx,sy in STOPS:
                assert (x-sx)**2+(y-sy)**2 > (1.3+1.05+0.2)**2
    for i in range(6):
        board -= cyl((i-2.5)*2.54,6.35,PCB_Z-0.1,1.016,T+0.2)
    board -= cyl(-13.97,-5.08,PCB_Z-0.1,1.016,T+0.2)
    for x,y in HOLES:
        board -= cyl(x,y,PCB_Z-0.1,3.302,T+0.2)
    for side in (-1,1):
        board += box(side*12.45,0,PCB_Z+T,4.9,7.2,3.05)
    board += box(0,0,PCB_Z+T,3.8,5.2,1.2)
    board += box(0,3.81,PCB_Z+T,3.2,1.55,0.9)
    return board


def wire():
    # 0.6 mm stripped core through a 1.016 bore. Allow 1.0 mm below the
    # board for the cut end and solder. The wire bends towards starboard.
    elbow_z, radius = PCB_Z + T + 0.4, 2.4
    bend_y = PAD_Y-radius
    stem = cyl(0,PAD_Y,PCB_Z,0.6,elbow_z-PCB_Z)
    solder = cyl(0,PAD_Y,PCB_Z-1.0,1.8,1.0)
    bend = c.revolve(c.Pos(0,PAD_Y,elbow_z)*c.Circle(WIRE_D/2),
                     axis=c.Axis((0,bend_y,elbow_z),(1,0,0)),revolution_arc=90)
    end = c.Pos(0,bend_y,elbow_z+radius)*c.Rot(X=90)*cyl(0,0,0,WIRE_D,15)
    return stem+solder+bend+end


def tray():
    p = outline(0,SPLIT)
    p -= box(0,0,2,W+1,D+1,SPLIT)
    p -= box(0,0,PORT_Z,40,PORT_W,8)
    # Open from the parting plane so a pre-terminated harness drops in.
    p -= box(0,-18,PORT_Z,WIRE_SLOT,12,8)
    # Small locating ribs give 0.20 mm nominal side clearance at the free edge.
    for sign in (-1,1):
        p += box(sign*(W/2+0.45),-9.75,2,0.5,3.8,4.0)
    for x,y in HOLES:
        p += cyl(x,y,2,5.0,PCB_Z-2)
        p += cyl(x,y,PCB_Z,PIN,2.8)
        p += c.Pos(x,y,PCB_Z+2.8)*c.Cone(PIN/2,1.0,0.5,align=(C,C,LO))
    for x,y in STOPS:
        p += cyl(x,y,2,2.6,PCB_Z-2)
    for x,y in LID_FAST:
        p -= cyl(x,y,-1,PILOT,13)
        p -= cyl(x,y,-0.2,5.0,2.2)
    for x,y in MOUNT_FAST:
        p -= cyl(x,y,-1,PASS,13)
    return p - marks(0.4,True)


def lid():
    p = outline(SPLIT,TOP-SPLIT)
    # Ring stops leave 0.25 axial clearance with 1.6 mm FR4.
    low = PCB_Z + T + 0.25
    for x,y in HOLES:
        p += cyl(x,y,low,5.5,SPLIT-low)
        p -= cyl(x,y,low-0.1,3.8,2.6)
    for x,y in STOPS:
        p += cyl(x,y,low,2.6,SPLIT-low)
    for x,y in LID_FAST+MOUNT_FAST:
        p -= cyl(x,y,SPLIT-1,PASS,TOP-SPLIT+2)
    # Split the starboard register to leave the wire exit clear.
    p += box(0,12.25,SPLIT-1.6,12,1.25,1.6)
    for side in (-1,1):
        p += box(side*8,-12.25,SPLIT-1.6,4,1.25,1.6)
    return p - marks(TOP-0.4,False,"+Z  UP")


def support():
    p = roundbox(0,0,0,38.8,46.4,PLATE,3.2)
    for x,y in MOUNT_FAST:
        p -= cyl(x,y,-0.2,PILOT,5.8)
    for x,y in LID_FAST:
        p -= cyl(x,y,-0.2,6.8,3.8)
    # Lightening pocket on the inside keeps the glue face uninterrupted.
    p -= roundbox(0,0,-0.1,30.4,25.2,4.3,3.2)
    return c.Pos(Z=TOP)*(p-marks(4.6,True,'ROOF'))


def screw(nominal,clear):
    # Nylon head envelope 6 x 3. Represent the threaded ends at core diameter.
    return (cyl(0,0,0,6,3) + cyl(0,0,-clear,3,clear) +
            cyl(0,0,-nominal,2.45,nominal-clear) - box(0,0,2,7,1,1.5))


def finish(p,name,invert=False):
    assert p.is_valid and len(p.solids())==1,name
    p.label=name
    p.color=c.Color(colours[name])
    c.export_step(p,models/(name+'.step'))
    if name not in ('tray','lid','roof'):
        return
    q=c.Rot(X=180)*p if invert else p
    q=c.Pos(*[-v for v in q.bounding_box().min])*q
    path = stls/(name+'.stl')
    c.export_stl(q,path,tolerance=0.01,angular_tolerance=0.12)
    mesh=trimesh.load_mesh(path)
    assert mesh.is_volume and mesh.body_count==1 and abs(mesh.bounds[0,2])<0.001,name
    assert abs(mesh.volume/p.volume-1)<0.002
    print(name, mesh.extents.round(3),round(mesh.volume/1000,2),'cm3; solid, manifold')


def main():
    parts=dict(tray=tray(),lid=lid(),roof=support(),
               board=sensor(),wire=wire(),short=screw(8,TOP-SPLIT),long=screw(16,TOP))
    for name,p in parts.items():
        finish(p,name,name in ('lid','roof'))
    items,group={},{}
    def add(key,name,x=0,y=0,z=0,invert=False):
        part=c.Pos(x,y,z)*c.Rot(X=180 if invert else 0)*parts[name]
        part.label=key
        part.color=c.Color(colours.get(key,colours[name]))
        group[key]=part
        row=dict(made='./cad/'+name+'.step',colour=colours.get(key,colours[name]),
                 material='PETG' if name in ('tray','lid','roof') else ('FR4' if name=='board' else 'Nylon'))
        if name=='wire':
            row['material']='PVC'
        if x or y or z:
            row['at']=[x,y,z]
        if invert:
            row['turn']=[180,0,0]
        items['wire_'+key if name=='wire' else key]=row

    for name in ('tray','board','lid','roof'):
        add(name,name)
    for i,(x,y) in enumerate(LID_FAST):
        add('lid_screw_'+str(i+1),'short',x,y,TOP)
    for i,(x,y) in enumerate(MOUNT_FAST):
        add('mount_screw_'+str(i+1),'long',x,y,0,True)

    for x,net,pin in PADS:
        add(net,'wire',x)
    for (u,p),(v,q) in combinations(group.items(),2):
        clash=(p & q).volume
        assert clash<1e-5,(u,v,clash)
    for side in (-1,1):
        nose=box(side*15.20,0,5.30,0.60,8.4,3.60)
        plug=nose+box(side*(15.5+7),0,4.95,14,8.4,3.95)
        for name,p in group.items():
            assert (p & plug).volume<1e-5,(name,side)

    # Straight access from below to both screw heads.
    for x,y in MOUNT_FAST:
        tool=cyl(x,y,-33,10,30)
        for name,p in group.items():
            assert (p & tool).volume<1e-5,name

    # After removing the two long screws the closed box moves straight down.
    for dz in (0.2,1.0,2.0,3.0,4.0,6.0):
        for name in ('lid','lid_screw_1','lid_screw_2'):
            assert ((c.Pos(Z=-dz)*group[name]) & group['roof']).volume<1e-5
    asm=c.Compound(children=list(group.values()))
    wire_nets={net for x,net,pin in PADS}
    body=c.Compound(children=[p for k,p in group.items() if k not in wire_nets])
    for x,net,pin in PADS:
        print(f'{net} -> J13 pin {pin}, jacket {WIRE_D} mm, below-board projection 1.0 mm')
    print(len(list(combinations(group,2))), 'pairs, both ports, driver access and removal OK.')
    print('Housing excluding cable:',body.bounding_box().size)
    c.export_step(asm,root/'assembly.step')
    (root/'pcbkit.json').write_text(json.dumps({'items':items},indent=2)+'\n')

if __name__=='__main__':
    main()
