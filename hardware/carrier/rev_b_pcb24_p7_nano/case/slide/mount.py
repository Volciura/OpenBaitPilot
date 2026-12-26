"""Short-stroke glued mount for the OpenBaitPilot P7. All dimensions in mm.

Uses ../model.py and the standard P7 lid. The printed face against the boat
is Z=-6; the back of the box rests at Z=0. Front/terminals are toward -Y.
"""
from pathlib import Path
import math
import sys

import build123d as cad
import trimesh

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(OUT.parent))
import model as case

X0, X1 = case.X0, case.X1
CENTER = (X0 + X1) / 2
DEPTH = 6.0
SIDE = 13.0
Y0, Y1 = 0, case.LENGTH
TRAVEL = 24.0
TAB = 8.0
FLANK = 0.50
RISE = 1.8
GAP_Z = 0.60              # normal clearance at 45 degrees = 0.424
LIP = 0.60                # space from guide to vertical box wall
RAIL = 12.8
EAR_H = 3.2
FRONT = (13, 37)
REAR = (65, 85)
LOCK_X, LOCK_Y = 4.25, 17.5
SCREW_LEN = 8
CLEAR = 3.6
NUT_WIDTH, SLOT = 5.5, 5.9
NUT_H = 2.4
NUT_TOP = -1.8
NUT_FLOOR = -4.6
PILOT_FLOOR = -5.2
LO, C = cad.Align.MIN, cad.Align.CENTER
box, cyl = case.block, case.cylinder


def roundrect(x, y, w, h, z0, z1, r):
    return cad.Pos(x, y, z0) * cad.extrude(cad.RectangleRounded(w, h, r), amount=z1-z0)


def section(y0, y1, points):
    """Right-hand rail profile in outward distance/Z coordinates."""
    p = cad.Plane.XZ * cad.Polygon(*[(X1 + u, z) for u,z in points], align=None)
    return cad.Pos(0, y0, 0) * cad.extrude(p, amount=y1-y0, dir=(0, 1, 0))


def opposite(part):
    return cad.mirror(part, about=cad.Plane.YZ.offset(CENTER))


def nut(x, across, z0, z1):
    r = across/math.sqrt(3)
    return cad.Pos(x, LOCK_Y, z0) * cad.extrude(cad.RegularPolygon(r, 6), amount=z1-z0)


def sliding_base():
    # Four load-carrying tabs. The small lower bevel clears first-layer flare.
    tray = case.base()
    wing = [(-0.6,0), (TAB-0.45,0), (TAB,0.45), (TAB,RISE),
            (0.4,RISE+TAB-0.4), (-0.6,RISE+TAB-0.4)]
    pad = [(-0.6,0), (TAB-0.45,0), (TAB,0.45), (TAB,EAR_H), (-0.6,EAR_H)]
    front = section(FRONT[0], 22.5, pad) + section(22, FRONT[1], wing)
    front -= cyl(X1+LOCK_X, LOCK_Y, CLEAR, -1, EAR_H+1)
    for shape in (front, section(*REAR, wing)):
        tray += shape
        tray += opposite(shape)
    return tray


def mount():
    # One part to bond flat to the boat. No fastener touches the bond surface.
    frame = roundrect(CENTER, (Y1+Y0)/2, X1-X0+2*SIDE, Y1-Y0, -DEPTH, 0, 5)
    frame -= roundrect(CENTER, (Y1+Y0)/2, 90, Y1-Y0-28, -DEPTH-1, 1, 7)
    root = TAB + FLANK
    wall = roundrect(X1+(root+SIDE)/2, (Y1+Y0)/2, SIDE-root, Y1-Y0-8, -0.2, RAIL, 1.8)
    # A self-supporting inclined underside is printed with the glue face down.
    underside = TAB + RISE + GAP_Z
    profile = [(LIP,underside-LIP), (root+0.2,underside-root-0.2),
               (root+0.2,RAIL), (LIP,RAIL)]
    wall += section(24, FRONT[1], profile)
    wall += section(REAR[0], REAR[1]+0.1, profile)
    wall += box(X1+LIP, X1+root+0.2, REAR[1], REAR[1]+5, -0.2, RAIL)
    frame += wall
    frame += opposite(wall)

    # Load a standard hex nut from outside. Side slots remain accessible after bonding.
    x = X1 + LOCK_X
    slot = nut(x, SLOT, NUT_FLOOR, NUT_TOP)
    slot += box(x, X1+SIDE+1, LOCK_Y-SLOT/2, LOCK_Y+SLOT/2, NUT_FLOOR, NUT_TOP)
    slot += cyl(x, LOCK_Y, CLEAR, PILOT_FLOOR, 1)
    return frame - slot - opposite(slot)


def fasteners():
    # Nominal envelopes only; no modelled threads. Do not print.
    fittings = []
    for x in (X0-LOCK_X, X1+LOCK_X):
        screw = cyl(x, LOCK_Y, 3, EAR_H-SCREW_LEN, EAR_H)
        screw += cyl(x, LOCK_Y, 5.5, EAR_H, EAR_H+3)
        key = cad.Pos(x, LOCK_Y, EAR_H+1.6) * cad.extrude(
            cad.RegularPolygon(2.5/math.sqrt(3), 6), amount=2)
        screw -= key
        captive = nut(x, NUT_WIDTH, NUT_TOP-NUT_H, NUT_TOP)
        captive -= cyl(x, LOCK_Y, 3.1, -DEPTH, 1)
        fittings.extend([screw, captive])
    return cad.Compound(children=fittings)


def printable(part, name):
    assert part.is_valid and len(part.solids()) == 1, name
    cad.export_step(part, OUT / (name+'.step'))
    origin = part.bounding_box().min
    solid = cad.Pos(*[-v for v in origin]) * part
    f = OUT / (name+'.stl')
    cad.export_stl(solid, f, tolerance=0.012, angular_tolerance=0.14)
    mesh = trimesh.load_mesh(f)
    assert mesh.is_volume and mesh.body_count == 1 and abs(mesh.bounds[0,2]) < 0.001
    assert abs(mesh.volume - part.volume) < 0.003 * part.volume
    print(name, mesh.extents.round(2), 'mm,',round(mesh.volume/1000,2),'cm3, watertight',flush=True)


def fit_sample(frame, tray):
    """Two short sections of the right-front joint on one bed for a trial print."""
    stop = FRONT[1]+5
    track = frame & box(X1-4, X1+SIDE+1, Y0, stop, -DEPTH-1, RAIL+1)
    wing = tray & box(X1-case.WALL, X1+TAB+1, FRONT[0]-4, stop, 0, RAIL+1)
    parts = []
    for x, item in [(0,track), (23,wing)]:
        assert item.is_valid and len(item.solids()) == 1
        parts.append(cad.Pos(x,0,0)*cad.Pos(*[-v for v in item.bounding_box().min])*item)
    path = OUT/'fit_test.stl'
    cad.export_stl(cad.Compound(children=parts), path, tolerance=.012, angular_tolerance=.14)
    mesh = trimesh.load_mesh(path)
    assert mesh.is_volume and mesh.body_count == 2
    print('Fit sample: two closed bodies, total cm3',round(mesh.volume/1000, 1))


def check(frame, tray, fittings):
    assert RAIL < case.SEAM
    assert FRONT[1] < REAR[0] - TRAVEL < REAR[1] - TRAVEL < REAR[0]
    assert REAR[1] + 5 < Y1 - 4
    assert 0 < FLANK < TAB-LIP and 0 < GAP_Z < 1
    assert -DEPTH < PILOT_FLOOR < EAR_H-SCREW_LEN < NUT_TOP-NUT_H
    assert NUT_FLOOR < NUT_TOP-NUT_H and NUT_WIDTH < SLOT < 2*NUT_WIDTH/math.sqrt(3)
    # The main body follows a clear corridor. Only the four side tabs enter the rails.
    corridor = box(X0, X1, case.Y0-TRAVEL, case.Y1, 0, case.TOP+4)
    assert (frame & corridor).volume < 1e-5
    assert (frame & tray).volume < 1e-5
    # Continuous travel: extrude each tab's maximal profile over its entire path.
    # The flat forward screw pads fit under that same envelope except near their tip.
    for a,b in (FRONT, REAR):
        start = 22 if a == FRONT[0] else a
        sweep = section(start-TRAVEL, b, [(0,0),(TAB,0),(TAB,RISE),(0,RISE+TAB)])
        assert (frame & sweep).volume < 1e-5
        drop = box(X1, X1+TAB, a-TRAVEL, b-TRAVEL, 0, case.TOP+15)
        assert (frame & drop).volume < 1e-5
    # The extension of the forward lug, below the open loading bay.
    assert (frame & box(X1,X1+TAB,FRONT[0]-TRAVEL,22.5,0,EAR_H)).volume < 1e-5
    # Positive stop in +Y and retention against gravity before the fasteners go in.
    assert (frame & (cad.Pos(0,0.5,0)*tray)).volume > 1
    assert (frame & (cad.Pos(0,0,1.5)*tray)).volume > 1
    # During insertion the tabs fit under the rails at all intermediate positions.
    assert (frame & (cad.Pos(0,-TRAVEL,0)*tray)).volume < 1e-5
    assert (frame & (cad.Pos(0,-TRAVEL,14)*tray)).volume < 1e-5
    assert (frame & fittings).volume < 1e-5 and (tray & fittings).volume < 1e-5
    assert (fittings & (cad.Pos(0,-1,0)*tray)).volume > 0.1
    for x in (X0-LOCK_X, X1+LOCK_X):
        tool = cyl(x,LOCK_Y,7,EAR_H,case.TOP+30)
        assert (tool & frame).volume < 1e-5 and (tool & tray).volume < 1e-5
        assert (tool & corridor).volume < 1e-5
    # Check that nuts can travel through the side slots from outside.
    lead = box(X1+LOCK_X, X1+SIDE+4, LOCK_Y-NUT_WIDTH/2, LOCK_Y+NUT_WIDTH/2,
               NUT_TOP-NUT_H, NUT_TOP)
    assert (frame & lead).volume < 1e-5
    face = frame.faces().sort_by(cad.Axis.Z)[0]
    print('bonding area',round(face.area/100,1),'cm2; checks PASS',flush=True)


if __name__ == '__main__':
    frame, tray, locks = mount(), sliding_base(), fasteners()
    check(frame, tray, locks)
    fit_sample(frame, tray)
    printable(frame, 'frame')
    printable(tray, 'base_slide')
    # Store the two unthreaded hardware envelopes once, at the mounting axis.
    origin = cad.Pos(-(X0-LOCK_X), -LOCK_Y, 0)
    cad.export_step(origin * locks.children[0], OUT/'screw_M3x8.step')
    cad.export_step(origin * locks.children[1], OUT/'nut_M3.step')
    lid = cad.import_step(OUT.parent/'lid.step')
    board = case.validate(tray, lid)
    pieces = [(frame, 'Bonded frame', '#ef9e3d'), (tray, 'Sliding base', '#14756c'),
              (board, 'P7 board outline', '#355d34'), (lid, 'Standard P7 lid', '#364961'),
              (locks, 'M3 hardware reference', '#777f8a')]
    for obj, name, colour in pieces:
        obj.label, obj.color = name, cad.Color(colour)
    cad.export_step(cad.Compound(children=[part for part,_,_ in pieces]), OUT/'assembly.step')
