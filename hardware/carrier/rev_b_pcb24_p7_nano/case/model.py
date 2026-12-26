"""OpenBaitPilot PCB24 P7. Millimetres. Origin XY at the PCB corner by H3.
+X to H4, +Y to H1, +Z up. KiCad (x, y) -> (x, 100 - y).
The STEP parts use assembly coordinates. STL is translated and oriented to print.
"""
from pathlib import Path

import build123d as cad
import trimesh

OUT = Path(__file__).resolve().parent
WIDTH, LENGTH = 90, 100
# H1, H2, H3, H4 from the PCB24 P7 NPTH file, measured from the rear edge.
HOLES = [(3.5, 28.5), (86.5, 28.5), (3.5, 96.5), (86.5, 96.5)]
MOUNTS = [(x, LENGTH - y) for x, y in HOLES]
CORNERS = [(x, y) for x in (-5, 95) for y in (-1, LENGTH + 1)]
WALL = 2.4
FLOOR = 2.4
ROOF = 2.4
POST = 7.0
PCB = 1.5
SEAM = 27.4
TOP = 44.4
PILOT = 2.6       # Tune to the actual M3 tap and printed hole size.
CLEAR = 3.6
BOARD_Z = POST + FLOOR
NANO = (3, 57, LENGTH - 23.4, LENGTH - 1.7, BOARD_Z + PCB, BOARD_Z + PCB + 20)
X0, X1 = -11, 101
Y0, Y1 = -7, LENGTH + 7
R = 6
C = cad.Align.CENTER
LO = cad.Align.MIN
STAMP = True
# Bounds of connector housings in the P7 PCBKit model, in KiCad coordinates.
# Reference: x_min, x_max, y_min, y_max, caption, caption X/Y in lid coordinates.
PORTS = {
    'J9':  (6.05, 18.45, 32.65, 38.40, 'GPS',   12.25, 74),
    'J12': (29.55, 39.45, 32.65, 38.40, 'V/I',  34.50, 74),
    'J13': (59.80, 72.20, 6.40, 12.15, 'IMU',   64.50, 80),
    'J16': (77.03, 87.19, 5.23, 7.77, 'LIDAR',  84.50, 80),
    'J15': (70.15, 82.55, 74.20, 79.95, 'SONAR', 76.35, 13),
}
# Each group shares one straight through-opening, but labels stay per connector.
OPENINGS = (('J9',), ('J12',), ('J13', 'J16'), ('J15',))
MARGIN = 2.0      # Extra space on each outer edge of the group.
PORT_R = 1.5      # Plan-view radius only. Straight walls throughout the roof.


def opening(group):
    bounds = [PORTS[ref] for ref in group]
    left = min(b[0] for b in bounds)
    right = max(b[1] for b in bounds)
    near = min(b[2] for b in bounds)
    far = max(b[3] for b in bounds)
    x, y = (left + right) / 2, LENGTH - (near + far) / 2
    w, h = right - left + 2 * MARGIN, far - near + 2 * MARGIN
    return x, y, w, h


def block(x0, x1, y0, y1, z0, z1):
    return cad.Pos(x0, y0, z0) * cad.Box(x1 - x0, y1 - y0, z1 - z0,
                                         align=(LO, LO, LO))


def cylinder(x, y, diameter, z0, z1):
    return cad.Pos(x, y, z0) * cad.Cylinder(diameter / 2, z1 - z0, align=(C, C, LO))


def skin(z0, z1, inset=0):
    outline = cad.RectangleRounded(X1 - X0 - 2 * inset, Y1 - Y0 - 2 * inset, R - inset)
    return cad.Pos(WIDTH / 2, LENGTH / 2, z0) * cad.extrude(outline, amount=z1 - z0)


def notch(x0, x1, y0, y1, z0, axis=cad.Axis.Y, radius=1.6):
    cut = block(x0, x1, y0, y1, z0, SEAM + 1)
    bottom = cut.edges().filter_by(axis).group_by(cad.Axis.Z)[0]
    return cad.fillet(bottom, radius)


def base():
    tray = skin(0, SEAM) - skin(FLOOR, SEAM + 1, WALL)
    # The front edge stays open for J4 and the screw terminals.
    tray -= notch(5.8, 82.6, Y0 - 1, Y0 + WALL + 1, 8.4)
    for x, y in CORNERS:
        tray += cylinder(x, y, 8.6, FLOOR - 0.1, SEAM)
        tray -= cylinder(x, y, PILOT, SEAM - 13, SEAM + 1)
    for x, y in MOUNTS:
        tray += cylinder(x, y, 6.4, FLOOR - 0.1, BOARD_Z)
        tray -= cylinder(x, y, PILOT, 1.4, BOARD_Z + 1)
    return tray


def cover():
    lid = skin(SEAM, TOP) - skin(SEAM - 1, TOP - ROOF, WALL)
    for x, y in CORNERS:
        lid += cylinder(x, y, 8.6, SEAM, TOP - ROOF + 0.1)
        lid -= cylinder(x, y, CLEAR, SEAM - 1, TOP + 1)
    for group in OPENINGS:
        x, y, width, height = opening(group)
        face = cad.RectangleRounded(width, height, PORT_R)
        lid -= cad.Pos(x, y, TOP - ROOF - 1) * cad.extrude(face, amount=ROOF + 2)
    if STAMP:
        # The shallow lettering is separate from the straight connector openings.
        labels = [('OpenBaitPilot', 45, 42, 8.5), ('REV B    /    PCB24 P7', 45, 32, 4.6)]
        for ref, (_, _, _, _, caption, x, y) in PORTS.items():
            labels.append((ref + ' ' + caption, x, y, 3.4))
        for name, x, y, size in labels:
            letters = cad.Text(name, size, font='DejaVu Sans', font_style=cad.FontStyle.BOLD)
            tool = cad.Pos(x, y, TOP - 0.4) * cad.extrude(letters, amount=1)
            lid -= tool
        for r in (6, 9):
            band = cylinder(45, 48, 2*r, TOP-0.4, TOP+1) - cylinder(45, 48, 2*r-2, TOP-1, TOP+2)
            lid -= band & block(45-0.81*r, 45+0.81*r, 48+0.5*r, 58, TOP-1, TOP+2)
        lid -= cylinder(45, 50, 2.4, TOP - 0.4, TOP + 1)
    return lid


def validate(tray, lid):
    # Check the bare board, seating and insertion, plus approximate keep-out volumes.
    # The module envelopes are estimates, not proof of fit of an assembled unit.
    board = block(0, WIDTH, 0, LENGTH, BOARD_Z, BOARD_Z + PCB)
    for x, y in MOUNTS:
        board -= cylinder(x, y, 3.2, 0, TOP)
    assert len(MOUNTS) == len(set(MOUNTS)) == 4
    assert PILOT < 3 < CLEAR
    # Both side walls must be continuous up to the flat lid joint.
    for x in (X0, X1 - WALL):
        wall = block(x, x + WALL, Y0 + R, Y1 - R, 0, SEAM)
        assert (wall - tray).volume < 1e-5
    back = block(X0 + R, X1 - R, Y1 - WALL, Y1, 0, SEAM)
    assert (back - tray).volume < 1e-5
    assert 0 < PORT_R <= MARGIN
    assert sorted(ref for group in OPENINGS for ref in group) == sorted(PORTS)
    assert ('J13', 'J16') in OPENINGS
    # Check the full span of the cut through the roof, including the space
    # between compass and LiDAR. The two strips exclude the rounded corners.
    for group in OPENINGS:
        x, y, w, h = opening(group)
        for a, b in [(w, h - 2*PORT_R), (w - 2*PORT_R, h)]:
            test = block(x-a/2, x+a/2, y-b/2, y+b/2, SEAM - 1, TOP + 1)
            assert (test & lid).volume < 1e-5, group
        print('/'.join(group), 'clear opening', round(w, 2), 'x', round(h, 2), 'mm')
    assert 0 < 25 - (TOP - SEAM) < 13 and 0 < 8 - PCB < BOARD_Z - 1.4
    assert (tray & lid).volume < 1e-5
    envelopes = {
        'carrier': board,
        'drop-in': block(0, WIDTH, 0, LENGTH, BOARD_Z, TOP + 5),
        'JS3': block(*NANO),
        'U1': block(-0.275, 69.625, 18.775, 60.925, 10.9, 34),
        'U2': block(69.595, 89.645, 37.975, 68.025, 10.9, 34),
        'J4 + leads': block(42.69, 56.47, -12, 10.1, 10.9, 24),
        'J13 + plug': block(59.27, 72.73, LENGTH - 12.68, LENGTH - 5.87, 10.9, 32),
        'J15 + plug': block(69.62, 83.08, 19.52, 26.33, 10.9, 32),
        'C9': cylinder(86.48, 22.82, 6.3, 10.9, 28),
        'underboard': block(73, 89, 23, 40, BOARD_Z - 4, BOARD_Z),
        'front leads': block(7, 81.2, -12, 0, 10.9, 22),
    }
    # Verify NANO module clearance independently of the lid fit.
    for ref in ('J13 + plug', 'U1', 'U2'):
        assert (envelopes['JS3'] & envelopes[ref]).volume < 1e-5, ref
    for x, y in MOUNTS:
        assert (envelopes['JS3'] & cylinder(x, y, 6.4, BOARD_Z, BOARD_Z + 6)).volume < 1e-5
    assert TOP - ROOF - NANO[5] > 10
    for name, obj in envelopes.items():
        assert (tray & obj).volume < 1e-5, name
        if name != 'drop-in':
            assert (lid & obj).volume < 1e-5, name
    return board


def save(solid, name, invert=False):
    assert solid.is_valid and len(solid.solids()) == 1, name
    cad.export_step(solid, OUT / (name + '.step'))
    printable = cad.Rot(X=180) * solid if invert else solid
    printable = cad.Pos(*[-a for a in printable.bounding_box().min]) * printable
    path = OUT / (name + '.stl')
    cad.export_stl(printable, path, tolerance=0.012, angular_tolerance=0.14)
    mesh = trimesh.load_mesh(path)
    print(name, 'mm', mesh.extents.round(2), 'cm3', round(mesh.volume / 1000, 2),
          'watertight', mesh.is_watertight, 'shells', mesh.body_count, flush=True)
    assert mesh.is_volume and mesh.body_count == 1 and abs(mesh.bounds[0, 2]) < 0.001
    assert abs(mesh.volume - solid.volume) < 0.003 * solid.volume


if __name__ == '__main__':
    tray, lid = base(), cover()
    board = validate(tray, lid)
    save(tray, 'base')
    save(lid, 'lid', invert=True)
    for part, name, colour in [(tray, 'Base', '#14756c'), (lid, 'Lid', '#26384c'),
                               (board, 'PCB 90x100 reference', '#355d34')]:
        part.label, part.color = name, cad.Color(colour)
    cad.export_step(cad.Compound(children=[tray, board, lid]), OUT / 'assembly.step')
