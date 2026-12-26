"""PCB24 P7. Run python3 -B fit.py > fit.txt with KiCad 10 pcbnew and case dependencies."""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import numpy as np
import pcbnew as k
from shapely.geometry import LineString, Point, box
from shapely.ops import unary_union
import model as case

cad = case.cad
root = Path(__file__).resolve().parent
pcb = k.LoadBoard(str(root.parent / 'OpenBaitPilot-RevB.kicad_pcb'))
parts = {f.GetReference(): f for f in pcb.GetFootprints()}
mm = k.ToMM


def shapes(ref, layer=k.F_Fab):
    return [g for g in parts[ref].GraphicalItems()
            if isinstance(g, k.PCB_SHAPE) and g.GetLayer() == layer]


def envelope(ref, layer=k.F_Fab):
    points = [mm(p) for g in shapes(ref, layer) for p in (g.GetStart(), g.GetEnd())]
    return box(*np.min(points, axis=0), *np.max(points, axis=0))


def gap(label, a, b):
    distance = a.distance(b)
    assert distance > 0, label
    print(f'{label}   {distance:.3f} mm')


print('OpenBaitPilot PCB24 P7   |   KiCad 10 + STEP + STL   |   размеры в мм')
print('Начало в левом верхнем углу платы KiCad. Клеммы внизу.')
edges = [LineString([mm(g.GetStart()), mm(g.GetEnd())]) for g in pcb.GetDrawings()
         if g.GetLayer() == k.Edge_Cuts]
assert unary_union(edges).equals(box(0, 0, case.WIDTH, case.LENGTH).boundary)
assert np.isclose(mm(pcb.GetDesignSettings().GetBoardThickness()), case.PCB)
print(f'Edge.Cuts   {case.WIDTH} × {case.LENGTH} × {case.PCB}')
for i, hole in enumerate(case.HOLES, 1):
    pad, = parts[f'H{i}'].Pads()
    assert np.allclose(mm(pad.GetPosition()), hole)
    assert np.allclose(mm(pad.GetDrillSize()), (3.2, 3.2))
    print(f'H{i}   {hole}   Ø3.2')
print()
for ref, (x0, x1, y0, y1, *_) in case.PORTS.items():
    assert np.allclose(envelope(ref).bounds, (x0, y0, x1, y1)), ref
    print(f'{ref}   F.Fab совпадает с корпусом разъёма в model.py')
# Reuse the actual print orientation, without writing new images.
roof = case.trimesh.load_mesh(root / 'lid.stl').section((0, 0, 1), (0, 0, case.ROOF / 2))
loops = [p[:, :2] + [case.X0, case.Y0] for p in roof.discrete]
for group in case.OPENINGS:
    outer = unary_union([envelope(ref) for ref in group]).envelope
    target = np.array(outer.bounds) + np.array([-1, -1, 1, 1]) * case.MARGIN
    assert any(np.allclose(np.r_[c.min(0), c.max(0)], target, atol=.02, rtol=0)
               for c in loops), group
    print(f'{"/".join(group)}   окно STL {target[2]-target[0]:.2f} × {target[3]-target[1]:.2f}'
          f'   поле вокруг группы {case.MARGIN:.2f} (допуск проверки 0.02)')
for ref in ('J1', 'J2', 'J3', 'J4', 'J7', 'J8'):
    left, _, right, _ = envelope(ref).bounds
    assert 5.8 < left < right < 82.6, ref
print('J1–J4, J7, J8   проекции по X внутри переднего выреза')
print()
js3 = parts['JS3']
origin = mm(js3.GetPosition())
pads = sorted(mm(p.GetPosition()) for p in js3.Pads())
assert np.allclose(pads, [(5 + 2.54 * i, y) for i in range(20) for y in (3.52, 21.3)])
print('JS3   ряды Y = 3.52 / 21.30   2 × 20   шаг 2.54   межрядье 17.78')
component, = js3.Models()
assert component.m_Filename.endswith('/mechanical/JS3_envelope.step')
assert js3.GetOrientationDegrees() == 0
for vec, expect in [(component.m_Offset, 0), (component.m_Rotation, 0), (component.m_Scale, 1)]:
    assert np.allclose([vec.x, vec.y, vec.z], expect)
nano = cad.import_step(root.parent / 'mechanical/JS3_envelope.step')
nano = cad.Pos(origin[0], case.LENGTH-origin[1], case.BOARD_Z+case.PCB) * nano
tray = cad.import_step(root / 'slide/base_slide.step')
lid = cad.import_step(root / 'lid.step')
with redirect_stdout(StringIO()):
    case.validate(tray, lid)
assert (nano - case.block(*case.NANO)).volume < 1e-5
assert (nano & lid).volume < 1e-5 and (nano & tray).volume < 1e-5
bounds = nano.bounding_box()
actual = (bounds.min.X, case.LENGTH-bounds.max.Y, bounds.max.X, case.LENGTH-bounds.min.Y)
assert np.allclose(actual, envelope('JS3').bounds)
print('JS3   габарит с USB по STEP совпадает с F.Fab   X %.2f…%.2f   Y %.2f…%.2f'
      % (actual[0], actual[2], actual[1], actual[3]))
print(f'Над JS3 до потолка   {case.TOP-case.ROOF-bounds.max.Z:.2f}')
print('Пересечений JS3 с основанием и крышкой нет.')
print('\nЗазоры в проекции XY по F.Fab, без USB-кабеля')
nano_parts = [box(*mm(g.GetStart()), *mm(g.GetEnd())) for g in shapes('JS3')]
nano_xy = unary_union(nano_parts)
plug13 = box(59.27, 5.87, 72.73, 12.68)  # clearance volume from case.validate()
gap('JS3 — J13', nano_xy, envelope('J13'))
gap('JS3 — вилка J13 (оценка)', nano_xy, plug13)
for ref in ('C6', 'R9', 'R10'):
    gap('JS3 — '+ref, nano_xy, envelope(ref))
print('C6   центр', mm(parts['C6'].GetPosition()))
gap('C6 — вилка J13 (оценка)', envelope('C6'), plug13)
for ref in ('JS3', 'J13'):
    gap('C6 — '+ref+' по F.Courtyard', envelope('C6', k.F_CrtYd), envelope(ref, k.F_CrtYd))
gap('JS3 — головка Ø6.4 у H1', nano_xy, Point(case.HOLES[0]).buffer(3.2))
gap('J9 — U1', envelope('J9'), envelope('U1'))
gap('J12 — U1', envelope('J12'), envelope('U1'))
c9, = [g for g in shapes('C9') if g.GetShape() == k.SHAPE_T_CIRCLE]
gap('C9 — вилка J15 (оценка)', Point(mm(c9.GetStart())).buffer(mm(c9.GetRadius())),
    box(69.62, case.LENGTH-26.33, 83.08, case.LENGTH-19.52))
print('\nПроверка пройдена по номинальным размерам модели.')
print('C6 частично под краем окна J13/J16. Беречь при работе пинцетом.')
print('Малый зазор у C9 требует примерки штекера J15. USB-кабель и изгиб жгута')
print('не проверены. Перед печатью партии сверить экземпляр NANO и разъёмы.')
