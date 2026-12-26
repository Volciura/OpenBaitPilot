"""PCB24 P7. Cross-check a real mid-roof slice of the printed lid against PCB coordinates."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np
import model as case


def draw():
    lid = case.trimesh.load_mesh(case.OUT / 'lid.stl')
    # The print file was rotated around X and moved to positive coordinates.
    # Its +Y therefore points towards the screw terminals, just as on the PCB.
    path = lid.section((0, 0, 1), (0, 0, case.ROOF / 2))
    loops = [p[:, :2] + [case.X0, case.Y0] for p in path.discrete]
    assert len(loops) == 1 + len(case.CORNERS) + len(case.OPENINGS)
    loops.sort(key=lambda c: -np.ptp(c, axis=0).prod())
    holes = loops[1:]
    navy, blue, teal, amber = '#193347', '#385f77', '#086d62', '#a34014'
    fig, ax = plt.subplots(figsize=(11.8, 6.9))
    fig.subplots_adjust(left=.025, right=.995, bottom=.02, top=.965)
    ax.set_aspect('equal')
    ax.set(xlim=(-15, 195), ylim=(111, -11))
    ax.axis('off')

    def label(x, y, text, size=11, color=navy, align='left'):
        ax.text(x, y, text, fontsize=size, weight='bold', ha=align, va='center', color=color)

    ax.fill(*loops[0].T, fc='#e4edf1', ec=blue, lw=1.6)
    ax.add_patch(Rectangle((0, 0), case.WIDTH, case.LENGTH,
                           fc='#deeee9', ec=teal, lw=1.2, ls='--'))
    for x, y in case.HOLES:
        ax.add_patch(Circle((x, y), 1.6, fc='white', ec=teal))
    for loop in holes:
        ax.fill(*loop.T, fc='white', ec=navy, lw=1.2)
    x0, x1, y0, y1 = case.NANO[:4]
    ax.add_patch(Rectangle((x0, case.LENGTH-y1), x1-x0, y1-y0,
                           fc='#cae3dc', ec=teal, lw=1.2))
    label((x0+x1)/2, case.LENGTH-(y0+y1)/2, 'JS3  ·  S3 NANO', 11, teal, 'center')
    label(45, 93, 'КЛЕММЫ    ↓', 10, blue, 'center')

    label(108, -2, 'OpenBaitPilot   /   P7', 19)
    label(108, 6, 'Окна в крышке   ·   вид сверху', 12, blue)
    label(108, 18, 'Плата 90 × 100 мм', 12, teal)
    label(108, 25, 'Крышка 112 × 114 мм', 12, blue)
    for i, group in enumerate(case.OPENINGS):
        x, y, w, h = case.opening(group)
        y = case.LENGTH - y
        target = [x-w/2, y-h/2, x+w/2, y+h/2]
        bounds = [np.r_[c.min(axis=0), c.max(axis=0)] for c in holes]
        assert any(np.allclose(b, target, atol=.02) for b in bounds), group
        for ref in group:
            left, right, near, far = case.PORTS[ref][:4]
            ax.add_patch(Rectangle((left, near), right-left, far-near,
                                   fc='#ffdfbb', ec=amber, lw=1))
            label((left+right)/2, y+h/2+4, ref, 9.5, amber, 'center')
        title = '  +  '.join(ref+' '+case.PORTS[ref][4] for ref in group)
        label(108, 39+14*i, title, 11, amber)
        label(108, 45+14*i, f'{w:.2f} × {h:.2f} мм'.replace('.', ','), 11)
    label(108, 98, 'Оранжевый — разъёмы', 10, amber)
    label(108, 104, 'Белый — отверстия крышки', 10, blue)
    fig.savefig(case.OUT / 'ports.png', dpi=170)
    print('All four lid openings match the connector groups within 0.02 mm on the STL.')


if __name__ == '__main__':
    draw()
