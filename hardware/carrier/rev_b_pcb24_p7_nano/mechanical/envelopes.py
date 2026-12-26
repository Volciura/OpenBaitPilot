"""Approximate clearance models for PCB24 P7. XY comes from the footprint Fab layers.
Z dimensions above the 8.5 mm sockets are estimates. No connector pin specifications.
"""
from pathlib import Path
from build123d import Align, Box, Color, Compound, Pos, export_step

OUT = Path(__file__).resolve().parent


def slab(x0, x1, y0, y1, z0, z1):
    # From KiCad's local coordinates looking onto the components to right-handed STEP.
    return Pos(x0, -y1, z0) * Box(x1-x0, y1-y0, z1-z0, align=(Align.MIN,)*3)


def write(name, groups):
    solids = []
    for colour, group in groups:
        for item in group:
            item.color = Color(colour)
            solids.append(item)
    result = Compound(children=solids)
    assert result.is_valid
    export_step(result, OUT / (name + '_envelope.step'))


def module(name, outline, sockets, heights, antenna=None):
    board = slab(*outline, 11, 12.6)
    if antenna:
        board += slab(*antenna, 11, 12.6)
    write(name, [
        ('#252d39', [slab(*xy, 0, 11) for xy in sockets]),
        ('#206961', [board]),
        ('#839099', [slab(*xy, 12.6, 20) for xy in heights])
    ])


if __name__ == '__main__':
    module('U1', (-1.395, 39.495, -7.62, 60.97),
           [(-1.27, 3.81, -1.27, 54.61), (34.29, 39.37, -1.27, 54.61)],
           [(4, 34, -7.62, 60.97)])
    module('U2', (-1.38, 16.62, -3, 21),
           [(-1.27, 1.27, -1.27, 19.05), (13.97, 16.51, -1.27, 19.05)],
           [(1.45, 13.79, -3, 21)])
    # Nano, top view, pin 1 at the left of the bottom row. USB extends to x=57 on the carrier.
    module('JS3', (-1.87, 50.13, -19.39, 1.61),
           [(-1.27, 49.53, -1.27, 1.27), (-1.27, 49.53, -19.05, -16.51)],
           [(0, 40, -15.75, -2.03), (43.8, 52.0, -13.6, -4.18)])
    pins = []
    for i in range(5):
        for j in range(3):
            x, y, z = 2.54*i, -2.54*j, 1.27+2.54*j
            pins += [slab(x-.32,x+.32,y-.32,y+.32,0,z+.32) +
                     slab(x-.32,x+.32,y+.31,1.15,z-.32,z+.32),
                     slab(x-.32,x+.32,3.69,9.77,z-.32,z+.32)]
    write('J4', [('#252d39', [slab(-1.27,11.43,1.15,3.69,0,7.62)]), ('#c7a557', pins)])
