#!/usr/bin/env python3
"""Read-only cross-check of the OpenBaitPilot KiCad X2 + Excellon bare-board ZIP.

Coordinates in mm, y down. Validates this specific export profile, not a
general Gerber interpreter, DRC, netlist comparison or assembly approval.
"""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import combinations
from math import hypot
from pathlib import Path
import re
from zipfile import BadZipFile, ZipFile

FUNCTION = dict(gtl="Copper,L1,Top", gbl="Copper,L2,Bot", gts="Soldermask,Top",
                gbs="Soldermask,Bot", gto="Legend,Top", gbo="Legend,Bot",
                gm1="Profile,NP", pth="Plated,1,2,PTH", npth="NonPlated,1,2,NPTH")
XY = re.compile(r"X(-?\d+)Y(-?\d+)(?:I-?\d+J-?\d+)?D0([123])\*")
DRILL = re.compile(r"X(-?\d+(?:\.\d*)?)Y(-?\d+(?:\.\d*)?)")
MM = 1000000


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def files(path):
    out = {}
    with ZipFile(path) as z:
        items = z.infolist()
        check(len(items) == 9 and sum(i.file_size for i in items) <= 64*1024**2,
              "expected 7 Gerbers + 2 drills only, <=64 MiB expanded")
        for i in items:
            name = i.filename.lower()
            check(not i.is_dir() and not name.startswith(("/", "\\")) and
                  ".." not in name.split("/") and "\\" not in name, f"ZIP path {name}")
            key = name.rsplit(".", 1)[-1]
            if key == "drl":
                key = name[:-4].rsplit("-", 1)[-1]
            check(key in FUNCTION and key not in out, f"unexpected/duplicate ZIP entry {name}")
            out[key] = z.read(i).decode("utf-8-sig").strip().splitlines()  # also verifies CRC
            check(out[key], f"empty {name}")
    return out


def gerber(k, lines, h):
    tag = lambda key: [s[len(key)+1:-2] for s in lines if s.startswith(key + ",")]
    polarity = [] if k == "gm1" else ["Negative" if k in ("gts", "gbs") else "Positive"]
    check(tag("%TF.FileFunction") == [FUNCTION[k]] and tag("%TF.FilePolarity") == polarity,
          f"{k}: FileFunction or polarity")
    check(tag("%TF.SameCoordinates") == ["Original"] and len(tag("%TF.ProjectId")) == 1,
          f"{k}: missing coordinate system or project ID")
    check(lines[-1] == "M02*" and lines.count("M02*") == 1 and
          [s for s in lines if s.startswith(("%FS", "%MO"))] == ["%FSLAX46Y46*%", "%MOMM*%"],
          f"{k}: expected one complete absolute metric 4.6 layer")
    ref, selected, pos = "", None, None
    flashes, edges, apertures = {}, [], {}
    strokes, regions, inside = 0, 0, False
    for s in lines:
        if s.startswith("%ADD"):
            parsed = re.fullmatch(r"%ADD(\d+)(\w+),([^*]+)\*%", s)
            check(parsed, f"{k}: invalid aperture {s}")
            code, shape, args = parsed.groups()
            check(code not in apertures, f"{k}: duplicate aperture {code}")
            values = [float(v) for v in args.split("X")]
            width = min(values[:2])
            if shape == "RoundRect":
                width = 2*(values[0]+min(abs(v) for v in values[1:9]))
            apertures[code] = width
        elif s.startswith("D"):
            selected = s[1:-1]
            check(selected in apertures, f"{k}: undefined aperture {s}")
        elif s.startswith("%TO.P,"):
            ref = s[6:-2].split(",")[:2]
        elif s == "%TD*%":
            ref = ""
        elif s in ("G36*", "G37*"):
            check(k != "gm1" and inside == (s == "G37*"), f"{k}: invalid region")
            inside = not inside
            regions += int(inside)
        elif s.startswith(("X", "Y")):
            m = XY.fullmatch(s)
            check(m and (inside or selected is not None), f"{k}: invalid graphic {s}")
            p = int(m[1])/MM, -int(m[2])/MM
            check(0 <= p[0] <= 90 and 0 <= p[1] <= h, f"{k}: outside board {p}")
            if m[3] == "3":
                check(p not in flashes and not inside, f"{k}: duplicate or invalid flash {p}")
                flashes[p] = (tuple(ref), apertures[selected])
            elif m[3] == "1":
                check(pos is not None, f"{k}: no start for stroke")
                strokes += 1
                if k == "gm1":
                    edges.append(frozenset((pos, p)))
            pos = p
        elif not (s.startswith(("%", "G04 ", "0 ", "1,", "4,", "20,")) or
                  s in ("G01*", "G02*", "G03*", "G75*", "M02*")):
            raise ValueError(f"{k}: unsupported command {s!r}")
    check(not inside, f"{k}: unterminated region")
    if k == "gm1":
        corners = [(0, 0), (90, 0), (90, h), (0, h), (0, 0)]
        check(not flashes and len(edges) == 4 and
              set(edges) == {frozenset(e) for e in zip(corners, corners[1:])} and
              not any(s.startswith(("G02", "G03", "%LPC")) for s in lines), "incorrect outline")
    elif k in ("gtl", "gbl"):
        check(strokes and regions and flashes, f"{k}: absent traces, fill or pads")
    elif k in ("gto", "gbo"):
        check(strokes, f"{k}: no silkscreen strokes")
    else:
        check(flashes and not strokes, f"{k}: expected flashed mask openings")
    return tag("%TF.ProjectId")[0], flashes


def drill(k, lines, h):
    check(lines[0] == "M48" and lines[-1] == "M30" and
          [s.split("TF.FileFunction,")[1] for s in lines if "TF.FileFunction," in s] ==
          [FUNCTION[k]], f"{k}: Excellon headers or EOF")
    body = [s for s in lines[1:-1] if not s.startswith(";")]
    t = body.index("%")
    check(body[:2] == ["FMAT,2", "METRIC"] and body[t+1:t+3] == ["G90", "G05"],
          f"{k}: expected absolute metric Excellon")
    tools, holes, current = {}, {}, None
    for s in body[2:t]:
        m = re.fullmatch(r"(T\d+)C(\d+(?:\.\d+)?)", s)
        check(m and m[1] not in tools and float(m[2]) > 0, f"{k}: invalid tool {s}")
        tools[m[1]] = float(m[2])
    for s in body[t+3:]:
        if s in tools:
            current = tools[s]
            continue
        m = DRILL.fullmatch(s)
        check(m and current, f"{k}: invalid tool or drill command {s}")
        x, y = p = float(m[1]), -float(m[2])
        check(p not in holes and current/2 < min(x, y, 90-x, h-y), f"{k}: duplicate/outside hole {p}")
        holes[p] = current
    return holes


def audit(path, mode):
    b = mode == "revb"
    dy = 40 if b else 0
    h = 75+dy
    data = files(path)
    layers = {k: gerber(k, data[k], h) for k in FUNCTION if k.startswith("g")}
    check(len({v[0] for v in layers.values()}) == 1, "Gerbers from different projects")
    top, bot, tm, bm = (layers[k][1] for k in ("gtl", "gbl", "gts", "gbs"))
    plated, mounts = (drill(k, data[k], h) for k in ("pth", "npth"))
    check(mounts == {(x, y+dy): 3.2 for x in (3.5, 86.5) for y in (3.5, 71.5)},
          "M3 NPTH must be four 3.20 mm drills in 83 x 68 mm rectangle")
    check(not mounts.keys() & plated.keys(), "overlapping PTH and NPTH")
    for (a, d), (p, e) in combinations({**mounts, **plated}.items(), 2):
        check(hypot(a[0]-p[0], a[1]-p[1]) > (d+e)/2, f"overlapping drills {a}, {p}")

    check(len(plated) == len(bot) and bot.items() <= top.items(), "inconsistent PTH vs copper faces")
    drills = {"C1": .8, "C3": .8, "J4": 1.05, "J9": .95, "J12": .95, "J13": .95,
              "J1": 1.3, "J2": 1.3, "J3": 1.3, "J7": 1.3, "J8": 1.3,
              "J15": 1., "JP1": 1., "JP2": 1., "JP3": 1.}
    for p, (ref, width) in bot.items():
        # Excellon rounds via centres to 1 um. Gerber uses 1 nm.
        matches = [q for q in plated if max(abs(q[0]-p[0]), abs(q[1]-p[1])) < .000501]
        check(len(matches) == 1, f"PTH missing under {ref} at {p}")
        d = plated[matches[0]]
        if ref and ref[0] in drills:
            check(d == drills[ref[0]], f"wrong drill diameter under {ref} at {p}")
        check(width-d >= .29999, f"annular ring below 0.15 mm at {p}")
    for face, mask in ((top, tm), (bot, bm)):
        check({p for p, (ref, _) in face.items() if ref} | mounts.keys() == mask.keys(),
              "solder mask openings disagree with pads or NPTH")
    qty = Counter(ref[0] for ref, _ in bot.values() if ref)
    extra = Counter(top[p][0][0] for p in top.keys()-bot.keys())
    check(sum(qty.values()) == (200 if b else 151) and sum(extra.values()) == (34 if b else 28),
          f"unexpected component PTH / SMD counts {qty}, {extra}")
    if b:
        check(qty["JP3"] == 2 and qty["J16"] == 3 and
              all(extra[x] == 2 for x in ("R9", "R10", "C6")), "missing Rev B connector or SMD pads")

    def grid(ref, xs, ys):
        expected = {(round(x, 3), round(y, 3)) for x in xs for y in ys}
        pads = {p for p, (key, _) in bot.items() if key and key[0] == ref}
        check(pads == expected and all(plated.get(p) == 1.0 for p in expected),
              f"{ref}: wrong grid, missing pads or non-1 mm drills")
    grid("U1", [8+i*2.54 for i in range(22)], [dy+y for y in (16.1, 18.64, 51.66, 54.2)])
    grid("U2", [72, 87.24], [dy+12+i*2.54 for i in range(8)])
    for x, y, ref, pin in [(8, 54.2, "U1", "5V"), (61.34, 16.1, "U1", "PE2"),
                           (72, 12, "U2", "GPIO5"), (87.24, 12, "U2", "5V")]:
        check(bot[x, dy+y][0] == (ref, pin), f"{ref}: incorrect orientation at pad {pin}")
    if b:
        grid("JS3", [1.905+i*2.54 for i in range(22)], [11.27, 36.67])
        for i in range(44):
            p = round(1.905+(i%22)*2.54, 3), (36.67 if i < 22 else 11.27)
            check(bot[p][0] == ("JS3", str(i+1)), f"incorrect JS3 pin {i+1} at {p}")
    print(f"PASS {mode}: 7 Gerber X2 + 2 Excellon, outline 90 x {h} mm, "
          f"4 M3 NPTH, {len(plated)} PTH ({sum(qty.values())} component, "
          f"{len(plated)-sum(qty.values())} via), {sum(extra.values())} SMD pads")
    print("Grids: U1 4x22, U2 2x8" + (", JS3 2x22" if b else ""))
    print("SHA256", sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zip", type=Path)
    parser.add_argument("mode", choices=("v05", "revb"))
    args = parser.parse_args()
    try:
        audit(args.zip, args.mode)
    except (ValueError, KeyError, AttributeError, IndexError, OSError, RuntimeError, BadZipFile) as e:
        parser.exit(1, f"FAIL: {e}\n")
