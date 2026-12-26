"""Check a P7 order against independently verified artwork and drill positions.
Run with Python 3.9+ from the project directory, optionally passing the order ZIP.
No other project or external package is required.
"""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile
import re
import sys

ROOT=Path(__file__).resolve().parents[1]
ORDER="OpenBaitPilot-RevB-PCB24-P7-PCB-only.zip"
LAYERS={
    "Top": ("F_Cu.gtl", "Copper,L1,Top"),
    "Bot": ("B_Cu.gbl", "Copper,L2,Bot"),
    "TopMask": ("F_Mask.gts", "Soldermask,Top"),
    "BotMask": ("B_Mask.gbs", "Soldermask,Bot"),
    "TopSilk": ("F_Silkscreen.gto", "Legend,Top"),
    "BotSilk": ("B_Silkscreen.gbo", "Legend,Bot"),
    "Board": ("Edge_Cuts.gm1", "Profile,NP"),
}
FILES={k+".gbr":v[0] for k,v in LAYERS.items()}
FILES.update({"Plated_Drill.drl":"PTH.drl","NoPlated_Drill.drl":"NPTH.drl"})

def require(test, why):
    if not test:
        raise ValueError(why)

def geometry(lines):
    return [l for l in lines if not l.startswith(("G04","%TF","%TA","%TD","%TO"))]

def parse_drill(lines,kind):
    require(lines[0]=="M48" and lines[-1]=="M30" and
            all(x in lines for x in ["METRIC","G90","G05","; #@! TF.FileFunction,"+kind]),"drill format")
    tools, hits, selected={}, {}, None
    for l in lines:
        if l.startswith(";") or l in ("M48","FMAT,2","METRIC","%","G90","G05","T0","M30"):
            continue
        m=re.fullmatch(r"(T\d+)C(\d+\.\d{3})",l)
        if m:
            require(m[1] not in tools,"duplicate tool")
            tools[m[1]]=round(1000*float(m[2]))
        elif l in tools:
            selected=tools[l]
        else:
            m=re.fullmatch(r"X(-?\d+(?:\.\d*)?)Y(-?\d+(?:\.\d*)?)",l)
            require(m and selected, "unexpected drill instruction "+l)
            xy=(float(m[1]),float(m[2]))
            require(xy not in hits,"coincident holes")
            hits[xy]=selected
    return hits

# Draw commands from the separately plotted KiCad X2 layers, excluding attributes and comments.
EXPECTED={'gbl': '0be311c3314e637d8f5b881288c81d888e7893eb1c520775960b004c59cc9c1a', 'gbo': '8d9e1c885def552fed4e4298a2a015720298b1feef0ffc70704100ed3e467381', 'gbs': '63a74b1fa3db75cf195a737b853fc4f6235062875f18fce136f10b05df4d09d1', 'gm1': '1be9ee4cdaaaa209d1b9cfa2a9decfbbe6ec00d3635ffc77a824417635b3de0e', 'gtl': '034424eaf6e323158a8827b67a7248aef887a0e61dbfdcd061e5c388d39d8101', 'gto': 'aad0397ae9e23000de10f3a1d6a5e2b96b03c1f8c6c75e14e74e687a698eda2a', 'gts': '399c7f98c7432816a4fe13310e3621135b1b759197e0b821e98c669285fec072'}
DRILLS={'Plated_Drill.drl': '71acb611e0c79cec66e4ccc4626753a3c921f1658aafcab1e5404e89b8d44c6a', 'NoPlated_Drill.drl': '11beb7d64d57aa3ff65999fcb628f4ee4cdade657f1340f2e2f11a784b9aeb5d'}

def check(order):
    with ZipFile(order) as z:
        require(len(z.infolist())==9 and set(z.namelist())==set(FILES),"expected seven layers and two drills only")
        require(sum(f.file_size for f in z.infolist())<4000000,"unexpected ZIP expansion")
        for k,(suffix,kind) in LAYERS.items():
            now=z.read(k+".gbr").decode().splitlines()
            require("G04 #@! TF.FileFunction,"+kind+"*" in now and
                    all(x in now for x in ("%MOMM*%","%FSLAX46Y46*%")) and now[-1]=="M02*" and
                    not any(x.startswith(("%TF","%TA","%TO","%TD")) for x in now),k+" header")
            expected_hash=EXPECTED[suffix.split(".")[-1]]
            require(sha256("\n".join(geometry(now)).encode()).hexdigest()==expected_hash,k+" P7 graphics mismatch")
            if k.endswith("Silk"):
                tools=[l for l in now if l.startswith("%ADD")]
                widths=[float(re.fullmatch(r"%ADD\d+C,([.0-9]+)\*%",l)[1]) for l in tools]
                require(widths and min(widths)>=0.15 and sum(l.endswith("D01*") for l in now)>2000,k+" silk rules")
                print(k,"minimum stroke",min(widths),"mm")
        for name,kind in [("Plated_Drill.drl","Plated,1,2,PTH"),("NoPlated_Drill.drl","NonPlated,1,2,NPTH")]:
            holes=parse_drill(z.read(name).decode().splitlines(),kind)
            coords = sorted((round(x*1000),round(y*1000),size) for (x,y),size in holes.items())
            require(sha256(repr(coords).encode()).hexdigest()==DRILLS[name],name+" drill positions or tools")
            require(all(d%100==0 and d>=300 for d in holes.values()),name+" drill grid")
            require(len(holes)==(266 if kind.startswith("Plated") else 4),name+" hole count")
            print(name,len(holes),"holes, tools (um)",sorted(Counter(holes.values()).items()))
    print("PASS",order.name,sha256(order.read_bytes()).hexdigest())

if __name__=="__main__":
    if len(sys.argv)>2:
        raise SystemExit("usage: python3 verify/check_order.py [order.zip]")
    check(Path(sys.argv[1]) if len(sys.argv)==2 else ROOT/"fabrication"/ORDER)
