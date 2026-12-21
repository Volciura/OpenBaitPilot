"""Check a P4 order against independently verified artwork and drill positions.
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
ORDER="OpenBaitPilot-RevB-PCB24-P4-PCB-only.zip"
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
EXPECTED={'gbl': '769a36978fa4a04a065965e8bddd127e9a34f786e282022fdbe0cf6a985ab2b8', 'gbo': 'df14725566f5192f261efa66a4ec34d1a3cdb8ea9d27418f6abc586b60ad5d11', 'gbs': 'b8d6866f229262b4818f09193776bd123cda6448753ec791f01a9955bdb483c0', 'gm1': 'a3d2e232f77645bdac2fd0fa1bb9111395f4a6c522d9800582ae23763495f47c', 'gtl': '8860e18ea625e53057988db58314f609e94e711bce2c2dc65f97d186a36bbb04', 'gto': 'e893ddcf1c9b373fa84987e3f9bc3a35a5c6784264dca2c7946f0e78e7a3a939', 'gts': '1e20552e8161a921e6bd6245a12d68ee291768e8ce88ffb688b26d9fe37d799a'}
DRILLS={'Plated_Drill.drl': 'fbc04c389391ce6e506cc2e3d97a807fdd4db658bd0e3b69f727620aa5dd3145', 'NoPlated_Drill.drl': 'ea7d76c356a33182628235ce73c96ac3c51cae7b6393d57750fc2a963966d75e'}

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
            require(sha256("\n".join(geometry(now)).encode()).hexdigest()==expected_hash,k+" P4 graphics mismatch")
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
            require(len(holes)==(269 if kind.startswith("Plated") else 4),name+" hole count")
            print(name,len(holes),"holes, tools (um)",sorted(Counter(holes.values()).items()))
    print("PASS",order.name,sha256(order.read_bytes()).hexdigest())

if __name__=="__main__":
    if len(sys.argv)>2:
        raise SystemExit("usage: python3 verify/check_order.py [order.zip]")
    check(Path(sys.argv[1]) if len(sys.argv)==2 else ROOT/"fabrication"/ORDER)
