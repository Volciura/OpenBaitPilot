"""Check Rev B assignments, socket pitch and actual KiCad pad nets without KiCad."""
import csv
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent


def rows(name):
    with (ROOT / name).open(encoding="utf-8", newline="") as source:
        return list(csv.DictReader(source))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check(signals, dma):
    owners = {}
    for row in signals:
        name = row["net"]
        require(name and None not in row, f"Invalid signal row: {row}")
        for column in ("net", "stm32", "c3", "s3", "socket"):
            if not row[column]:
                continue
            key = (column, row[column].strip().upper())
            if key in owners:
                raise ValueError(f"Duplicate {key}: {owners[key]}, {name}")
            owners[key] = name

    # Keep the entire SD bus dedicated even in 1-bit mode.
    for name, pin in {
        "SD_D0": "PC8", "SD_D1": "PC9", "SD_D2": "PC10", "SD_D3": "PC11",
        "SD_CK": "PC12", "SD_CMD": "PD2", "WK_UP": "PA0", "UNUSABLE": "PA1",
        "RC_SERVO": "PA3", "RC_SENS": "PB10", "GPS_TX": "PB6",
        "BAT_I": "PA4", "BAT_V": "PC0", "MARKER": "PE10",
        "RUDDER": "PA7", "HOPPER": "PB0", "MOTOR": "PA6",
    }.items():
        require(owners.get(("stm32", pin)) == name, f"{pin} reserved for {name}")
    links = {
        "C3_RX": ("PC6", "GPIO4", "", ""), "C3_TX": ("PC7", "GPIO5", "", ""),
        "ECHO_RX": ("", "GPIO20", "", ""), "ECHO_TX": ("", "GPIO21", "", ""),
        "S3_NCS": ("PB12", "", "GPIO10", "P1.16"),
        "S3_CLK": ("PB13", "", "GPIO12", "P1.18"),
        "S3_MISO": ("PB14", "", "GPIO13", "P1.19"),
        "S3_MOSI": ("PB15", "", "GPIO11", "P1.17"),
        "S3_READY": ("PD12", "", "GPIO14", "P1.20"),
        "LIDAR_RX": ("", "", "GPIO17", "P1.10"),
        "LIDAR_TX": ("", "", "GPIO18", "P1.11"),
    }
    actual = {r["net"]: tuple(r[k] for k in ("stm32", "c3", "s3", "socket"))
              for r in signals}
    for name, pins in links.items():
        require(actual.get(name) == pins, f"Check {name} against sheet 2")
    for name, pins in actual.items():
        if name.startswith("SD_") or name in ("WK_UP", "UNUSABLE"):
            require(not any(pins[1:]), f"Forbidden connection on {name}")

    # Pin numbers from Connector_Pinout_RevB.csv, viewed from cable side.
    peers = {r["net"]: r["peer"].split()[0] for r in signals}
    for column, name in enumerate(("RUDDER", "HOPPER", "MOTOR", "RC_SENS", "RC_SERVO"), 1):
        require(peers.get(name) == f"J4.{column * 3}", f"J4 column {column}: {name}")
    require(peers["ECHO_TX"] == "J15.4" and peers["ECHO_RX"] == "J15.3", "Check J15")

    streams = set()
    for row in dma:
        key = (int(row["controller"]), int(row["stream"]))
        require(key not in streams, f"Shared DMA stream: {key}")
        streams.add(key)  # A different channel does not make the stream free.


def blocks(text, prefix):
    """Read nested KiCad expressions without assuming one pad per line."""
    pattern = r"\(" + r"\s+".join(map(re.escape, prefix.split())) + r"(?=\s)"
    for match in re.finditer(pattern, text):
        depth = 0
        for token in re.finditer(r'"(?:\\.|[^"\\])*"|[()]', text[match.start():]):
            depth += (token[0] == "(") - (token[0] == ")")
            if not depth:
                yield text[match.start():match.start() + token.end()]
                break
        else:
            raise ValueError(f"Unclosed {prefix}")


def pad_nets(part):
    for pad in blocks(part, "pad"):
        number = re.match(r'\(pad\s+"([^"]*)"', pad)
        net = re.search(r'\(net\s+(?:\d+\s+)?"([^"]+)"', pad)
        require(number, "Missing pad number")
        yield number[1], net[1] if net else None


def check_board(board, signals):
    parts = {}
    for part in blocks(board, "footprint"):
        ref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', part)
        require(ref and ref[1] not in parts, "Invalid or duplicate reference")
        pins = list(pad_nets(part))
        if ref[1] == "U1":
            require([net for pin,net in pins if pin == "5V"] == ["+5V_SYS"]*2,
                    "Both DevEBox 5V pins must be on the system supply")
            require([net for pin, net in pins if pin == "3V3"] == ["+3V3"] * 4,
                    "Check all four DevEBox 3V3 pads")
        parts[ref[1]] = dict(pins)
    require(not ({"F1", "R8", "R11", "J17"} & parts.keys()), "Unexpected old component in P6")
    require("OpenBaitPilot B / PCB24 P6" in board, "Wrong board revision")
    require(not any(r.startswith("JP") for r in parts), "Unexpected power jumper")
    require(all('"' + name + '"' not in board for name in
                ("+5V_STM", "+5V_ESP", "+5V_S3", "+5V_LIDAR", "SONAR_LINK", "V_IMU")),
            "Old jumper net remains")
    for ref in ("J9", "J13", "J15"):
        part = next(p for p in blocks(board, "footprint") if f'"Reference" "{ref}"' in p)
        require(part.startswith('(footprint "Connector_PCB24:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical_PCB24_D1.00"'),
                f"Incorrect JST XH on {ref}")
        require(len(parts[ref]) == 4, f"Check number of contacts on {ref}")
    for ref, value in {"D1": "SMBJ6.0A", "D2": "SS14", "J15": "KOGGER"}.items():
        part = next(p for p in blocks(board, "footprint") if f'"Reference" "{ref}"' in p)
        require(f'"Value" "{value}"' in part, f"Unexpected P3 value on {ref}")
    for ref, expected in {
        "J4": ["GND", "+5V_SYS", "RUDDER_PWM", "GND", "+V_BUNKER", "HOPPER_PWM",
               "GND", None, "ESC_PWM", "GND", None, "IBUS_SENS", "GND", "+5V_SYS", "IBUS_RC"],
        "J13": ["+3V3", "GND", "IMU_SCL", "IMU_SDA"],
        "J9": ["+5V_SYS", "GND", "GPS_TXD", "GPS_RXD_RESERVED"],
        "J15": ["SONAR_VCC", "GND", "SONAR_RX20", "SONAR_TX21"],
        "J16": ["GND", "LIDAR_RX", "LIDAR_TX", "+5V_SYS"],
        "C5": ["+3V3", "GND"],
        "C7": ["+5V_SYS", "GND"], "C8": ["SONAR_VCC", "GND"],
        "J2": ["GND", "+V_BUNKER"],
        "D2": ["SONAR_VCC", "+V_BUNKER"], "D1": ["SONAR_VCC", "GND"],
        "C9": ["SONAR_VCC", "GND"],
        "J1": ["GND", "+5V_SYS"], "J3": ["GND", "VBAT_LIGHT"],
        "R9": ["+3V3", "S3_NCS"],
        "R10": ["GND", "S3_READY"], "C6": ["+5V_SYS", "GND"],
    }.items():
        for number, net in enumerate(expected, 1):
            actual = parts[ref][str(number)]
            require(actual == net or (not net and actual.startswith("unconnected-")),
                    f"Wrong net on {ref}.{number}")
    for net, contacts in {
        "+3V3": {"U1.3V3", "J13.1", "C5.1", "R5.1", "R6.1", "R7.1", "R9.1"},
        "+5V_SYS": {"C1.1", "C2.1", "C6.1", "C7.1", "J1.2", "J16.4", "J4.14", "J4.2",
                    "J8.1", "J9.1", "JS3.21", "U1.5V", "U2.5V"},
        "+V_BUNKER": {"J2.2", "J4.5", "C3.1", "C4.1", "D2.2"},
        "VBAT_LIGHT": {"J3.2", "J7.1"},
        "SONAR_RX20": {"J15.3", "U2.GPIO20"}, "SONAR_TX21": {"J15.4", "U2.GPIO21"},
        "SONAR_VCC": {"D2.1", "D1.1", "C8.1", "C9.1", "J15.1"}
    }.items():
        actual = {f"{ref}.{pad}" for ref, pins in parts.items() for pad, n in pins.items() if n == net}
        require(actual == contacts, f"Unexpected terminal on {net}: {actual}")
    connectors = rows("Connector_Pinout_RevB.csv")
    expected_pairs = {(r,i) for r in parts if re.fullmatch("J[0-9]+", r) for i in parts[r]}
    require(len(connectors) == len(expected_pairs) and
            {(list(row.values())[0], row["Контакт PCB"]) for row in connectors} == expected_pairs,
            "Incomplete or duplicate connector table")
    for row in connectors:
        require(None not in row and None not in row.values(), "Malformed connector table row")
        ref, pad, name = list(row.values())[0], row["Контакт PCB"], row["Сеть KiCad"]
        n = parts[ref][pad] or ""
        require(name == n or (name.startswith("unconnected-") and n.startswith("unconnected-")),
                f"Check connector table {ref}.{pad} = {name} vs {n}")
    for pin, net in {"PC6": "BRIDGE_RX4", "PC7": "BRIDGE_TX5", "PE10": "MARKER_CTRL",
                     "PC0": "ADC_VOLT", "PA4": "ADC_CURR"}.items():
        require(parts["U1"][pin] == net, f"Wrong net on U1.{pin}")
    for pin in ("PC8", "PC9", "PC10", "PC11", "PC12", "PD2", "PA0", "PA1"):
        name = parts["U1"][pin]
        require(not name or (name.startswith("unconnected-") and board.count(f'(net "{name}")') == 1),
                f"Unexpected connection on U1.{pin}")
    for row in signals:
        if row["stm32"] and row["s3"]:
            require(parts["U1"][row["stm32"]] == row["net"], f'Check {row["net"]}')
    for pin, net in {"GPIO4": "BRIDGE_RX4", "GPIO5": "BRIDGE_TX5",
                     "GPIO20": "SONAR_RX20", "GPIO21": "SONAR_TX21"}.items():
        require(parts["U2"][pin] == net, f"Wrong net on U2.{pin}")


def check_socket(signals):
    name = "ESP32-S3_N16R8_Weld_2x22_W25.40"
    lib = (ROOT / "OBP.pretty" / (name + ".kicad_mod")).read_text(encoding="utf-8")
    board = (ROOT / "OpenBaitPilot-RevB.kicad_pcb").read_text(encoding="utf-8")
    check_board(board, signals)
    placed = list(blocks(board, f'footprint "OBP:{name}"'))
    require(len(placed) == 1 and '"JS3"' in placed[0], "Expected one JS3 on carrier")
    # JS3 uses a 90 degree rotation relative to the library footprint.
    origin = next(blocks(placed[0], "at"))
    require(tuple(map(float, origin[3:-1].split())) == (1.905, 36.67, 90),
            "JS3 must match the board template, with the antenna outside the left edge")
    nets = {21: "+5V_SYS", 22: "GND", 23: "GND", 43: "GND", 44: "GND"}
    for row in signals:
        if row["socket"]:
            header, pin = row["socket"].split(".")
            n = int(pin) + {"P1": 0, "P2": 22}[header]
            require(1 <= int(pin) <= 22 and n not in nets, "Invalid JS3 signal pin")
            nets[n] = row["net"]
    for part, expected in [(lib, {}), (placed[0], nets)]:
        seen = set()
        for pad in blocks(part, "pad"):
            pin = re.match(r'\(pad\s+"(\d+)"\s+thru_hole', pad)
            require(pin, "Expected numbered through-hole pad")
            n = int(pin[1])
            require(1 <= n <= 44 and n not in seen, f"Invalid JS3 pad {n}")
            seen.add(n)
            side, i = divmod(n - 1, 22)
            at = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)', pad)
            require(at and abs(float(at[1]) - side * 25.4) < 0.001 and
                    abs(float(at[2]) - i * 2.54) < 0.001, f"Check JS3 pad {n}")
            require(re.search(r'\(drill\s+1(?:\.0+)?\)', pad), f"Check JS3 drill {n}")
            net = re.search(r'\(net\s+(?:\d+\s+)?"([^"]+)"', pad)
            actual = net[1] if net else None
            if actual and actual.startswith("unconnected-(JS3-"):
                actual = None
            require(actual == expected.get(n), f"Wrong net on JS3.{n}")
        require(len(seen) == 44, "Expected 44 JS3 pads")


if __name__ == "__main__":
    signals, dma = rows("signals.csv"), rows("dma.csv")
    check(signals, dma)
    check_socket(signals)
    print(f"Rev B PCB24 P6 OK: {len(signals)} signal/reserve rows, {len(dma)} DMA streams, 44 S3 pads")
