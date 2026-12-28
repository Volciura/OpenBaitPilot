"""Integration with a firmware-generated FAT image and two PC builds."""
from pathlib import Path
import json
import struct
import subprocess
import sys
import zlib

work = Path(sys.argv[1])
trips = work / "trips"
replay = work / "replay"
inspect_cli = Path("tools/blackbox/inspect_trip.py")
view_cli = Path("tools/blackbox/view_trip.py")


def run(expected, *args):
    result = subprocess.run(list(map(str, args)), stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, universal_newlines=True)
    if result.returncode != expected:
        raise AssertionError((expected, args, result.stdout, result.stderr))
    assert "runtime error:" not in result.stderr, result.stderr
    return result


for trip in sorted(trips.glob("*.BBX")):
    assert run(0, replay, trip).stdout.startswith("PASS ")
manual = trips / "00000001.BBX"
delivery = trips / "00000002.BBX"
original = delivery.read_bytes()
for suffix in ("a", "b"):
    run(0, replay, delivery, "--csv", work / (suffix + ".csv"))
assert (work / "a.csv").read_bytes() == (work / "b.csv").read_bytes()
assert "expected_motor_us" in (work / "a.csv").read_text()
assert len((work / "a.csv").read_text().splitlines()) > 1200
# A controlled change lives exclusively in a temporary host-only copy.
changed = run(1, work / "changed", manual)
assert "DIVERGENCE step=1 " in changed.stderr and "field=motor_us expected=1700 actual=1701" in changed.stderr
print(changed.stderr.strip())

for filename in ("00000001.OBP", "00000002.BBX"):
    out = work / ("export-" + filename)
    run(0, sys.executable, inspect_cli, trips / filename, "--out", out)
    assert (out / "telemetry.csv").stat().st_size > 1000
    assert (out / "metadata.json").is_file() and (out / "events.json").is_file()
    report = json.loads((out / "report.json").read_text())
    assert report["error"] is None
    assert report["controller_inputs"] == ("available" if filename.endswith("BBX") else "legacy")
    run(0, sys.executable, view_cli, out)
    html = (out / "view.html").read_text(encoding="utf-8")
    assert "@@TRIP@@" not in html and "<script" in html
    run(2, sys.executable, view_cli, out)
    if filename.endswith("BBX"):
        assert report["metrics"]["first_target"]["drop_command"]["distance_m"] < 1
        model = json.loads(html.split('<script id="trip" type="application/json">')[1].split('</script>')[0])
        first = model["rows"][0]
        assert abs(first[11] - 1.2) < .01 and first[12] == [0, 0] and abs(first[13][1] - 10) < .01

for level in (1, 3):
    log = work / ("level%d" % level) / delivery.name
    run(2 if level == 1 else 0, replay, log)
    out = log.parent / "export"
    run(0, sys.executable, inspect_cli, log, "--out", out)
    report = json.loads((out / "report.json").read_text())
    assert report["recorded_steps"] == (0 if level == 1 else 1223)
    assert report["controller_inputs"] == ("brief" if level == 1 else "available")
    assert ("6" in report["block_counts"]) == (level == 3)

run(2, replay, trips / "00000001.OBP")
run(2, replay, delivery, "--csv", delivery)
assert original == delivery.read_bytes()
bad = work / "bad.BBX"
# Short END, damaged CRC and valid CRC with wrong sequence or invalid state.
for i, data in enumerate((original[:-3], original[:-44], original[:-1] + bytes([original[-1] ^ 1]))):
    bad.write_bytes(data)
    run(2, replay, bad)
    out = work / ("torn-%d" % i)
    run(1, sys.executable, inspect_cli, bad, "--out", out)
    assert (out / "recovered.BBX").read_bytes() == original[:-44]
    assert bad.read_bytes() == data


def edit(pos, value):
    data = bytearray(original)
    data[pos] = value
    end = 20 + struct.unpack_from("<H", data, 6)[0]
    struct.pack_into("<I", data, end, zlib.crc32(data[:end]))
    bad.write_bytes(data)
    run(2, replay, bad)


edit(8, 2)
edit(20 + 16, 1)
edit(20 + 76 + 65 * 4, 99)
print("Black Box: two identical replay passes, modified controller, recovery, bad CRC/schema PASS")
