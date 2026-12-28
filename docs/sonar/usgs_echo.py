"""Reproduce the second-return experiment on the three USGS Kogger logs.

Python 3.7+, standard library. Only the specific KP2 recorder layout in
doi:10.5066/P99IV3FC is supported. No sediment or plant labels are inferred.
"""
import argparse
import csv
import struct
from collections import Counter
from pathlib import Path
from statistics import median


def frames(buf, counts):
    """Scan KP2 frames, ignoring nested NMEA, incomplete and damaged records."""
    cursor = 0
    while True:
        start = buf.find(b"\xcc\x55", cursor)
        if start < 0 or start + 5 > len(buf):
            return
        cursor = start + 1
        length = struct.unpack_from("<H", buf, start + 2)[0]
        end = start + length
        if length < 10 or length > 384 or end > len(buf):
            continue
        a = b = 0
        for value in buf[start + 2:end - 2]:
            a += value
            b += a
        if (a & 255, b & 255) != (buf[end - 2], buf[end - 1]):
            counts["bad_checksum"] += 1
            continue
        cursor = end
        if length < 25 or buf[start + 4:start + 7] != b"\x10\x0e\x00":
            continue
        mode, code = struct.unpack_from("<BH", buf, start + 20)
        if mode == 9 and code == (0x14 << 3) and length == 29:
            khz, cycles, boost = struct.unpack_from("<HBB", buf, start + 23)
            counts[f"transducer_{khz}kHz_{cycles}cycles_boost{boost}"] += 1
        if mode in (1, 9) and code in (8, 16, 24):
            yield code >> 3, buf[start + 23:end - 2]


def traces(buf, counts):
    """A ping needs ID_TIMESTAMP, five ordered ID_CHART chunks and ID_DIST."""
    t = None
    profile = bytearray()
    for msg, payload in frames(buf, counts):
        if msg == 1 and len(payload) == 4:
            t = struct.unpack("<I", payload)[0]
            counts["timestamps"] += 1
            profile.clear()
        elif t is not None and msg == 3:
            if len(payload) != 106 or struct.unpack_from("<HHH", payload) != (len(profile), 10, 0):
                t = None
                continue
            profile.extend(payload[6:])
        elif t is not None and msg == 2:
            if len(profile) == 500 and len(payload) == 4:
                counts["full"] += 1
                yield t, struct.unpack("<I", payload)[0], bytes(profile)
            t = None


def measure(data, distance_mm):
    """Gates in centimetres for the 10 mm samples in this dataset only."""
    amplitude = max(data[18:])
    peak = data.index(amplitude, 18)
    if not (60 <= peak <= 220 and 150 <= amplitude <= 250 and
            abs(distance_mm - peak * 10) <= 50):
        return None
    center = 2 * peak
    search = data[center - 20:center + 21]
    strength = max(search)
    shift = search.index(strength) - 20
    background = median(data[center - 40:center - 24] + data[center + 25:center + 41])
    return peak, amplitude, shift, strength, strength - background


def pct(xs, p):
    return sorted(xs)[round((len(xs) - 1) * p)]


def report(path, writer):
    counts = Counter()
    shifts = []
    broad = []
    gates = {offset: [] for offset in (-30, 0, 9, 30)}
    bands = {60: [], 100: [], 150: []}
    for t, dist, trace in traces(path.read_bytes(), counts):
        row = measure(trace, dist)
        if row is None:
            continue
        counts["eligible"] += 1
        peak, amplitude, shift, second, contrast = row
        # Negative control for the narrow search: do not use 2P to pick this peak.
        later = trace.index(max(trace[peak + 30:]), peak + 30)
        broad.append(later - 2 * peak)
        # Compare equally wide windows BEFORE selecting secondary peaks.
        for offset, readings in gates.items():
            center = 2 * peak + offset
            readings.append(max(trace[center - 3:center + 4]))
        accepted = contrast >= 30 and abs(shift) < 20
        if writer:
            writer.writerow([path.name, t, dist, *row, int(accepted)])
        if accepted:
            shifts.append(shift)
            bands[max(k for k in bands if k <= peak)].append(second)
    print(path.name, dict(counts))
    if counts["eligible"]:
        print("Unrestricted later peak, offsets P10/50/90 (cm):",
              [pct(broad, q) for q in (.1, .5, .9)])
        print("Within 20 cm of 2P: %.1f%%" %
              (100 * sum(abs(d) <= 20 for d in broad) / len(broad)))
        print("Median of 7-bin maxima by offset (cm), all eligible:",
              [(k, median(v)) for k, v in gates.items()])
    if not shifts:
        print("No qualifying returns. Check file layout and selection.")
        return
    print("Selected:", len(shifts), "offset P10, P50, P90 (cm):",
          [pct(shifts, q) for q in (.1, .5, .9)])
    for offset in (0, 9):
        hits = sum(abs(delta - offset) <= 3 for delta in shifts)
        print("Within 3 cm of 2P + %d cm: %.1f%%" % (offset, 100 * hits / len(shifts)))
    print("By P (cm), count and median secondary peak (u8):",
          [(k, len(v), median(v)) for k, v in bands.items() if v])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--csv", type=Path, help="New file for candidate diagnostics")
    args = parser.parse_args()
    stream = args.csv.open("x", encoding="utf-8", newline="") if args.csv else None
    try:
        writer = csv.writer(stream) if stream else None
        if writer:
            writer.writerow(["file", "timestamp_ms", "dist_mm", "p_cm", "peak_u8",
                             "offset_cm", "secondary_u8", "contrast_u8", "accepted"])
        for path in args.logs:
            report(path, writer)
    finally:
        if stream:
            stream.close()


if __name__ == "__main__":
    main()
