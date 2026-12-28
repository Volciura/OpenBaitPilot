"""CLI tests. Run with python3 tests/test_inspect_trip.py."""
import csv
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "tools/blackbox/inspect_trip.py"
PARAMETERS = re.findall(r'AP_PARAM\((\d+), (\w+), ([^,]+), .*?"([^"]+)"\)',
                        (ROOT / "Core/Inc/ap_settings.def").read_text(encoding="utf-8"))
DEFAULTS = [float(p[2].rstrip("f")) for p in PARAMETERS]
# The inspector checks the settings header and skips the replay-only state.
STATE = struct.pack("<65fH", *DEFAULTS, 1).ljust(4537, b"\0")
FULL_STEP = b"\x00\x7f" + bytes(245)


def crc(data):
    return data + struct.pack("<I", zlib.crc32(data))


def block(kind, seq, ms, payload):
    return crc(struct.pack("<4sBBHIQ", b"BBX1", kind, 0, len(payload), seq, ms) + payload)


def open_trip(state=STATE, level=1, media=0xfedcba9876543210, file_id=7, boot=3, prev=41):
    body = struct.pack("<QII4BII16s32s", media, file_id, boot, level, 3, 1, 0,
                       42, prev, b"P7 Nano", b"test")
    return block(1, 1, 0, body + state)


def close(seq, ms, traces, dropped=0, steps=45):
    return block(255, seq, ms, struct.pack("<5I", 2, steps, traces, dropped, 420))


def trace(n, ms, cross=1., head=359., gps=1, state=2, lat=0, lon=0, speed=1., yaw=0.):
    b = bytearray(140)
    struct.pack_into("<IIHIii", b, 0, n, n, 3, ms, lat, lon)
    struct.pack_into("<5f", b, 22, speed, 180., 1., cross, 5.)
    struct.pack_into("<5H", b, 42, 1600, 1400, 2000, 0, 0)
    b[52:60] = bytes([3, 1, gps, state, 0, 0, 0, 1])
    struct.pack_into("<6f", b, 60, head, yaw, head, 1.25, 12.5, math.nan)
    struct.pack_into("<3I4B", b, 84, 0, 20261228, ms, 9, 1, 2, 3)
    struct.pack_into("<3H", b, 100, 1500, 1400, 2000)
    b[106:112] = bytes([1, 0, 1, 0, 2, 3])
    struct.pack_into("<6if", b, 112, 1000, 0, -100, 500, -500, 0, .3)
    return bytes(b)


def obr(n, ms):
    return crc(struct.pack("<4sBBHII", b"OBR1", 1, 0, 100, ms, n) + trace(n, ms)[:100])


class TestInspectTrip(unittest.TestCase):
    def run_file(self, data, expected=0, legacy=False):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        src = Path(tmp.name) / ("test.OBP" if legacy else "test.BBX")
        src.write_bytes(data)
        self.out = src.parent / "export"
        self.command = [sys.executable, str(SCRIPT), str(src), "--out", str(self.out)]
        p = subprocess.run(self.command, capture_output=True, text=True)
        self.assertEqual(p.returncode, expected, p.stdout + p.stderr)
        self.assertEqual(src.read_bytes(), data)
        self.report = json.loads(p.stdout)
        self.assertEqual(self.report, self.read("report.json"))
        self.meta = self.read("metadata.json")
        self.events = self.read("events.json")
        with (self.out / "telemetry.csv").open(newline="", encoding="utf-8") as f:
            self.rows = list(csv.DictReader(f))

    def read(self, name):
        return json.loads((self.out / name).read_text(encoding="utf-8"))

    def test_bbx(self):
        event = struct.pack("<I8B8B", 2 | 4, *([0] * 8), 3, 2, 12, 0, 1, 2, 0x17, 7)
        data = (open_trip() + block(2, 2, 0, trace(1, 0)) + block(3, 3, 100, event)
                + block(5, 4, 120, STATE) + block(6, 5, 200, bytes(24)) + close(6, 250, 1))
        self.run_file(data)
        self.assertEqual(self.report["status"], "complete")
        self.assertEqual(self.report["valid_bytes"], len(data))
        self.assertEqual(self.meta["media_id_hex"], "FEDCBA9876543210")
        self.assertEqual(self.meta["previous_trip_no"], 41)
        self.assertEqual(self.meta["end"]["peak_queue_bytes"], 420)
        self.assertEqual(self.meta["setting_units"], {p[1]: p[3] for p in PARAMETERS})
        for i, (num, name, _, unit) in enumerate(PARAMETERS):
            self.assertEqual(int(num), i + 1)
            self.assertEqual(list(self.meta["settings"])[i], name)
            self.assertAlmostEqual(self.meta["settings"][name], DEFAULTS[i], places=5)
        self.assertEqual(self.events[0]["new"]["esc_blocked"], 2)
        self.assertEqual(self.events[0]["new"]["command_result"], 7)
        self.assertEqual(self.meta["codes"]["mission_reason"][12], "CROSS_TRACK")
        self.assertEqual(self.rows[0]["current_a"], "")
        self.assertEqual(self.rows[0]["motor_us"], "1600")
        self.assertEqual(self.rows[0]["output_motor_us"], "1500")
        self.assertEqual(self.rows[0]["home_lat_e7"], "-100")

    def test_legacy_and_wrap(self):
        self.run_file(obr(1, 0xfffffffe) + obr(2, 8), legacy=True)
        self.assertEqual(self.report["status"], "intact_segment")
        self.assertEqual(self.rows[1]["mono_ms"], str(2**32 + 8))
        self.assertIsNone(self.report["metrics"])
        self.assertIsNone(self.meta["settings"])
        self.assertEqual(self.events, [])
        self.assertNotIn("output_motor_us", self.rows[0])
        prefix = obr(1, 3)
        self.run_file(prefix + obr(2, 100)[:-1], 1, True)
        self.assertEqual((self.out / "recovered.OBP").read_bytes(), prefix)
        self.run_file(prefix + obr(2, 1), 1, True)
        self.assertIn("clock", self.report["error"])

    def test_diagnostics_and_restored_settings(self):
        state = bytearray(STATE)
        struct.pack_into("<f", state, 4, 6.)
        stats = struct.pack("<6I", 40, 8, 226, 600, 0, 98)
        data = (open_trip() + block(5, 2, 50, state) + block(5, 3, 60, STATE)
                + block(6, 4, 80, stats) + close(5, 100, 0))
        self.run_file(data)
        self.assertEqual(self.events[0]["settings"]["capture_distance_m"], 6)
        self.assertEqual(self.events[1]["settings"], self.meta["settings"])
        self.assertEqual(self.events[2]["diagnostics"]["max_control_gap_ms"], 8)
        self.assertEqual(self.report["mean_bytes_per_s"], len(data) / .1)

    def test_first_corrupt_block_ends_recovery(self):
        prefix = open_trip() + block(2, 2, 0, trace(1, 0))
        data = close(3, 250, 1)
        for tail in (b"", data[:18], data[:-1], data[:-1] + bytes([data[-1] ^ 1]) + data,
                     close(4, 250, 1), block(2, 3, 200, b""), block(4, 3, 300, b"x" * 8193),
                     block(2, 3, 200, trace(3, 200)), block(3, 3, 200, b"bad"), close(3, 250, 2)):
            with self.subTest(length=len(tail)):
                self.run_file(prefix + tail, 1)
                self.assertEqual(self.report["status"], "incomplete")
                self.assertEqual(self.report["error_offset"], len(prefix))
                self.assertEqual((self.out / "recovered.BBX").read_bytes(), prefix)
                self.assertEqual(len(self.rows), 1)
        self.run_file(prefix + close(3, 250, 1, 1), 1)
        self.assertEqual(self.meta["end"]["dropped"], 1)
        self.run_file(prefix + data + data, 1)
        self.assertEqual(self.report["valid_bytes"], len(prefix + data))

    def test_bad_header_and_settings(self):
        for data in (b"", b"bad!", open_trip(STATE[:-1]), open_trip(STATE + b"\x00"),
                     open_trip(STATE[:260] + b"\x02\x00" + STATE[262:]),
                     open_trip(media=0), open_trip(boot=0), open_trip(file_id=2), open_trip(prev=42),
                     open_trip(struct.pack("<f", math.nan) + STATE[4:])):
            self.run_file(data, 1)
            self.assertEqual(self.report["valid_bytes"], 0)
            self.assertNotIn("recovered", self.report)

    def test_controller_batches_and_state_baseline(self):
        # Delta and mask can both be zero. A flush can be later than a step.
        first = FULL_STEP + bytes([0, 0, 10, 0x41]) + bytes(56 + 44)
        following = bytes([255, 0]) + struct.pack("<I", 300)
        after_state = bytes([20]) + FULL_STEP[1:]
        data = (open_trip(level=3) + block(4, 2, 100, first) + block(4, 3, 310, following)
                + block(5, 4, 320, STATE) + block(4, 5, 340, after_state)
                + close(6, 350, 0, steps=5))
        self.run_file(data)
        self.assertEqual(self.report["recorded_steps"], 5)
        self.assertEqual(self.report["block_counts"]["4"], 3)
        self.run_file(open_trip() + close(2, 50, 0, steps=40))
        self.assertEqual(self.report["recorded_steps"], 0)
        self.assertEqual(self.meta["end"]["controller_steps"], 40)

    def test_invalid_steps_discard_whole_batch(self):
        prefix = open_trip(level=2)
        for payload in (b"", FULL_STEP[:-1], bytes(2), b"\1" + FULL_STEP[1:],
                        FULL_STEP + b"\0", FULL_STEP + b"\0\x80",
                        FULL_STEP + b"\xff\0\x01", FULL_STEP + b"\xff\0" + struct.pack("<I", 5),
                        FULL_STEP + bytes([21, 0]), FULL_STEP + bytes(778)):
            with self.subTest(payload_size=len(payload)):
                self.run_file(prefix + block(4, 2, 20, payload), 1)
                self.assertEqual((self.out / "recovered.BBX").read_bytes(), prefix)
                self.assertEqual(self.report["recorded_steps"], 0)

    def test_incomplete_or_misplaced_records(self):
        first = open_trip(level=2)
        steps = first + block(4, 2, 10, FULL_STEP)
        state = steps + block(5, 3, 20, STATE)
        for prefix, bad in ((open_trip(), block(4, 2, 0, FULL_STEP)),
                            (first, close(2, 0, 0, steps=0)),
                            (steps, block(6, 3, 20, bytes(23))),
                            (steps, block(5, 3, 20, STATE[1:])),
                            (steps, close(3, 20, 0, steps=2)),
                            (state, close(4, 30, 0, steps=1)),
                            (state, block(4, 4, 30, b"\0\0"))):
            self.run_file(prefix + bad, 1)
            self.assertEqual((self.out / "recovered.BBX").read_bytes(), prefix)

    def test_metrics_gate_and_weights(self):
        data = open_trip()
        for i, (ms, xte, ok) in enumerate([(0, -1, 1), (100, 3, 1), (400, 5, 1),
                                            (600, 99, 0), (800, 1, 1), (2000, 1, 1)]):
            data += block(2, i + 2, ms, trace(i + 1, ms, cross=xte, gps=ok))
        self.run_file(data + close(8, 2050, 6))
        metrics = self.report["metrics"]
        track = metrics["cross_track"]["straight"]
        self.assertEqual(track, {"max_abs_m": 5., "mean_abs_m": 3.5, "valid_ms": 400})
        self.assertEqual(metrics["straight_heading"]["rms_deg"], 2.)
        self.assertAlmostEqual(metrics["straight_heading"]["valid_fraction"], 5 / 6)
        self.assertIsNone(metrics["turn_radius"])
        self.assertIsNone(metrics["first_target"]["first_entry"])
        self.run_file(open_trip() + block(2, 2, 10, trace(1, 10, gps=0)) + close(3, 15, 1))
        self.assertIsNone(self.report["metrics"]["straight_heading"]["rms_deg"])
        self.assertIsNone(self.report["metrics"]["cross_track"]["straight"])

    def test_arrival_and_drift_use_fixes(self):
        data = open_trip()
        for i, (lat, state) in enumerate([(800, 2), (960, 3), (1050, 3), (1100, 4)]):
            data += block(2, i + 2, i * 200, trace(i + 1, i * 200, lat=lat, state=state))
        self.run_file(data + close(6, 650, 4))
        a = self.report["metrics"]["first_target"]
        self.assertAlmostEqual(a["drop_command"]["distance_m"], .445, places=2)
        self.assertEqual(a["first_entry"]["mono_ms"], 200)
        self.assertAlmostEqual(a["overshoot_m"], 1.112, places=2)
        self.assertAlmostEqual(a["drop_drift_m"], 1.557, places=2)
        self.assertIsNone(a["gnss_error_m"])
        self.assertIsNone(a["observed_stop"])

    def test_steady_turn(self):
        data = open_trip()
        for i in range(11):
            a = math.radians(6 * i)
            lat, lon = round(450 * math.sin(a)), round(450 * (1 - math.cos(a)))
            row = trace(i + 1, 200 * i, lat=lat, lon=lon, speed=5*math.pi/6, yaw=30, head=6*i)
            data += block(2, i + 2, i * 200, row)
        self.run_file(data + close(13, 2100, 11))
        radius = self.report["metrics"]["turn_radius"]
        self.assertAlmostEqual(radius["right_loaded"]["mean_m"], 5., places=1)

    def test_arc_is_separate_and_invalid_imu_is_excluded(self):
        arc = bytearray(trace(1, 0, cross=-2, lat=1100))
        arc[111] |= 4
        bad_imu = bytearray(trace(2, 200, lat=1200))
        bad_imu[59] = 0
        self.run_file(open_trip() + block(2, 2, 0, arc) + block(2, 3, 200, bad_imu)
                      + close(4, 201, 2))
        metrics = self.report["metrics"]
        self.assertIsNone(metrics["straight_heading"]["peak_deg"])
        self.assertIsNone(metrics["cross_track"]["straight"]["mean_abs_m"])
        self.assertEqual(metrics["cross_track"]["turn"]["max_abs_m"], 2)

    def test_no_overwrites(self):
        self.run_file(open_trip() + close(2, 1, 0))
        p = subprocess.run(self.command, capture_output=True)
        self.assertEqual(p.returncode, 2)
        self.assertEqual(self.report, self.read("report.json"))


if __name__ == "__main__":
    unittest.main()
