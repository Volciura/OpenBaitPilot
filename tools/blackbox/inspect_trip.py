#!/usr/bin/env python3
"""Read-only, bounded-memory OBR1 and BBX1 inspector (Python 3.7+).

python3 tools/blackbox/inspect_trip.py 00000001.BBX --out trip-1
Exit 0 for an intact file, 1 for an incomplete or invalid log, 2 for I/O/CLI errors.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import struct
import sys
import zlib


OBR = struct.Struct("<4sBBHII")
BBX = struct.Struct("<4sBBHIQ")
OPEN = struct.Struct("<QIIBBBBII16s32s")
TRACE = struct.Struct("<IIHIii5f5H8B6f3I4B")
EXTRA = struct.Struct("<3H6B6if")
STATE_BYTES = 4537
STEP_GROUPS = (56, 30, 70, 23, 17, 5, 44)  # offsets in bbx_step.h
PAYLOAD_SIZES = {1: OPEN.size + STATE_BYTES, 2: TRACE.size + EXTRA.size,
                 3: 20, 5: STATE_BYTES, 6: 24, 255: 20}
TRACE_FIELDS = """
trace_seq latest_trace_seq trace_count timestamp_ms latitude_e7 longitude_e7
speed_mps heading_deg desired_deg cross_track_m distance_m
motor_us rudder_us hopper_us gps_age_ms imu_age_ms mode rc_ok gps_ok
mission_state mission_reason failsafe_flags power_flags orientation_ok
imu_heading_deg yaw_rate_dps gps_course_deg hdop voltage_v current_a
gps_fix_age_ms gps_date gps_utc_ms satellites load trip_type target_point
""".split()
EXTRA_FIELDS = """
output_motor_us output_rudder_us output_hopper_us headlight marker
esc_blocked drop_phase line_status flags target_lat_e7 target_lon_e7
home_lat_e7 home_lon_e7 leg_start_lat_e7 leg_start_lon_e7 mission_motor
""".split()

# Frozen BBX1 table, so the script works away from the source tree.
# The host test checks IDs, names and units against Core/Inc/ap_settings.def.
PARAMETERS = """
sch_enabled:bool capture_distance_m:m reacquire_ms:ms min_gps_speed_mps:m/s
steering_deadband:fraction capture_yaw_dps:deg/s stable_ms:ms gps_max_age_ms:ms
imu_max_age_ms:ms max_cross_track_m:m max_hdop:ratio min_satellites:count max_speed_mps:m/s
gps_jump_margin_m:m capture_cog_spread_deg:deg los_lookahead_m:m max_track_correction_deg:deg
target_slew_dps:deg/s heading_kp:1/s max_yaw_dps:deg/s yaw_kp:fraction/(deg/s)
yaw_ki:fraction/deg yaw_i_limit:fraction rudder_slew_per_s:fraction/s heading_offset_deg:deg
declination_deg:deg arrival_radius_m:m arrival_stable_ms:ms slowdown_distance_m:m
approach_radius_m:m cruise_fraction:fraction approach_fraction:fraction
departure_fraction:fraction motor_slew_per_s:fraction/s leg_timeout_ms:ms rc_wait_ms:ms
anchor_exit_radius_m:m anchor_fraction:fraction hopper_open_us:us hopper_closed_us:us
hopper_open_ms:ms hopper_closed_ms:ms confirmation_ms:ms lake_radius_m:m
max_mission_distance_m:m rudder_direction:sign scan_spacing_m:m scan_fraction:fraction
auto_motor_min_us:us auto_motor_max_us:us auto_rudder_min_us:us auto_rudder_max_us:us
mission_cross_track_m:m progress_timeout_ms:ms progress_min_m:m battery_rtl_v:V;0=off
battery_stop_v:V;0=off battery_hysteresis_v:V battery_delay_ms:ms overcurrent_a:A;0=off
overcurrent_delay_ms:ms ibus_fs_channel:channel;0=off ibus_fs_value:raw ibus_fs_tolerance:raw
home_anchor_enabled:bool
""".split()
SETTING_UNITS = dict(pair.split(":") for pair in PARAMETERS)


def bits(names):
    return {1 << n: name for n, name in enumerate(names.split())}


RESULTS = """OK BAD_MODE NO_GPS NO_ORIENTATION NO_POINT NO_HOME BAD_SETTINGS
TIMEOUT BAD_COMMAND TOO_FAR STORAGE_UNAVAILABLE BAD_RECORD CROSS_TRACK NO_PROGRESS
GEOFENCE BATTERY_LOW BATTERY_CRITICAL OVERCURRENT NO_POWER APPROACH_UNSAFE
LINE_RISK LINE_UNKNOWN""".split()
CODES = {
    "level": [None, "brief", "diagnostic", "detailed"],
    "trip_kind": [None, "manual", "goto", "delivery", "return", "scan", "anchor"],
    "trip_type": "none goto delivery return scan anchor".split(),
    "end_reason": [None, "idle", "complete", "stopped", "cancel", "replaced", "bench"],
    "mode": "invalid manual save go".split(),
    "mission_state": ("idle approach travel drop confirm wait_rc return anchor "
                      "complete stopped home_reached").split(),
    "mission_reason": RESULTS, "command_result": RESULTS,
    "load": ["unknown", "loaded", "empty"],
    "line_status": ["clear", "risk", "unknown"],
    "esc_blocked": bits("forward reverse"),
    "flags": bits("target_valid home_valid arc anchor_moving"),
    "event_mask": bits("mode mission_state mission_reason drop_phase failsafe_flags "
                       "line_status rc_ok gps_ok orientation_ok esc_blocked command_result"),
    "failsafe_flags": bits("rc gps orientation timeout settings home navigation power"),
    "power_flags": bits("low critical overcurrent unavailable"),
}
UNITS = {"ms": "ms", "us": "us", "mps": "m/s", "deg": "deg", "dps": "deg/s",
         "e7": "1e-7 deg", "m": "m", "v": "V", "a": "A", "date": "YYYYMMDD",
         "hdop": "ratio", "motor": "fraction", "ok": "bool", "headlight": "bool",
         "marker": "bool"}


def parse_settings(body):
    if struct.unpack_from("<H", body, 260)[0] != 1:
        raise ValueError("unsupported state version")
    params = struct.unpack_from("<65f", body)
    if not all(map(math.isfinite, params)):
        raise ValueError("nonfinite settings")
    return dict(zip(SETTING_UNITS, params))


def parse_open(body):
    media, file_id, boot, level, kind, version, flags, trip, prev, board, build = OPEN.unpack_from(body)
    if version != 1 or flags or not 1 <= level <= 3 or not 1 <= kind <= 6:
        raise ValueError("unsupported OPEN version, flags, level or trip kind")
    if not media or not 0 < boot <= file_id or prev >= trip:
        raise ValueError("invalid trip identifiers")
    if any(b and not 32 <= b <= 126 for b in board + build):
        raise ValueError("invalid board or build string")
    settings = parse_settings(body[OPEN.size:])
    return dict(media_id_hex="%016X" % media, file_id=file_id, boot_id=boot, level=level,
                trip_kind=kind, version=version, trip_no=trip, previous_trip_no=prev,
                board=board.rstrip(b"\0").decode("ascii"), build=build.rstrip(b"\0").decode("ascii"),
                settings=settings, setting_units=SETTING_UNITS, state_version=1)


def event_state(data):
    mode, state, reason, phase, failsafe, line, flags, result = data
    return dict(mode=mode, mission_state=state, mission_reason=reason, drop_phase=phase,
                failsafe_flags=failsafe, line_status=line, rc_ok=flags & 1, gps_ok=flags >> 1 & 1,
                orientation_ok=flags >> 2 & 1, esc_blocked=flags >> 3 & 3, command_result=result)


def check_steps(body, ms, last_ms, baseline, count):
    """Validate a whole batch before committing its count. The previous call
    can be in an earlier batch. Block timestamps are flush times."""
    at = 0
    while at < len(body):
        if at + 2 > len(body):
            raise ValueError("truncated step header")
        dt, mask = body[at:at+2]
        at += 2
        if mask > 127 or (baseline and mask != 127):
            raise ValueError("invalid step mask")
        if dt == 255:
            if at + 4 > len(body):
                raise ValueError("truncated step time")
            dt = struct.unpack_from("<I", body, at)[0]
            at += 4
            if dt < 255:
                raise ValueError("noncanonical step time")
        if (baseline == 1 and dt) or last_ms + dt > ms:
            raise ValueError("invalid step time")
        at += sum(length for bit, length in enumerate(STEP_GROUPS) if mask & (1 << bit))
        if at > len(body):
            raise ValueError("truncated step data")
        if count == 0xffffffff:
            raise ValueError("step count overflow")
        last_ms += dt
        count += 1
        baseline = 0
    return last_ms, count


def blocks(src, legacy):
    """Stop at the first untrusted byte. Never scan forward for a magic string."""
    layout = OBR if legacy else BBX
    expected, previous, closed = 1, None, False
    while True:
        header = src.read(layout.size)
        if not header:
            if not (legacy or closed):
                raise ValueError("missing END")
            return
        if closed:
            raise ValueError("data after END")
        if len(header) != layout.size:
            raise ValueError("truncated header")
        magic, kind, flags, size, seq, ms = layout.unpack(header)
        if legacy:
            ms, seq = seq, ms
            if magic != b"OBR1" or kind != 1 or flags or size != TRACE.size:
                raise ValueError("invalid OBR1 header")
            if previous is not None:
                ms = previous + ((ms - previous) & 0xffffffff)
                if ms - previous >= 1 << 31:
                    raise ValueError("backwards OBR1 clock")
        else:
            if magic != b"BBX1" or not kind or flags or size > 8192:
                raise ValueError("invalid BBX1 header")
            if (kind == 1) != (expected == 1):
                raise ValueError("missing or duplicate OPEN")
            if previous is not None and ms < previous:
                raise ValueError("backwards BBX1 clock")
            if kind == 4:
                if not 2 <= size <= 1024:
                    raise ValueError("invalid controller batch length")
            elif kind not in PAYLOAD_SIZES:
                raise ValueError("unknown BBX1 type %d" % kind)
            elif size != PAYLOAD_SIZES[kind]:
                raise ValueError("invalid payload length for type %d" % kind)
        body, crc = src.read(size), src.read(4)
        if len(body) != size or len(crc) != 4:
            raise ValueError("truncated payload or CRC")
        if struct.pack("<I", zlib.crc32(header + body)) != crc:
            raise ValueError("CRC32 mismatch")
        if seq != expected:
            raise ValueError("sequence gap: expected %d, got %d" % (expected, seq))
        yield kind, seq, ms, body
        previous, closed = ms, kind == 255
        expected += 1


def point_ok(point):
    return abs(point[0]) <= 850000000 and abs(point[1]) <= 1800000000


def offset(a, b):
    """North/east displacement in metres, as in Nav_Offset."""
    scale = math.radians(1e-7) * 6371000
    dlon = (b[1] - a[1] + 1800000000) % 3600000000 - 1800000000
    return (b[0] - a[0]) * scale, dlon * scale * math.cos(math.radians(a[0] * 1e-7))


def angle(delta):
    return (delta + 180) % 360 - 180


class Metrics:
    """Only BBX has the target, active segment, arc bit and settings."""
    def __init__(self):
        self.prev_track = self.last_ms = self.turn = None
        self.track = {}  # per segment: peak, absolute error integral, valid ms
        self.candidates = self.valid = self.squared = self.peak = self.speed = 0
        self.turns = {}
        self.target = self.drop = self.still = None
        self.departed = False
        self.arrival = dict(first_entry=None, drop_command=None, observed_stop=None,
                            overshoot_m=None, drop_drift_m=None, gnss_error_m=None)

    def measure_turn(self, row, point, fix_ms):
        """Non-overlapping sustained turns. Check GPS chord against integrated
        speed, heading change against gyro, and direction against GPS course."""
        yaw, speed = row["yaw_rate_dps"], row["speed_mps"]
        course, head = row["gps_course_deg"], row["imu_heading_deg"]
        if not (yaw is not None and 5 <= abs(yaw) <= 90 and speed >= .7
                and course is not None and 0 <= course < 360 and row["gps_date"]):
            self.turn = None
            return
        key = ("right" if yaw > 0 else "left") + "_" + CODES["load"][row["load"]]
        epoch = row["gps_date"], row["gps_utc_ms"]
        t = self.turn
        if not t or t["key"] != key or abs(yaw / t["yaw"] - 1) > .3 or abs(speed / t["speed"] - 1) > .3:
            self.turn = dict(key=key, yaw=yaw, speed=speed, start=fix_ms, point=point,
                             head=head, course=course, epoch=epoch, fixes=1)
            return
        if epoch == t["epoch"]:
            return
        duration = (fix_ms - t["start"]) / 1000
        if epoch < t["epoch"] or duration > 20:
            self.turn = None
            return
        t["epoch"], t["fixes"] = epoch, t["fixes"] + 1
        change = angle(head - t["head"])
        if t["fixes"] < 4 or duration < 1 or abs(change) < 45:
            return
        self.turn = None
        if (abs(change) > 150 or abs(yaw * duration - change) > .25 * abs(change)
                or abs(angle(course - t["course"] - change)) > 15):
            return
        chord = math.hypot(*offset(t["point"], point))
        radius = chord / (2 * math.sin(math.radians(abs(change)) / 2))
        if chord >= 2 and .7 <= radius * math.radians(abs(change)) / (duration * speed) <= 1.3:
            group = self.turns.setdefault(key, [0, 0])
            group[0] += radius
            group[1] += 1

    def observe_arrival(self, r, settings, here, target, start, fix_ms):
        # Limit the window to the first destination. On return mission.target
        # becomes Home. The stored distance_m can already be stale in DROP.
        state, arc = r["mission_state"], r["flags"] & 4
        if self.target is None and state in (1, 2, 3, 6):
            self.target = target
        if self.target is None or self.departed:
            return
        if target != self.target or state not in (1, 2, 3, 4, 5, 6, 8, 9, 10):
            self.departed = True
            return
        n, e = offset(target, here)
        dist = math.hypot(n, e)
        obs = dict(mono_ms=r["mono_ms"], distance_m=dist, hdop=r["hdop"])
        a = self.arrival
        if state != 1 and dist <= settings["arrival_radius_m"] and a["first_entry"] is None:
            a["first_entry"] = obs
        if (state == 3 and not r["drop_phase"] and not a["drop_command"]
                and r["hopper_us"] == int(settings["hopper_open_us"])):
            self.drop = here, fix_ms
            a["drop_command"] = obs
        if state in (3, 4) and self.drop and fix_ms > self.drop[1]:
            drift = math.hypot(*offset(self.drop[0], here))
            a["drop_drift_m"] = max(a["drop_drift_m"] or 0, drift)
        if a["first_entry"] and r["speed_mps"] <= .1:
            if self.still is None:
                self.still = fix_ms
            if fix_ms - self.still >= 1000 and not a["observed_stop"]:
                a["observed_stop"] = obs
        else:
            self.still = None
        # An arc does not have a known final tangent in the trace.
        if not arc and state != 1 and point_ok(start):
            dn, de = offset(start, target)
            length = math.hypot(dn, de)
            if 1 <= length <= settings["max_mission_distance_m"] + 1:
                projection = (n * dn + e * de) / length
                if a["first_entry"] or projection > 0:
                    a["overshoot_m"] = max(a["overshoot_m"] or 0, projection)

    def add(self, r, settings):
        ms, state = r["mono_ms"], r["mission_state"]
        dt = ms - self.last_ms if self.last_ms is not None else 0
        if not 0 < dt <= 500:
            self.prev_track = self.turn = self.still = None
        self.last_ms = ms
        here = r["latitude_e7"], r["longitude_e7"]
        target = r["target_lat_e7"], r["target_lon_e7"]
        start = r["leg_start_lat_e7"], r["leg_start_lon_e7"]
        speed, hdop, head = r["speed_mps"], r["hdop"], r["imu_heading_deg"]
        gps = (r["gps_ok"] == 1 and point_ok(here) and hdop is not None
               and 0 < hdop <= settings["max_hdop"] and r["satellites"] >= settings["min_satellites"]
               and max(r["gps_age_ms"], r["gps_fix_age_ms"]) <= settings["gps_max_age_ms"]
               and speed is not None and 0 <= speed <= settings["max_speed_mps"])
        imu = (r["orientation_ok"] == 1 and head is not None and 0 <= head < 360
               and r["imu_age_ms"] <= settings["imu_max_age_ms"])
        fix_ms = ms - r["gps_fix_age_ms"]
        if gps and imu and r["load"] in (0, 1, 2):
            self.measure_turn(r, here, fix_ms)
        else:
            self.turn = None
        active = r["flags"] & 1 and point_ok(target)
        if active and gps:
            self.observe_arrival(r, settings, here, target, start, fix_ms)
        else:
            self.still = None
        previous, self.prev_track = self.prev_track, None
        if not active or state not in (1, 2, 6) or r["mission_motor"] is None or r["mission_motor"] <= 0:
            return
        segment = "turn" if r["flags"] & 4 else "approach" if state == 1 else "straight"
        self.candidates += segment == "straight"
        if not gps or r["failsafe_flags"] or not point_ok(start):
            return
        if r["cross_track_m"] is not None:
            key, error = (segment, state, target, start), abs(r["cross_track_m"])
            group = self.track.setdefault(segment, [0, 0, 0])
            group[0] = max(group[0], error)
            if previous and previous[0] == key:
                group[1] += (previous[1] + error) * .5 * dt
                group[2] += dt
            self.prev_track = key, error
        desired = r["desired_deg"]
        if (segment == "straight" and imu and speed >= settings["min_gps_speed_mps"]
                and desired is not None and 0 <= desired < 360):
            error = angle(desired - head)
            self.squared += error * error
            self.peak = max(self.peak, abs(error))
            self.speed += speed
            self.valid += 1

    def summary(self):
        track = {key: None for key in ("straight", "approach", "turn", "avoidance")}
        for key, (peak, integral, ms) in self.track.items():
            track[key] = dict(max_abs_m=peak, mean_abs_m=integral / ms if ms else None, valid_ms=ms)
        turns = {k: dict(mean_m=total / n, windows=n) for k, (total, n) in self.turns.items()}
        n = self.valid
        heading = dict(valid_samples=n, valid_fraction=n / self.candidates if self.candidates else None,
                       rms_deg=math.sqrt(self.squared / n) if n else None,
                       peak_deg=self.peak if n else None, mean_speed_mps=self.speed / n if n else None)
        return dict(cross_track=track, straight_heading=heading, turn_radius=turns or None,
                    first_target=self.arrival if self.target is not None else None)


def write_json(path, obj):
    with path.open("x", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, allow_nan=False)
        f.write("\n")


def decode_trace(body):
    row = dict(zip(TRACE_FIELDS, TRACE.unpack_from(body)))
    if len(body) > TRACE.size:
        row.update(zip(EXTRA_FIELDS, EXTRA.unpack_from(body, TRACE.size)))
    return {k: v if math.isfinite(v) else None for k, v in row.items()}


def export(src, out, telemetry, events):
    marker = src.read(4)
    src.seek(0)
    legacy = marker == b"OBR1"
    fmt = marker.decode("ascii") if marker in (b"OBR1", b"BBX1") else None
    columns = ["block_seq", "mono_ms"] + TRACE_FIELDS + ([] if legacy else EXTRA_FIELDS)
    writer = csv.DictWriter(telemetry, fieldnames=columns)
    writer.writeheader()
    meta = dict(format=fmt, codes=CODES, settings=None, event_time_unit="ms",
                block_types={1: "trace"} if legacy else
                {1: "open", 2: "trace", 3: "event", 4: "controller_batch",
                 5: "state", 6: "diagnostics", 255: "end"},
                telemetry_units={k: UNITS.get(k.split("_")[-1], "code/count") for k in columns},
                notes=["Arrays are indexed from 0. Object keys in codes are bit masks.",
                       "Empty CSV fields and JSON null denote unavailable data.",
                       "PWM outputs are electrical commands, not measured servo position.",
                       "OBR1 contains segments only. An intact segment cannot prove a complete trip.",
                       "Metrics use only verified BBX1 traces. GNSS accuracy is unavailable. HDOP is a ratio.",
                       "Track means use trapezoids over adjacent samples <=500 ms apart.",
                       "Turns in cross_track denote planned arcs. Separate avoidance flags are unavailable.",
                       "Heading uses corrected IMU at or above min_gps_speed_mps.",
                       "Radius uses steady turns with GPS/gyro agreement.",
                       "Rates are file bytes over observed duration. Peak bins start at the first block.",
                       "Arrival uses the first target only. Stop requires >=1 s at <=0.1 m/s."])
    metrics, counts, sizes = Metrics(), {}, {}
    start = end = error = settings = last_trace = None
    step_ms = baseline = recorded_steps = 0
    bin_id, bin_bytes, peak_bytes = 0, 0, 0
    valid_bytes = accepted = traces = event_count = 0
    events.write("[")
    try:
        if not fmt:
            raise ValueError("empty file or unknown signature")
        for kind, seq, ms, body in blocks(src, legacy):
            event = None
            if legacy or kind == 2:
                row = decode_trace(body)
                if last_trace is not None and row["trace_seq"] != (last_trace % 0xffffffff) + 1:
                    raise ValueError("trace sequence gap after %d" % last_trace)
                last_trace = row["trace_seq"]
                row.update(block_seq=seq, mono_ms=ms)
                if not legacy:
                    metrics.add(row, settings)
                writer.writerow(row)
                traces += 1
            elif kind == 1:
                meta.update(parse_open(body))
                settings = meta["settings"]
                step_ms, baseline = ms, kind
            elif kind == 3:
                event = dict(event_mask=struct.unpack_from("<I", body)[0],
                             old=event_state(body[4:12]), new=event_state(body[12:]))
            elif kind == 4:
                if meta["level"] == 1:
                    raise ValueError("unexpected controller batch in brief log")
                step_ms, recorded_steps = check_steps(body, ms, step_ms, baseline, recorded_steps)
                baseline = 0
            elif kind == 5:
                new_settings = parse_settings(body)
                step_ms, baseline = ms, kind
                if new_settings != settings:
                    settings = new_settings
                    event = dict(settings=settings)
            elif kind == 6:
                # All counters except current queue occupancy are cumulative.
                names = ("controller_steps", "max_control_gap_ms", "queue_bytes",
                         "peak_queue_bytes", "dropped", "written_since_boot")
                event = dict(diagnostics=dict(zip(names, struct.unpack("<6I", body))))
            elif kind == 255:
                reason, steps, total, dropped, peak = struct.unpack("<5I", body)
                if not 1 <= reason <= 6:
                    raise ValueError("unknown END reason")
                if total != traces:
                    raise ValueError("END trace count mismatch")
                # Brief records include the total calls in END but no deltas.
                if meta["level"] != 1 and (baseline or not recorded_steps or steps != recorded_steps):
                    raise ValueError("missing controller inputs or END step count mismatch")
                meta["end"] = dict(end_reason=reason, controller_steps=steps, traces=total,
                                   dropped=dropped, peak_queue_bytes=peak)
                if dropped:
                    error = "END reports %d lost records" % dropped
            if event is not None:
                event.update(block_seq=seq, mono_ms=ms, block_type=kind)
                events.write(",\n" if event_count else "\n")
                json.dump(event, events, allow_nan=False)
                event_count += 1
            start = ms if start is None else start
            end = ms
            second = (ms - start) // 1000
            if second != bin_id:
                bin_id, bin_bytes = second, 0
            size = src.tell() - valid_bytes
            bin_bytes += size
            peak_bytes = max(peak_bytes, bin_bytes)
            counts[kind] = counts.get(kind, 0) + 1
            sizes[kind] = sizes.get(kind, 0) + size
            valid_bytes, accepted = src.tell(), seq
    except ValueError as exc:
        error = str(exc)
    events.write("\n]\n")
    status = "incomplete" if error else "intact_segment" if legacy else "complete"
    # This is structural eligibility. Only the C runner can validate every
    # controller field and report whether the outputs match.
    inputs = ("incomplete" if error else "legacy" if legacy else
              "brief" if meta["level"] == 1 else "available")
    meta["controller_inputs"] = inputs
    meta["unavailable"] = ["raw_sonar", "depth", "lidar_scans", "servo_feedback",
                           "c3_build", "s3_build", "inter_device_clock_offsets"]
    report = dict(format=fmt, status=status, valid_bytes=valid_bytes, valid_blocks=accepted,
                  error=error, error_offset=valid_bytes if error else None, traces=traces,
                  controller_inputs=inputs,
                  recorded_steps=None if legacy else recorded_steps,
                  block_counts=counts, bytes_by_type=sizes, start_ms=start, end_ms=end,
                  metrics=metrics.summary() if not legacy and traces else None)
    if start is not None and end > start:
        seconds = (end - start) / 1000
        report["duration_s"] = seconds
        report["mean_bytes_per_s"] = valid_bytes / seconds
        report["peak_bytes_in_1s_bin"] = peak_bytes
        report["mean_traces_per_s"] = traces / seconds
        report["mean_bytes_per_s_by_type"] = {k: v / seconds for k, v in sizes.items()}
    if error and valid_bytes:
        # Bounded second pass. Never truncate, rename or write to the source file.
        report["recovered"] = "recovered.OBP" if legacy else "recovered.BBX"
        src.seek(0)
        left = valid_bytes
        with (out / report["recovered"]).open("xb") as recovered:
            while left:
                chunk = src.read(min(left, 65536))
                if not chunk:
                    raise OSError("source changed during recovery")
                recovered.write(chunk)
                left -= len(chunk)
    meta.update(status=status, error=error)
    write_json(out / "metadata.json", meta)
    write_json(out / "report.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("--out", type=Path, required=True, help="new or empty export directory")
    args = parser.parse_args()
    try:
        out = args.out
        out.mkdir(parents=True, exist_ok=True)
        if any(out.iterdir()):
            parser.error("--out must be a new or empty directory")
        with args.file.open("rb") as src, \
                (out / "telemetry.csv").open("x", newline="", encoding="utf-8") as telemetry, \
                (out / "events.json").open("x", encoding="utf-8") as events:
            report = export(src, out, telemetry, events)
    except OSError as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(report["error"] is not None)


if __name__ == "__main__":
    sys.exit(main())
