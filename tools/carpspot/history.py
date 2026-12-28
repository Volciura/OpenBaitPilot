#!/usr/bin/env python3
"""Experimental CarpSpot history adjustment for one Android lake/place. Python 3.7+."""
import argparse
import csv
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
from math import exp, isfinite
from pathlib import Path

CONFIRMED = {"carp", "other", "lost", "miss", "blank"}
EXCLUDED = {"active", "later", "feed"}
COLUMNS = {"lake", "place_id", "entry_id", "session_id", "rod", "start_utc_ms",
           "end_utc_ms", "outcome", "telemetry_json"}
LIMITS = ((0, 0.), (1, .10), (3, .25), (5, .40), (10, .60))


@dataclass(frozen=True)
class Calibration:
    # Engineering defaults, not fitted to catches. See docs/CARPSPOT_HISTORY.md.
    half_life_days: float = 180.
    sigma_c: float = 4.
    missing_temperature: float = .6
    hours_per_trip: float = 8.
    trip_limit_h: float = 24.
    reference_per_100h: float = 10.
    prior_h: float = 12.

    def __post_init__(self):
        if not all(isfinite(x) and x > 0 for x in asdict(self).values()):
            raise ValueError("calibration values must be finite and positive")
        if self.missing_temperature > 1 or self.trip_limit_h < self.hours_per_trip:
            raise ValueError("invalid temperature weight or trip limit")


def ceiling(trips):
    for (n, low), (m, high) in zip(LIMITS, LIMITS[1:]):
        if trips <= m:
            return low + (high - low) * (trips - n) / (m - n)
    return LIMITS[-1][1]


def forecast_ms(iso):
    date = datetime.fromisoformat(iso[:-1] + "+00:00" if iso.endswith("Z") else iso)
    if date.tzinfo is None:
        raise ValueError("forecast requires Z or an explicit UTC offset")
    delta = date - datetime(1970, 1, 1, tzinfo=timezone.utc)
    return (delta.days * 86400 + delta.seconds) * 1000 + delta.microseconds // 1000


def intervals(stream, lake, place_id, at_ms):
    """Read one export. Only confirmed, nonempty intervals strictly before the forecast."""
    rows = csv.DictReader(stream, strict=True)
    if not COLUMNS.issubset(rows.fieldnames or ()) or len(set(rows.fieldnames)) != len(rows.fieldnames):
        raise ValueError("expected an Android fishing journal CSV with unique columns")
    seen = {}
    for row in rows:
        try:
            if None in row or None in row.values():
                raise ValueError("incomplete or misaligned CSV record")
            if int(row["lake"]) != lake or int(row["place_id"]) != place_id:
                continue
            outcome = row["outcome"]
            if outcome in EXCLUDED:
                continue
            if outcome not in CONFIRMED:
                raise ValueError("unknown outcome")
            start, end = int(row["start_utc_ms"]), int(row["end_utc_ms"])
            if end >= at_ms or start == end:
                continue
            session, rod, entry = (int(row[k]) for k in ("session_id", "rod", "entry_id"))
            if start <= 0 or end < start or min(session, rod, entry) <= 0:
                raise ValueError("invalid interval or identifier")
            if entry in seen:
                if seen[entry] != row:
                    raise ValueError("conflicting entry_id {}".format(entry))
                continue
            seen[entry] = row
            telemetry = json.loads(row["telemetry_json"] or "{}")
            if not isinstance(telemetry, dict):
                raise ValueError("expected a telemetry object")
            temp, measured = telemetry.get("waterC"), telemetry.get("waterCAtMs")
            if (type(temp) not in (int, float) or not 0 <= temp <= 45 or
                    (measured is not None and (type(measured) != int or measured >= at_ms
                                               or abs(measured - start) > 5000))):
                temp = None
            yield session, rod, start, end, outcome, temp
        except ValueError as exc:
            raise ValueError("CSV line {}: {}".format(rows.line_num, exc)) from exc


def adjust(stream, lake, place_id, score, at_ms, water_c=None, calibration=Calibration()):
    """Blend a single eligible patch score with evidence from one stable place ID."""
    if type(lake) != int or not 0 <= lake <= 9 or type(place_id) != int or place_id <= 0:
        raise ValueError("lake must be 0..9 and place_id must be positive")
    if type(at_ms) != int or at_ms <= 0 or type(score) not in (int, float) or not 0 <= score <= 100:
        raise ValueError("expected a positive forecast time and a model score in [0,100]")
    if water_c is not None and (type(water_c) not in (int, float) or not 0 <= water_c <= 45):
        raise ValueError("water_c must be in [0,45]")
    c = calibration
    trips, last_end = {}, {}
    counts = dict.fromkeys(sorted(CONFIRMED), 0)
    missing = 0
    for session, rod, start, end, outcome, temp in sorted(intervals(stream, lake, place_id, at_ms)):
        if start < last_end.get((session, rod), 0):
            raise ValueError("overlapping intervals for session {}, rod {}".format(session, rod))
        last_end[session, rod] = end
        hours = (end - start) / 3600000
        q = 2 ** (-(at_ms - end) / 86400000 / c.half_life_days)
        if temp is None:
            missing += 1
        if water_c is not None:
            q *= (c.missing_temperature if temp is None else
                  exp(-.5 * ((temp - water_c) / c.sigma_c) ** 2))
        counts[outcome] += 1
        trip = trips.setdefault(session, {"hours": 0., "weighted_h": 0., "carp": 0.})
        trip["hours"] += hours
        trip["weighted_h"] += q * hours
        trip["carp"] += q * (outcome == "carp")

    total = effective = carp = equivalent = 0.
    for trip in trips.values():
        hours = trip["hours"]
        total += hours
        # A long session cannot stand in for repeated visits. Cap numerator and
        # denominator together to preserve the within-trip catch rate.
        scale = min(1., c.trip_limit_h / hours)
        effective += scale * trip["weighted_h"]
        carp += scale * trip["carp"]
        equivalent += trip["weighted_h"] / max(c.hours_per_trip, hours)

    weight = ceiling(min(equivalent, len(trips)))
    r = c.reference_per_100h / 100
    prior = r * c.prior_h
    # Compare like-for-like counts. Reference catches leave any model score unchanged.
    expected = r * effective
    signal = (carp - expected) / (carp + expected + prior)
    history = score + signal * (100 - score if signal > 0 else score)
    final = score + weight * (history - score)
    bites = sum(counts.values()) - counts["blank"]
    return dict(version="history-0.1", lake=lake, place_id=place_id, forecast_utc_ms=at_ms,
                water_c=water_c, model_score=score, history_score=history, final_score=final,
                weight=weight, cap=ceiling(len(trips)), sessions=len(trips),
                equivalent_sessions=equivalent, rod_hours=total, effective_hours=effective,
                effective_carp=carp, reference_carp=expected, signal=signal,
                missing_temperature=missing, counts=counts, bites=bites,
                carp_per_100h=100 * counts["carp"] / total if total else None,
                bites_per_100h=100 * bites / total if total else None, calibration=asdict(c))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("journal", type=Path)
    parser.add_argument("--lake", type=int, required=True)
    parser.add_argument("--place-id", type=int, required=True)
    parser.add_argument("--score", type=float, required=True, help="original model score")
    parser.add_argument("--at", required=True, help="forecast time in ISO 8601 with UTC offset")
    parser.add_argument("--water-c", type=float)
    for name, value in asdict(Calibration()).items():
        parser.add_argument("--" + name.replace("_", "-"), type=float, default=value)
    args = parser.parse_args()
    try:
        c = Calibration(**{name: vars(args)[name] for name in asdict(Calibration())})
        with args.journal.open("r", encoding="utf-8-sig", newline="") as stream:
            result = adjust(stream, args.lake, args.place_id, args.score,
                            forecast_ms(args.at), args.water_c, c)
        print(json.dumps(result, indent=2, allow_nan=False))
    except (ValueError, OSError, csv.Error, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
