#!/usr/bin/env python3
"""CarpSpot v0.1. Offline ranking of surveyed patches. Python 3.7+, no dependencies.

Input is a sector with preprocessed observations, not raw Kogger packets.
See docs/CARPSPOT_MODEL.md for units, preprocessing and limits of inference.
"""
import argparse
import json
from math import cos, exp, hypot, isfinite, radians
from pathlib import Path

WEIGHTS = {"relief": 30, "bottom": 20, "vegetation": 20, "depth": 20, "climate": 10}


def clip(x, lo=0.0, hi=1.0):
    return min(hi, max(lo, x))


def read(obj, key, lo=0.0, hi=1.0):
    x = obj[key]
    if type(x) not in (int, float) or not isfinite(x) or not lo <= x <= hi:
        raise ValueError("{} must be in [{}, {}]".format(key, lo, hi))
    return x


def freshness(source, hours):
    if source is None:
        return 0.0
    return read(source, "quality") * clip(1 - read(source, "age_h", 0, 1e6) / hours)


def season(day):
    # Broad relative depth targets for temperate Northern Hemisphere waters.
    anchors = [(1, .68), (45, .68), (120, .25), (205, .46),
               (295, .60), (350, .68), (366, .68)]
    for (a, x), (b, y) in zip(anchors, anchors[1:]):
        if day <= b:
            return x + (y - x) * (day - a) / (b - a)


def context(survey):
    radius = read(survey, "radius_m", 1, 50)
    noise = read(survey, "noise_m", 0, 10)
    p10 = read(survey, "depth_p10_m", 0, 100)
    spread = read(survey, "depth_p90_m", p10, 100) - p10
    q_ref = read(survey, "reference_q") * clip((spread - 2 * noise) / .6)
    target = season(read(survey, "day", 1, 366))
    sun = clip(read(survey, "solar_deg", -90, 90) / 35)
    water, weather = survey.get("water"), survey.get("weather")
    qt, qw = freshness(water, 6), freshness(weather, 6)
    temperature = read(water, "c", 0, 45) if water else None
    sensitivity = wind = air_contrast = 0.0
    flow = None
    if qt:
        cloud = .5
        if weather and weather.get("cloud") is not None:
            cloud += qw * (read(weather, "cloud") - .5)
        cold = clip((14 - temperature) / 8)
        heat = clip((temperature - 24) / 6)
        warming = clip((20 - temperature) / 8)
        target += qt * (cold * (.68 - target) + .08 * sun * (1 - cloud) * (heat - warming))
        sensitivity = clip((22 - temperature) / 6, -1, 1)
        if qw and weather.get("wind") is not None:
            w = weather["wind"]
            flow = (read(w, "from_deg", 0, 360) + 180) % 360
            wind = clip(read(w, "speed_ms", 0, 100) / 5) * read(w, "persistence")
            air_contrast = clip((read(w, "air_c", -60, 60) - temperature) / 4, -1, 1)
    return dict(radius=radius, noise=noise, p10=p10, spread=spread,
                target=target, q_depth=q_ref * (.7 + .3 * qt),
                qt=qt, qw=qw, sensitivity=sensitivity, flow=flow, wind=wind,
                air_contrast=air_contrast)


def microclimate(p, ctx):
    """Use a measured contrast first, then a smaller weather proxy for the gap."""
    local = p.get("thermal")
    ql = freshness(local, 3)
    measured = 0.0
    if ql:
        dt = read(local, "delta_c", -45, 45)
        error = read(local, "error_c", 0, 45)
        measured = (1 if dt > 0 else -1) * clip((abs(dt) - error) / 1.25)
    bank = p.get("bank")
    proxy = qp = 0.0
    if ctx["flow"] is not None and bank is not None:
        angle = radians(ctx["flow"] - read(bank, "toward_deg", 0, 360))
        exposure = (max(0, cos(angle)) * exp(-read(bank, "distance_m", 0, 1e5) / 20)
                    * clip(read(bank, "fetch_m", 0, 1e5) / 80))
        proxy = ctx["air_contrast"]
        qp = (1 - ql) * .6 * ctx["qw"] * read(bank, "quality") * ctx["wind"] * exposure
    q = ql + qp
    signal = ctx["sensitivity"] * (ql * measured + qp * proxy)
    return (.5 + .5 * signal / q if q else .5, ctx["qt"] * q)


def score(p, ctx):
    z = read(p, "depth_m", .01, 100)
    lo = read(p, "ring_p10_m", 0, 100)
    hi = read(p, "ring_p90_m", lo, 100)
    r, noise = ctx["radius"], ctx["noise"]
    q = min(read(p, "coverage"), read(p, "depth_q"))
    flags = []
    access = p["access"]
    if access not in ("clear", "unknown", "blocked"):
        raise ValueError("access must be clear, unknown or blocked")
    if access != "clear":
        flags.append(access)
    error = read(p, "error_m", 0, 1e5)
    if q < .6 or error > r:
        flags.append("rescan")

    # One signal for edges, ledges, holes and humps. Do not count synonyms twice.
    change = max(z - lo, hi - z)
    flat = 1 - clip((read(p, "span_m", 0, 100) - noise - .05 * r) / (.18 * r))
    relief = clip((change - noise) / max(.4, .16 * r)) * (.35 + .65 * flat)
    channels = {"relief": (relief, q), "bottom": (.5, 0), "vegetation": (.5, 0)}

    b = p.get("bottom")
    if b is not None:
        center = read(b, "center")
        low = read(b, "p10")
        high = read(b, "p90", low)
        contrast = max(center - low, high - center)
        channels["bottom"] = clip((contrast - .1) / .5), q * read(b, "quality")

    v = p.get("vegetation")
    if v is not None:
        core = read(v, "core")
        qv = read(v, "quality")
        channels["vegetation"] = (1 - core) * clip(read(v, "ring") / .5), q * qv
        if core >= .6 and qv >= .6:
            flags.append("check_rig")

    x = (z - ctx["p10"]) / ctx["spread"] if ctx["q_depth"] else .5
    depth = exp(-.5 * ((x - ctx["target"]) / .32) ** 2)
    channels["depth"] = depth, q * ctx["q_depth"]
    channels["climate"] = microclimate(p, ctx)

    evidence = {k: w * channels[k][1] for k, w in WEIGHTS.items()}
    # Physical features earn points only with supporting observations.
    # Climate can help or hurt. Missing climate has a neutral contribution of 5.
    terms = {k: e * channels[k][0] for k, e in evidence.items()}
    support = sum(evidence.values())
    low = sum(terms.values())
    terms["climate"] += (WEIGHTS["climate"] - evidence["climate"]) / 2
    return dict(id=p["id"], x_m=read(p, "x_m", -1e5, 1e5), y_m=read(p, "y_m", -1e5, 1e5),
                depth_m=z, score=sum(terms.values()), support=support, low=low, high=low+(100-support),
                terms=terms, evidence=evidence, thermal_age_h=(p.get("thermal") or {}).get("age_h"),
                flags=flags)


def rank(survey):
    ctx = context(survey)
    rows = [score(p, ctx) for p in survey["points"]]
    if not rows or any(not isinstance(p["id"], str) or not p["id"] for p in rows):
        raise ValueError("provide points with non-empty string ids")
    if len(set(p["id"] for p in rows)) != len(rows):
        raise ValueError("duplicate point id")
    rows.sort(key=lambda p: (-p["score"], -p["support"], p["id"]))
    selected = []
    for p in rows:
        if p["flags"]:
            continue
        if any(hypot(p["x_m"]-b["x_m"], p["y_m"]-b["y_m"]) < 2*ctx["radius"]
               for b in selected):
            p["flags"].append("near_duplicate")
        else:
            selected.append(p)
    # Vary missing evidence at fixed context. Also perturb the group weights by +/-25%.
    leader = selected[0] if selected else None
    rivals = [p["id"] for p in selected[1:] if p["high"] >= leader["low"]]
    sensitive = []
    for p in selected[1:]:
        swing = sum(abs(leader["terms"][k] - p["terms"][k]) for k in WEIGHTS)
        if leader["score"] - p["score"] <= .25 * swing:
            sensitive.append(p["id"])
    ages = {k: (survey.get(k) or {}).get("age_h") for k in ("weather", "water")}
    return dict(version="0.1", target=ctx["target"], age_h=ages, order=[p["id"] for p in selected],
                overlap=rivals, weight_sensitive=sensitive, rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sector", type=Path)
    args = parser.parse_args()
    try:
        data = json.loads(args.sector.read_text(encoding="utf-8"))
        print(json.dumps(rank(data), ensure_ascii=False, indent=2, allow_nan=False))
    except (ValueError, KeyError, TypeError, AttributeError, OSError, OverflowError) as exc:
        parser.error(str(exc))
