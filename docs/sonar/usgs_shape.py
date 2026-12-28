"""Window sensitivity of a Higuchi-style shape index, on the same KP2 logs.

This is a numerical sensitivity check, not a reconstruction of Runferry.
See https://pmc.ncbi.nlm.nih.gov/articles/PMC9223273/ for the estimator.
"""
import argparse
from collections import Counter
from math import log
from pathlib import Path
from statistics import median

from usgs_echo import measure, pct, traces


def higuchi(samples, limit):
    """Slope of log(mean length) against log(1/k), all starting offsets."""
    n = len(samples)
    if limit < 2 or n < 2 * limit:
        raise ValueError("Not enough scales or samples")
    sx = sy = sxx = sxy = 0.0
    for k in range(1, limit + 1):
        length = 0.0
        for m in range(k):
            steps = (n - 1 - m) // k
            variation = sum(abs(samples[j] - samples[j - k])
                            for j in range(m + k, n, k))
            length += (n - 1) * variation / (steps * k * k)
        if length == 0:
            return None
        x, y = -log(k), log(length / k)
        sx += x
        sy += y
        sxx += x * x
        sxy += x * y
    return (limit * sxy - sx * sy) / (limit * sxx - sx * sx)


def report(path):
    series = []
    for _, dist, trace in traces(path.read_bytes(), Counter()):
        row = measure(trace, dist)
        if row is None:
            continue
        p = row[0]
        indices = tuple(higuchi(trace[p - r:p + r + 1], k)
                        for r, k in ((16, 4), (32, 4), (32, 8)))
        if None not in indices:
            series.append(indices)
    print(path.name, "paired profiles:", len(series))
    if not series:
        return
    for mode, col in zip(("33/4", "65/4", "65/8"), zip(*series)):
        print(mode, "P10/50/90:", [round(pct(col, q), 3) for q in (.1, .5, .9)])
    for left, right in ((0, 1), (1, 2)):
        print("Columns", left + 1, right + 1, "median absolute change:",
              round(median(abs(v[left] - v[right]) for v in series), 3))
        for cut in (1.3, 1.5):
            crossed = sum((v[left] >= cut) != (v[right] >= cut) for v in series)
            print("Crossed %.1f: %.1f%%" % (cut, 100 * crossed / len(series)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    for filename in parser.parse_args().logs:
        report(filename)
