"""Parsing and statistics helpers for BPS logs."""

from __future__ import annotations

import math
import re
import statistics
from dataclasses import dataclass
from datetime import datetime, timezone




EARTH_R = 6_371_008.8  # m, mean radius


@dataclass
class Pps:
    tai: float
    diff_ns: float
    gap_ms: int


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = p2 - p1
    dl = math.radians(lon2 - lon1)
    h = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(min(1.0, h)))


def nmea_deg(raw: str, hemi: str) -> float:
    val = float(raw)
    deg = int(val // 100)
    minutes = val - deg * 100
    sign = 1.0 if hemi in ("N", "E") else -1.0
    return sign * (deg + minutes / 60.0)


def rmc_utc(tod: str, date: str) -> float:
    hh = int(tod[0:2])
    mm = int(tod[2:4])
    ss = float(tod[4:])
    dd = int(date[0:2])
    mo = int(date[2:4])
    yy = 2000 + int(date[4:6])
    base = datetime(yy, mo, dd, hh, mm, int(ss), tzinfo=timezone.utc)
    return base.timestamp() + (ss % 1.0)


def parse_pps(path: Path) -> list[Pps]:
    rx = re.compile(
        r"ext-int_ns=(-?\d+), tai=(\d+)\.(\d+), gap_ms=(\d+)"
    )
    ps_rx = re.compile(r"\bps=(-?\d+)")
    out: list[Pps] = []
    with path.open(errors="replace") as fh:
        for line in fh:
            if not line.startswith("+PPSDIFF"):
                continue
            m = rx.search(line)
            if not m:
                continue
            ns = int(m.group(3).ljust(9, "0")[:9])
            pm = ps_rx.search(line)
            diff_ns = int(pm.group(1)) / 1000.0 if pm else float(int(m.group(1)))
            out.append(Pps(int(m.group(2)) + ns / 1e9, diff_ns, int(m.group(4))))
    return out


def fit_line(samples: list[tuple[float, float]]) -> dict:
    """Ordinary least squares. y = intercept + slope * (t - t0)."""
    n = len(samples)
    t0 = samples[0][0]
    xs = [t - t0 for t, _ in samples]
    ys = [y for _, y in samples]
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    slope = sxy / sxx
    intercept = my - slope * mx
    sse = sum((y - (intercept + slope * x)) ** 2 for x, y in zip(xs, ys))
    sigma = math.sqrt(sse / (n - 2))
    return {
        "t0": t0,
        "n": n,
        "slope": slope,
        "intercept": intercept,
        "sigma": sigma,
        "se_slope": sigma / math.sqrt(sxx),
        "t_mid": t0 + mx,
        "y_mid": my,
    }


def y_at(fit: dict, t: float) -> float:
    return fit["intercept"] + fit["slope"] * (t - fit["t0"])


def edge_stats(samples: list[Pps]) -> dict:
    dts = [samples[i].tai - samples[i - 1].tai for i in range(1, len(samples))]
    bad = sum(1 for dt in dts if abs(dt - 1.0) > 0.01)
    return {
        "n": len(samples),
        "dur_s": samples[-1].tai - samples[0].tai,
        "dt_med": statistics.median(dts) if dts else float("nan"),
        "dt_min": min(dts) if dts else float("nan"),
        "dt_max": max(dts) if dts else float("nan"),
        "dt_bad": bad,
    }


def oadev_ppb(ys: list[float], tau: int) -> float | None:
    """Overlapping Allan deviation of a 1 Hz phase series, in ppb."""
    n = len(ys)
    if n < 2 * tau + 2:
        return None
    acc = 0.0
    count = 0
    for i in range(n - 2 * tau):
        v = (ys[i + 2 * tau] - 2 * ys[i + tau] + ys[i]) / 1e9
        acc += v * v
        count += 1
    return math.sqrt(acc / (2 * count)) / tau * 1e9


def percentile(xs: list[float], p: float) -> float:
    if not xs:
        return float("nan")
    s = sorted(xs)
    k = min(len(s) - 1, max(0, int(round(p * (len(s) - 1)))))
    return s[k]


def decimate(samples: list[tuple[float, float]], dt: float) -> list[tuple[float, float]]:
    if not samples:
        return []
    t0 = samples[0][0]
    bins: dict[int, list[tuple[float, float]]] = {}
    order: list[int] = []
    for t, y in samples:
        k = int((t - t0) // dt)
        if k not in bins:
            bins[k] = []
            order.append(k)
        bins[k].append((t, y))
    out = []
    for k in order:
        chunk = bins[k]
        tm = sum(t for t, _ in chunk) / len(chunk)
        ys = sorted(y for _, y in chunk)
        out.append((tm, ys[len(ys) // 2]))
    return out


def quiet_stretch(pps: list[Pps]) -> list[tuple[float, float]]:
    """Longest run with no 50 µs step, as (tai, diff) pairs."""
    if len(pps) < 3:
        return [(p.tai, float(p.diff_ns)) for p in pps]
    cuts = [0]
    for i in range(1, len(pps)):
        if abs(pps[i].diff_ns - pps[i - 1].diff_ns) > 50_000:
            cuts.append(i)
    cuts.append(len(pps))
    best: list[Pps] = []
    for a, b in zip(cuts, cuts[1:]):
        # skip the settling tail after a step, and after the first lock
        start = a + 30
        chunk = pps[start:b]
        if len(chunk) > len(best):
            best = chunk
    if len(best) < 10:
        best = pps
    return [(p.tai, float(p.diff_ns)) for p in best]
