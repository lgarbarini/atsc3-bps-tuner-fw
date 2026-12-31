#!/usr/bin/env python3
"""Allan deviation and basic clock stability from BPS logs.

Reads +PPSDIFF lines from picocom captures or from a log_pair raw.log.
A constant frequency offset cancels in the Allan deviation; a phase step
does not, so the deviation is taken on the longest stretch with no step
bigger than 50 µs. The time-series plot keeps every sample.

    python3 analysis/plot_stability.py
    python3 analysis/plot_stability.py /path/to/bps.log analysis/out/pair-.../raw.log
"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

from bpslog import (
    Pps,
    decimate,
    edge_stats,
    fit_line,
    oadev_ppb,
    parse_pps,
    percentile,
    quiet_stretch,
    y_at,
)

HERE = Path(__file__).resolve().parent
LABELS = {
    "ch7-sm-1794792183": "1/5-step loop, 3.3 h",
    "ch7-sm-1794811922": "PI loop tau 25 s",
    "ch7-sm-1794804817": "Free-run TCXO",
}
PALETTE = ["#1f4e79", "#c45911", "#548235", "#5b2c6f", "#7b241c", "#1a5276"]
PPS_RX = re.compile(r"ext-int_ns=(-?\d+), tai=(\d+)\.(\d+), gap_ms=(\d+)")
PS_RX = re.compile(r"\bps=(-?\d+)")


def pps_from_text(text: str) -> Pps | None:
    # A capture opened mid-line can leave a tail that still matches the fields.
    if "+PPSDIFF" not in text:
        return None
    match = PPS_RX.search(text)
    if not match:
        return None
    frac = int(match.group(3).ljust(9, "0")[:9])
    pm = PS_RX.search(text)
    diff_ns = int(pm.group(1)) / 1000.0 if pm else float(int(match.group(1)))
    return Pps(int(match.group(2)) + frac / 1e9, diff_ns, int(match.group(4)))


# Before the first L1 lock the receiver's TAI counts up from zero.
TAI_VALID_S = 1e9


def load_pps(path: Path) -> list[Pps]:
    """Picocom BPS log, or a log_pair raw.log that contains +PPSDIFF lines.
    Samples taken before the receiver knew TAI are dropped."""
    return [p for p in _load_pps(path) if p.tai > TAI_VALID_S]


def _load_pps(path: Path) -> list[Pps]:
    sample = ""
    with path.open(errors="replace") as fh:
        for line in fh:
            if line.startswith("#") or not line.strip():
                continue
            sample = line
            break
    if sample[:1].isdigit() and "," in sample[:40]:
        out: list[Pps] = []
        with path.open(errors="replace") as fh:
            for line in fh:
                if line.startswith("#") or not line.strip():
                    continue
                parts = line.rstrip("\n").split(",", 2)
                if len(parts) < 3:
                    continue
                pps = pps_from_text(parts[2])
                if pps is not None:
                    out.append(pps)
        return out
    return parse_pps(path)


def series_name(path: Path) -> str:
    return LABELS.get(path.stem, path.stem)


def tau_grid(n: int) -> list[int]:
    """1-2-5 per decade up to the longest tau the record allows, (n-2)//2,
    which is also included. The long end has few independent samples; its
    confidence band (see `adev_ci`) shows that."""
    tmax = (n - 2) // 2
    taus: list[int] = []
    dec = 1
    while dec <= tmax:
        for m in (1, 2, 5):
            if m * dec <= tmax:
                taus.append(m * dec)
        dec *= 10
    if taus and taus[-1] != tmax and tmax > taus[-1] * 1.15:
        taus.append(tmax)
    return taus


def _gammainc_p(a: float, x: float) -> float:
    """Regularized lower incomplete gamma P(a, x)."""
    if x <= 0:
        return 0.0
    if x < a + 1:
        term = total = 1.0 / a
        k = a
        for _ in range(500):
            k += 1
            term *= x / k
            total += term
            if term < total * 1e-14:
                break
        return total * math.exp(-x + a * math.log(x) - math.lgamma(a))
    # continued fraction for Q, Lentz
    b = x + 1 - a
    c = 1e300
    d = 1 / b
    h = d
    for i in range(1, 500):
        an = -i * (i - a)
        b += 2
        d = an * d + b
        d = 1e-300 if abs(d) < 1e-300 else d
        c = b + an / c
        c = 1e-300 if abs(c) < 1e-300 else c
        d = 1 / d
        h *= d * c
        if abs(d * c - 1) < 1e-14:
            break
    return 1 - h * math.exp(-x + a * math.log(x) - math.lgamma(a))


def chi2_ppf(p: float, k: float) -> float:
    lo, hi = 0.0, max(10.0, 10 * k)
    for _ in range(200):
        mid = (lo + hi) / 2
        if _gammainc_p(k / 2, mid / 2) < p:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def adev_edf(n: int, m: int) -> float:
    """Equivalent degrees of freedom of the overlapping ADEV at tau = m
    samples from n phase points. The noise type is not known, so take the
    smaller of the white-PM and white-FM approximations (NIST SP 1065)."""
    wpm = (n + 1) * (n - 2 * m) / (2 * (n - m))
    wfm = (3 * (n - 1) / (2 * m) - 2 * (n - 2) / n) * 4 * m * m / (4 * m * m + 5)
    return max(1.0, min(wpm, wfm))


def adev_ci(val: float, n: int, m: int, conf: float = 0.683) -> tuple[float, float]:
    edf = adev_edf(n, m)
    a = (1 - conf) / 2
    return (val * math.sqrt(edf / chi2_ppf(1 - a, edf)), val * math.sqrt(edf / chi2_ppf(a, edf)))


def adev_curve(ys: list[float]) -> list[tuple[int, float]]:
    curve = []
    for tau in tau_grid(len(ys)):
        val = oadev_ppb(ys, tau)
        if val is not None and val > 0:
            curve.append((tau, val))
    return curve


def describe(name: str, pps: list[Pps]) -> list[str]:
    quiet = quiet_stretch(pps)
    edges = edge_stats(pps)
    lines = [
        f"{name}: {edges['n']} PPS over {edges['dur_s']:.0f} s, "
        f"edge median {edges['dt_med']:.6f} s, |dt-1|>10 ms: {edges['dt_bad']}",
    ]
    if len(quiet) > 10:
        fit = fit_line(quiet)
        lines.append(
            f"  quiet {len(quiet)} samples, rate {fit['slope']:.3f} ppb, "
            f"scatter {fit['sigma']:.2f} ns rms"
        )
        ys = [float(y) for _, y in quiet]
        lines.append("  tau (s)   ADEV (ppb)   68% interval      edf")
        for tau, val in adev_curve(ys):
            lo, hi = adev_ci(val, len(ys), tau)
            lines.append(
                f"  {tau:7d}  {val:10.4f}   {lo:8.4f} - {hi:<8.4f} {adev_edf(len(ys), tau):6.1f}"
            )
    return lines


def _begin(width: int, height: int) -> list[str]:
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        "<style>text{font-family:sans-serif;fill:#222}"
        ".small{font-size:12px}.axis{font-size:11px;fill:#444}"
        ".title{font-size:15px;font-weight:600}</style>",
    ]


def _x(x: float, xlim: tuple[float, float], box: tuple[float, float, float, float]) -> float:
    x0, _, x1, _ = box
    a, b = xlim
    if b == a:
        return (x0 + x1) / 2
    return x0 + (x - a) / (b - a) * (x1 - x0)


def _y(y: float, ylim: tuple[float, float], box: tuple[float, float, float, float]) -> float:
    _, y0, _, y1 = box
    a, b = ylim
    if b == a:
        return (y0 + y1) / 2
    return y1 - (y - a) / (b - a) * (y1 - y0)


def _frame(
    svg: list[str],
    box: tuple[float, float, float, float],
    title: str,
    xlabel: str,
    ylabel: str,
    xlim: tuple[float, float],
    ylim: tuple[float, float],
    x_ticks: list[tuple[float, str]],
    y_ticks: list[tuple[float, str]],
) -> None:
    x0, y0, x1, y1 = box
    svg.append(f'<text class="title" x="{x0}" y="{y0 - 16}">{title}</text>')
    svg.append(
        f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" '
        f'fill="#fafafa" stroke="#cccccc"/>'
    )
    for val, label in y_ticks:
        if not ylim[0] <= val <= ylim[1]:
            continue
        yy = _y(val, ylim, box)
        svg.append(f'<line x1="{x0}" y1="{yy:.1f}" x2="{x1}" y2="{yy:.1f}" stroke="#e6e6e6"/>')
        svg.append(f'<text class="axis" x="{x0 - 6}" y="{yy + 4:.1f}" text-anchor="end">{label}</text>')
    for val, label in x_ticks:
        if not xlim[0] <= val <= xlim[1]:
            continue
        xx = _x(val, xlim, box)
        svg.append(f'<line x1="{xx:.1f}" y1="{y0}" x2="{xx:.1f}" y2="{y1}" stroke="#e6e6e6"/>')
        svg.append(f'<text class="axis" x="{xx:.1f}" y="{y1 + 16}" text-anchor="middle">{label}</text>')
    svg.append(f'<text class="small" x="{(x0 + x1) / 2:.0f}" y="{y1 + 34}" text-anchor="middle">{xlabel}</text>')
    svg.append(
        f'<text class="small" x="16" y="{(y0 + y1) / 2:.0f}" text-anchor="middle" '
        f'transform="rotate(-90 16 {(y0 + y1) / 2:.0f})">{ylabel}</text>'
    )


def _poly(
    svg: list[str],
    box: tuple[float, float, float, float],
    pts: list[tuple[float, float]],
    color: str,
    xlim: tuple[float, float],
    ylim: tuple[float, float],
) -> None:
    cmds = []
    for x, y in pts:
        if not xlim[0] <= x <= xlim[1]:
            continue
        cmds.append(f"{_x(x, xlim, box):.1f},{_y(y, ylim, box):.1f}")
    if len(cmds) >= 2:
        svg.append(
            f'<polyline fill="none" stroke="{color}" stroke-width="1.4" points="{" ".join(cmds)}"/>'
        )


def _legend(svg: list[str], x: float, y: float, items: list[tuple[str, str]]) -> None:
    for i, (color, label) in enumerate(items):
        yy = y + i * 16
        svg.append(f'<rect x="{x}" y="{yy - 8}" width="12" height="8" fill="{color}"/>')
        svg.append(f'<text class="axis" x="{x + 18}" y="{yy}">{_xml(label)}</text>')


def _xml(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def _nice_ticks(lo: float, hi: float, n: int = 6) -> list[tuple[float, str]]:
    if hi <= lo:
        return [(lo, f"{lo:.3g}")]
    step = (hi - lo) / n
    pow10 = 10 ** math.floor(math.log10(step))
    for mult in (1, 2, 2.5, 5, 10):
        if mult * pow10 >= step * 0.8:
            step = mult * pow10
            break
    start = math.ceil(lo / step) * step
    ticks = []
    v = start
    while v <= hi + step * 0.01:
        ticks.append((v, f"{v:.4g}"))
        v += step
    return ticks


def load_ref(path: Path) -> list[tuple[float, float]]:
    """Reference ADEV curve: CSV of `tau_s,adev` (fractional), `#` comments."""
    pts = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        t, a = line.split(",")[:2]
        pts.append((float(t), float(a) * 1e9))
    return pts


def plot_clock(
    series: dict[str, list[Pps]],
    out_dir: Path,
    stem: str = "clock",
    refs: list[tuple[str, list[tuple[float, float]]]] | None = None,
) -> list[str]:
    """Write residual and Allan-deviation figures. Returns the text report."""
    out_dir.mkdir(parents=True, exist_ok=True)
    report: list[str] = ["Clock stability (overlapping Allan deviation on the quiet stretch)"]
    colors = []
    for i, name in enumerate(series):
        colors.append(PALETTE[i % len(PALETTE)])
        report.extend(describe(name, series[name]))

    _write_residual(series, colors, out_dir / f"{stem}_residual.svg")
    _write_adev(series, colors, out_dir / f"{stem}_adev.svg", refs or [])
    text = "\n".join(report) + "\n"
    (out_dir / f"{stem}_stats.txt").write_text(text)
    return report


def _write_residual(series: dict[str, list[Pps]], colors: list[str], path: Path) -> None:
    raw: list[list[tuple[float, float]]] = []
    det: list[list[tuple[float, float]]] = []
    for pps in series.values():
        if len(pps) < 2:
            raw.append([])
            det.append([])
            continue
        t0 = pps[0].tai
        pts = [((p.tai - t0) / 3600.0, p.diff_ns / 1e6) for p in pps]
        raw.append(decimate(pts, 10 / 3600))
        quiet = quiet_stretch(pps)
        if len(quiet) > 10:
            fit = fit_line(quiet)
            dpts = [((t - t0) / 3600.0, (y - y_at(fit, t)) / 1e3) for t, y in quiet]
            det.append(decimate(dpts, 10 / 3600))
        else:
            det.append([])

    width, height = 1040, 760
    svg = _begin(width, height)
    top = (78, 48, 1000, 330)
    bot = (78, 430, 1000, 700)
    raw_y = [y for pts in raw for _, y in pts]
    det_y = [y for pts in det for _, y in pts]
    raw_x = [x for pts in raw for x, _ in pts]
    det_x = [x for pts in det for x, _ in pts]
    if not raw_y:
        path.write_text("\n".join(svg + ["</svg>"]) + "\n")
        return
    rx = (min(raw_x), max(raw_x) if max(raw_x) > min(raw_x) else min(raw_x) + 1)
    ry = (min(raw_y) - 0.05, max(raw_y) + 0.05)
    dx = (min(det_x), max(det_x) if det_x and max(det_x) > min(det_x) else 1)
    if det_y:
        lo, hi = percentile(det_y, 0.01), percentile(det_y, 0.99)
        pad = max(2.0, 0.15 * (hi - lo))
        dy = (lo - pad, hi + pad)
    else:
        dy = (-1.0, 1.0)
    _frame(
        svg, top, "ATSC timebase minus GPSDO second",
        "Hours from the start of each capture", "ext-int (ms)",
        rx, ry, _nice_ticks(*rx, 6), _nice_ticks(*ry, 6),
    )
    _frame(
        svg, bot, "Same residual, straight line removed, steps above 50 µs and 30 s settling left out",
        "Hours from the start of each capture", "detrended (µs)",
        dx, dy, _nice_ticks(*dx, 6), _nice_ticks(*dy, 6),
    )
    items = []
    for (name, _), color, rpts, dpts in zip(series.items(), colors, raw, det):
        _poly(svg, top, rpts, color, rx, ry)
        _poly(svg, bot, dpts, color, dx, dy)
        items.append((color, name))
    _legend(svg, 820, 64, items)
    svg.append("</svg>")
    path.write_text("\n".join(svg))


def _write_adev(
    series: dict[str, list[Pps]],
    colors: list[str],
    path: Path,
    refs: list[tuple[str, list[tuple[float, float]]]] = [],
) -> None:
    curves = []
    bands = []
    for pps in series.values():
        quiet = quiet_stretch(pps)
        ys = [float(y) for _, y in quiet]
        curve = adev_curve(ys)
        curves.append(curve)
        bands.append([adev_ci(a, len(ys), t) for t, a in curve])
    xs = [math.log10(t) for curve in curves for t, _ in curve]
    ys = [math.log10(v) for band in bands for ci in band for v in ci]
    xs += [math.log10(t) for _, pts in refs for t, _ in pts]
    ys += [math.log10(a) for _, pts in refs for _, a in pts]
    width, height = 1040, 640
    svg = _begin(width, height)
    box = (78, 48, 1000, 560)
    if not xs:
        svg.append('<text x="80" y="80">not enough PPS samples for an Allan deviation</text></svg>')
        path.write_text("\n".join(svg))
        return
    xlim = (min(xs) - 0.1, max(xs) + 0.15)
    ylim = (min(ys) - 0.2, max(ys) + 0.25)
    x_ticks = []
    p = math.floor(xlim[0])
    while p <= xlim[1]:
        if p >= 0:
            x_ticks.append((float(p), f"{10 ** p:.0f} s" if p < 3 else f"{10 ** (p - 3):.0f} ks"))
        else:
            x_ticks.append((float(p), f"{10 ** p:g} s"))
        p += 1
    y_ticks = []
    p = math.floor(ylim[0])
    while p <= ylim[1]:
        y_ticks.append((float(p), f"{10 ** p:.0f}" if p >= 0 else f"{10 ** p:g}"))
        p += 1
    _frame(
        svg, box,
        "Overlapping Allan deviation of the GPSDO residual",
        "Averaging time", "Allan deviation (ppb)",
        xlim, ylim, x_ticks, y_ticks,
    )
    items = []
    for (name, _), color, curve, band in zip(series.items(), colors, curves, bands):
        upper = [(_x(math.log10(t), xlim, box), _y(math.log10(hi), ylim, box)) for (t, _), (_, hi) in zip(curve, band)]
        lower = [(_x(math.log10(t), xlim, box), _y(math.log10(lo), ylim, box)) for (t, _), (lo, _) in zip(curve, band)]
        ring = " ".join(f"{x:.1f},{y:.1f}" for x, y in upper + lower[::-1])
        svg.append(f'<polygon points="{ring}" fill="{color}" fill-opacity="0.15" stroke="none"/>')
        pts = [(math.log10(t), math.log10(a)) for t, a in curve]
        _poly(svg, box, pts, color, xlim, ylim)
        for (t, a), (lo, hi) in zip(curve, band):
            cx, cy = _x(math.log10(t), xlim, box), _y(math.log10(a), ylim, box)
            svg.append(
                f'<g><circle cx="{cx:.1f}" cy="{cy:.1f}" r="10" fill="transparent"/>'
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="4" fill="{color}" stroke="#ffffff" stroke-width="2"/>'
                f"<title>{name}: tau {t} s, ADEV {a:.3g} ppb (68%: {lo:.3g} to {hi:.3g})</title></g>"
            )
        items.append((color, name))
    # Reference curves: dashed, after the measured series in palette order.
    for k, (name, pts) in enumerate(refs):
        color = PALETTE[(len(curves) + k) % len(PALETTE)]
        cmds = " ".join(
            f"{_x(math.log10(t), xlim, box):.1f},{_y(math.log10(a), ylim, box):.1f}" for t, a in pts
        )
        svg.append(
            f'<polyline fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="6 4" points="{cmds}"/>'
        )
        for t, a in pts:
            cx, cy = _x(math.log10(t), xlim, box), _y(math.log10(a), ylim, box)
            svg.append(
                f'<g><circle cx="{cx:.1f}" cy="{cy:.1f}" r="9" fill="transparent"/>'
                f'<rect x="{cx - 3.5:.1f}" y="{cy - 3.5:.1f}" width="7" height="7" fill="#ffffff" '
                f'stroke="{color}" stroke-width="2"/>'
                f"<title>{_xml(name)}: tau {t:g} s, {a:.3g} ppb</title></g>"
            )
        t, a = pts[-1]
        svg.append(
            f'<text class="axis" x="{_x(math.log10(t), xlim, box) + 9:.1f}" '
            f'y="{_y(math.log10(a), ylim, box) + 4:.1f}">{_xml(name.split(",")[0])}</text>'
        )
        items.append((color, name))
    if len(items) > 1:
        _legend(svg, 640, 70, items)
    svg.append(
        '<text class="axis" x="78" y="616">'
        "Constant rate cancels. Longest stretch with no step above 50 µs, first 30 s after lock or a step left out."
        "</text>"
        '<text class="axis" x="78" y="632">'
        "Shaded: 68% confidence (chi-squared, conservative edf); wide at long tau, where few independent samples remain."
        "</text></svg>"
    )
    path.write_text("\n".join(svg))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("logs", nargs="*", type=Path, help="BPS logs or log_pair raw.log files")
    ap.add_argument("--out-dir", type=Path, default=HERE / "out")
    ap.add_argument("--stem", default="clock")
    ap.add_argument("--ref", action="append", default=[], metavar="LABEL=CSV",
                    help="reference ADEV curve (tau_s,adev CSV), drawn dashed")
    args = ap.parse_args()
    paths = args.logs
    if not paths:
        raise SystemExit("usage: plot_stability.py LOG [LOG ...]")
    series = {series_name(p): load_pps(p) for p in paths}
    empty = [name for name, pps in series.items() if not pps]
    if empty:
        raise SystemExit(f"no +PPSDIFF samples in {', '.join(empty)}")
    refs = []
    for r in args.ref:
        label, _, path = r.partition("=")
        refs.append((label, load_ref(Path(path))))
    report = plot_clock(series, args.out_dir, args.stem, refs)
    print("\n".join(report))
    print(f"wrote {args.out_dir / (args.stem + '_residual.svg')}")
    print(f"wrote {args.out_dir / (args.stem + '_adev.svg')}")
    print(f"wrote {args.out_dir / (args.stem + '_stats.txt')}")


if __name__ == "__main__":
    main()
