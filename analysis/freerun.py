#!/usr/bin/env python3
"""Open-loop clock comparison from an `AT+FREERUN=1` log.

With steering off, the receiver timebase is the bare TCXO (at a fixed rate),
and the log holds two independent comparisons of it:

* `+PPSDIFF` (1 Hz): GPSDO second minus timebase -> TCXO vs GPSDO.
* `L1 OK phase_us` (about 2 Hz): station L1-Detail time minus timebase
  -> TCXO vs transmitter, including the L1 measurement noise.

L1 fixes are averaged into the PPS second they were logged in. Combining the
two removes the TCXO and leaves transmitter vs GPSDO, which is the noise an
L1-steered loop would follow. The best loop time constant is near where that
curve crosses the TCXO curve.

    python3 analysis/freerun.py analysis/ch7-sm-1794804817.log
"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

from plot_stability import (
    PALETTE,
    _begin,
    _frame,
    _legend,
    _poly,
    _x,
    _xml,
    _y,
    adev_ci,
    adev_curve,
    adev_edf,
)

HERE = Path(__file__).resolve().parent
SKIP_S = 60  # settle after FREERUN on


def load(path: Path) -> tuple[list[float], list[float]]:
    """Per-second (ppsdiff_ns, mean L1 phase_err_ns), free-run part only.
    Seconds without an L1 fix carry NaN."""
    pps_rx = re.compile(r"ext-int_ns=(-?\d+), tai=(\d+)")
    l1_rx = re.compile(r"phase_us=(-?[\d.]+)")
    free = False
    acc: list[float] = []
    pd: list[float] = []
    l1: list[float] = []
    with path.open(errors="replace") as fh:
        for line in fh:
            if line.startswith("FREERUN on"):
                free = True
                acc = []
                continue
            if line.startswith("FREERUN off"):
                break
            if not free:
                continue
            if line.startswith("L1 OK"):
                m = l1_rx.search(line)
                if m:
                    acc.append(float(m.group(1)) * 1000)
            elif line.startswith("+PPSDIFF"):
                m = pps_rx.search(line)
                if m and int(m.group(2)) > 1e9:
                    pd.append(float(m.group(1)))
                    l1.append(sum(acc) / len(acc) if acc else math.nan)
                    acc = []
    return pd[SKIP_S:], l1[SKIP_S:]


def fill(xs: list[float]) -> list[float]:
    """Linear fill of NaN gaps (few: missed L1 seconds)."""
    out = list(xs)
    idx = [i for i, v in enumerate(out) if not math.isnan(v)]
    for a, b in zip(idx, idx[1:]):
        for i in range(a + 1, b):
            out[i] = out[a] + (out[b] - out[a]) * (i - a) / (b - a)
    return out[idx[0] : idx[-1] + 1] if idx else []


def write_svg(curves: dict[str, list[tuple[int, float, float, float]]], path: Path, note: str) -> None:
    width, height = 1040, 660
    svg = _begin(width, height)
    box = (78, 48, 900, 560)
    xs = [math.log10(t) for c in curves.values() for t, *_ in c]
    ys = [math.log10(v) for c in curves.values() for _, a, lo, hi in c for v in (lo, hi)]
    xlim = (min(xs) - 0.1, max(xs) + 0.15)
    ylim = (min(ys) - 0.2, max(ys) + 0.25)
    x_ticks = [(float(p), f"{10 ** p:.0f} s" if p < 3 else f"{10 ** (p - 3):.0f} ks")
               for p in range(math.floor(xlim[0]), math.ceil(xlim[1]) + 1) if p >= 0]
    y_ticks = [(float(p), f"{10 ** p:g}") for p in range(math.floor(ylim[0]), math.ceil(ylim[1]) + 1)]
    _frame(svg, box, "Free-running TCXO: open-loop Allan deviation", "Averaging time",
           "Allan deviation (ppb)", xlim, ylim, x_ticks, y_ticks)
    items = []
    ends: list[list] = []
    for (name, c), color in zip(curves.items(), PALETTE):
        up = [(_x(math.log10(t), xlim, box), _y(math.log10(hi), ylim, box)) for t, _, _, hi in c]
        dn = [(_x(math.log10(t), xlim, box), _y(math.log10(lo), ylim, box)) for t, _, lo, _ in c]
        ring = " ".join(f"{x:.1f},{y:.1f}" for x, y in up + dn[::-1])
        svg.append(f'<polygon points="{ring}" fill="{color}" fill-opacity="0.13" stroke="none"/>')
        _poly(svg, box, [(math.log10(t), math.log10(a)) for t, a, _, _ in c], color, xlim, ylim)
        for t, a, lo, hi in c:
            cx, cy = _x(math.log10(t), xlim, box), _y(math.log10(a), ylim, box)
            svg.append(
                f'<g><circle cx="{cx:.1f}" cy="{cy:.1f}" r="10" fill="transparent"/>'
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="4" fill="{color}" stroke="#ffffff" stroke-width="2"/>'
                f"<title>{_xml(name)}: tau {t} s, {a:.3g} ppb (68%: {lo:.3g} to {hi:.3g})</title></g>"
            )
        t, a, _, _ = c[-1]
        ends.append([_y(math.log10(a), ylim, box) + 4, _x(math.log10(t), xlim, box) + 10, name])
        items.append((color, name))
    # end labels: keep at least 15 px apart
    ends.sort()
    for i in range(1, len(ends)):
        ends[i][0] = max(ends[i][0], ends[i - 1][0] + 15)
    for y, x, name in ends:
        svg.append(f'<text class="axis" x="{x:.1f}" y="{y:.1f}">{_xml(name.split(" (")[0])}</text>')
    _legend(svg, 560, 70, items)
    svg.append(f'<text class="axis" x="78" y="616">{_xml(note)}</text>')
    svg.append(
        '<text class="axis" x="78" y="632">Shaded: 68% confidence (chi-squared, conservative edf). '
        "Constant rate cancels.</text></svg>"
    )
    path.write_text("\n".join(svg))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("log", type=Path)
    ap.add_argument("--out-dir", type=Path, default=HERE / "out")
    args = ap.parse_args()
    pd, l1 = load(args.log)
    n_missing = sum(1 for v in l1 if math.isnan(v))
    l1f = fill(l1)
    pd = pd[: len(l1f)]
    # Timebase vs GPSDO is -ppsdiff; station vs timebase is phase_err. Their
    # sum (station - GPSDO) should not contain the TCXO. Pick the sign that
    # removes it, and report both so a convention slip is visible.
    def var(xs: list[float]) -> float:
        m = sum(xs) / len(xs)
        return sum((x - m) ** 2 for x in xs) / len(xs)
    d_sum = [a + b for a, b in zip(l1f, pd)]
    d_dif = [a - b for a, b in zip(l1f, pd)]
    stn = d_sum if var([b - a for a, b in zip(d_sum, d_sum[1:])]) < var(
        [b - a for a, b in zip(d_dif, d_dif[1:])]) else d_dif
    series = {
        "TCXO vs GPSDO (PPSDIFF)": [int(round(v)) for v in pd],
        "TCXO vs station (L1 phase)": [int(round(v)) for v in l1f],
        "Station vs GPSDO (TCXO removed)": [int(round(v)) for v in stn],
    }
    curves = {}
    lines = [f"{args.log.name}: free-run {len(pd)} s used, {n_missing} s without an L1 fix (filled)",
             f"  L1 phase drift over run: {l1f[0]/1000:.1f} -> {l1f[-1]/1000:.1f} us",
             "", f"  {'tau (s)':>7}  " + "  ".join(f"{k.split(' (')[0]:>24}" for k in series)]
    table: dict[int, list[str]] = {}
    for name, ys in series.items():
        c = []
        for t, a in adev_curve(ys):
            lo, hi = adev_ci(a, len(ys), t)
            c.append((t, a, lo, hi))
            table.setdefault(t, []).append(f"{a:9.3f} ({lo:.3f}-{hi:.3f})")
        curves[name] = c
    for t in sorted(table):
        lines.append(f"  {t:7d}  " + "  ".join(f"{v:>24}" for v in table[t]))
    lines.append("  (ppb, 68% interval)")
    args.out_dir.mkdir(parents=True, exist_ok=True)
    stem = args.log.stem + "_freerun"
    write_svg(curves, args.out_dir / f"{stem}_adev.svg",
              f"{args.log.name}: {len(pd)} s of free-run after {SKIP_S} s settle. "
              "L1 fixes averaged per PPS second.")
    (args.out_dir / f"{stem}_stats.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print("wrote", args.out_dir / f"{stem}_adev.svg")


if __name__ == "__main__":
    main()
