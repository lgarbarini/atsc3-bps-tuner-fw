#!/usr/bin/env python3
"""ADEV for long locked runs that have no external reference (no +PPSDIFF).

Two comparisons come out of the receiver's own log:

* In-loop residual: `phase_us` of each accepted `L1 OK` fix, the station's
  L1-Detail time minus the disciplined timebase before that fix's step. This
  is how closely the steered clock follows the transmitter.
* TCXO vs station: the loop's frequency correction `f_mppb` integrated to
  phase, plus the residual, rebuilds the open-loop crystal against the
  station. The PI's per-fix phase steps are not logged and are left out, so
  this is an estimate; it is good well past the loop time constant (25 s),
  where the rate integral carries the crystal.

Fix times come from the preceding `1s ... TAI=` status line. Fixes are
averaged per whole TAI second; seconds without a fix are filled linearly.

    .venv/bin/python adev_l1_runs.py ch31-atx-1795155681.log:"Ch 31" ch14-atx-1795199572.log:"Ch 14"
"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TAI_RX = re.compile(r"TAI=(\d+)\.(\d+)")
OK_RX = re.compile(r"^L1 OK n=\d+ phase_us=(-?[\d.]+) .* f_mppb=(-?\d+)")
TUNE_RX = re.compile(r"AT\+TUNE=(\d+)")
SETTLE_S = 600  # dropped after channel lock and after every event
EVENT_NS = 50_000  # a fix this far off is a phase event (step), not noise
GAP_EVENT_S = 30  # a hole in the fixes this long is an event too


def load(path: Path, channel: int | None) -> dict:
    """Per-second residual (ns) and correction (ppb) for the stretch of the
    log tuned to `channel` (last AT+TUNE wins)."""
    t_last = None
    cur_ch = None
    fixes: list[tuple[float, float, float]] = []
    with path.open(errors="replace") as fh:
        for line in fh:
            m = TUNE_RX.search(line)
            if m:
                cur_ch = int(m.group(1))
                fixes = [] if channel is not None and cur_ch == channel else fixes
                continue
            if channel is not None and cur_ch != channel:
                continue
            if line.startswith("1s "):
                m = TAI_RX.search(line)
                if m:
                    t = int(m.group(1)) + int(m.group(2).ljust(9, "0")[:9]) * 1e-9
                    t_last = t if t > 1e9 else None
                continue
            m = OK_RX.match(line)
            if m and t_last is not None:
                fixes.append((t_last, float(m.group(1)) * 1e3, int(m.group(2)) * 1e-3))
    if not fixes:
        raise SystemExit(f"{path}: no L1 OK fixes on ch {channel}")
    a = np.array(fixes)
    # Events: big residuals and long holes. Use the longest clean stretch,
    # each side trimmed by SETTLE_S (same rule as plot_stability's quiet
    # stretch: a step does not cancel in the Allan deviation).
    t = a[:, 0]
    ev = list(t[np.abs(a[:, 1]) > EVENT_NS])
    holes = np.flatnonzero(np.diff(t) > GAP_EVENT_S)
    ev += list(t[holes]) + list(t[holes + 1])
    bounds = sorted([t[0]] + ev + [t[-1] + 1])
    best = max(zip(bounds[:-1], bounds[1:]), key=lambda ab: ab[1] - ab[0])
    n_events = len(np.unique(np.round(ev)))
    t0 = math.floor(best[0]) + SETTLE_S
    t1 = best[1] - (SETTLE_S if best[1] <= t[-1] else 0)
    a = a[(t >= t0) & (t < t1)]
    sec = np.floor(a[:, 0] - t0).astype(int)
    n = sec[-1] + 1
    cnt = np.bincount(sec, minlength=n)
    res = np.bincount(sec, weights=a[:, 1], minlength=n)
    cor = np.bincount(sec, weights=a[:, 2], minlength=n)
    have = cnt > 0
    idx = np.arange(n)
    res = np.interp(idx, idx[have], res[have] / cnt[have])
    cor = np.interp(idx, idx[have], cor[have] / cnt[have])
    # Gaps (seconds without a fix)
    gaps = np.diff(np.flatnonzero(have)) - 1
    return {
        "events": n_events,
        "t0": t0,
        "n": n,
        "fixes": len(a),
        "filled": int((~have).sum()),
        "max_gap": int(gaps.max()) if len(gaps) else 0,
        "res_ns": res,
        "cor_ppb": cor,
    }


def tau_grid(n: int) -> list[int]:
    out = []
    for dec in range(0, 7):
        for k in (1, 2, 5):
            m = k * 10**dec
            if m <= n // 3:
                out.append(m)
    return out


def oadev(x_ns: np.ndarray, m: int) -> tuple[float, int]:
    """Overlapping ADEV (ppb) from 1 s phase samples in ns."""
    d = x_ns[2 * m :] - 2 * x_ns[m:-m] + x_ns[: -2 * m]
    nterm = len(d)
    return math.sqrt(np.mean(d * d) / (2.0 * m * m)), nterm


def edf(n: int, m: int) -> float:
    # White FM approximation (Riley), conservative for the long-tau end.
    nn = n - 1
    if m >= nn / 2:
        return max(1.0, nn - m) if nn - m > 0 else 1.0
    return ((3.0 * (nn - 1) / (2.0 * m)) - (2.0 * (nn - 2) / nn)) * (4.0 * m * m) / (4.0 * m * m + 5.0)


def chi2_bounds(e: float) -> tuple[float, float]:
    # Wilson-Hilferty for the 68.3% interval.
    z = 1.0
    def q(zz):
        return e * (1 - 2 / (9 * e) + zz * math.sqrt(2 / (9 * e))) ** 3
    return q(-z), q(z)


def curve(x_ns: np.ndarray) -> list[tuple[int, float, float, float]]:
    out = []
    n = len(x_ns)
    for m in tau_grid(n):
        a, _ = oadev(x_ns, m)
        e = edf(n, m)
        lo_c, hi_c = chi2_bounds(max(e, 1.0))
        lo = a * math.sqrt(e / hi_c) if hi_c > 0 else a
        hi = a * math.sqrt(e / lo_c) if lo_c > 0 else a
        out.append((m, a, lo, hi))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+", help="LOG:LABEL:CHANNEL (CHANNEL * = whole log)")
    ap.add_argument("--stem", default="atx-ch14-ch31")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    results = {}
    lines = []
    for spec in args.runs:
        path, label, ch = spec.split(":")
        d = load(HERE / path, None if ch == "*" else int(ch))
        x_res = d["res_ns"]
        # TCXO phase vs station: -(residual) - integral(correction). ppb*s = ns.
        x_tcxo = -x_res - np.cumsum(d["cor_ppb"])
        d["adev_res"] = curve(x_res)
        d["adev_tcxo"] = curve(x_tcxo)
        results[label] = d
        hrs = d["n"] / 3600
        lines.append(
            f"{label}: {path}  {hrs:.2f} h clean stretch ({d['events']} phase events / long gaps in the run excluded, "
            f"{SETTLE_S} s settle each side), "
            f"{d['fixes']} fixes, {d['filled']} s without a fix filled, longest gap {d['max_gap']} s"
        )
        lines.append(
            f"  residual: mean {x_res.mean():.0f} ns, sd {x_res.std():.0f} ns, "
            f"p99 |x| {np.percentile(np.abs(x_res), 99):.0f} ns;  correction mean {d['cor_ppb'].mean():.1f} ppb"
        )
    lines.append("")
    hdr = f"{'tau (s)':>8}"
    for label in results:
        hdr += f"  {label + ' in-loop':>26}  {label + ' TCXO':>26}"
    lines.append(hdr)
    taus = sorted({m for d in results.values() for m, *_ in d["adev_res"]})
    for m in taus:
        row = f"{m:8d}"
        for d in results.values():
            for key in ("adev_res", "adev_tcxo"):
                v = next((c for c in d[key] if c[0] == m), None)
                row += f"  {'':>26}" if v is None else f"  {v[1]:9.4f} ({v[2]:.4f}-{v[3]:.4f})"
        lines.append(row)
    lines.append("  (ADEV, ppb; 68% interval)")
    text = "\n".join(lines)
    print(text)
    out = HERE / "out"
    (out / f"{args.stem}_stats.txt").write_text(text + "\n")
    if args.plot:
        import plot_l1_adev

        plot_l1_adev.plot(results, out / args.stem)


if __name__ == "__main__":
    main()
