#!/usr/bin/env python3
"""Side-by-side rate / decode report for short BPS captures with +PPSDIFF.

For each log: L1 decode outcomes, loop behaviour (rate trajectory, rate
steps, rejects, lock states), the loop's rate against the TCXO rate implied
by the CFO, and PPS vs GPSDO (per-minute slope, rms, ADEV). A station whose
L1 time runs off GPS shows up as a PPS-vs-GPSDO slope while the in-loop
residual stays small, and as loop rate minus CFO rate.

    .venv/bin/python compare_rate.py LOG[:LABEL] ...
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

import numpy as np

PPS_RX = re.compile(r"ext-int_ns=(-?\d+), tai=(\d+)\.(\d+)")
OK_RX = re.compile(
    r"^L1 OK n=(\d+) phase_us=(-?[\d.]+) cfo=(-?[\d.]+) .*dppb=(-?\d+) .*f_mppb=(-?\d+) tau=(\d+)"
)
RF_RX = re.compile(r"rf=(\d+)")
ST_RX = re.compile(r"^1s st=(\d)")
SKIP_S = 120  # settle before the PPS statistics


def adev(x: np.ndarray, m: int) -> float:
    d = x[2 * m :] - 2 * x[m:-m] + x[: -2 * m]
    return float(np.sqrt(np.mean(d * d) / 2) / m)


def report(path: Path, label: str) -> dict:
    pps, oks, sts, rfs = [], [], [], []
    n = {"submit": 0, "b_fail": 0, "d_fail": 0, "both": 0, "reject": 0, "seed": 0, "jump": 0}
    for line in path.open(errors="replace"):
        if (m := PPS_RX.search(line)) and int(m.group(2)) > 1e9:
            pps.append((int(m.group(2)) + int(m.group(3).ljust(9, "0")[:9]) * 1e-9, int(m.group(1))))
        elif m := OK_RX.match(line):
            oks.append(tuple(float(g) for g in m.groups()))
        elif m := ST_RX.match(line):
            sts.append(int(m.group(1)))
        elif line.startswith("L1 submit"):
            n["submit"] += 1
            if m := RF_RX.search(line):
                rfs.append(int(m.group(1)))
        elif line.startswith("L1dec"):
            if "b_ok=0" in line:
                n["b_fail"] += 1
            elif "d_ok=0" in line:
                n["d_fail"] += 1
            else:
                n["both"] += 1
        elif line.startswith("L1 reject"):
            n["reject"] += 1
        elif line.startswith("rate seed"):
            n["seed"] += 1
        elif line.startswith("rate jump"):
            n["jump"] += 1
    rf = max(set(rfs), key=rfs.count) if rfs else 0
    out = [f"== {label}  ({path.name}, rf {rf/1e6:.0f} MHz)"]
    dec = n["b_fail"] + n["d_fail"] + n["both"]
    if dec:
        out.append(
            f"  decode: {dec} jobs, both ok {n['both']} ({100*n['both']/dec:.0f}%), "
            f"L1D fail {n['d_fail']} ({100*n['d_fail']/dec:.0f}%), L1B fail {n['b_fail']} ({100*n['b_fail']/dec:.0f}%)"
        )
    st = {k: sts.count(k) for k in sorted(set(sts))}
    out.append(f"  loop: accepted {len(oks)}, rejected {n['reject']}, rate seed {n['seed']}, rate jump {n['jump']}, 1s states {st}")
    r = {}
    if oks:
        a = np.array(oks)
        ph, cfo, dppb, f, tau = a[:, 1], a[:, 2], a[:, 3], a[:, 4] / 1000.0, a[:, 5]
        late = slice(len(a) // 2, None)
        out.append(
            f"  rate: start {f[0]:.0f} -> end {f[-1]:.0f} ppb; 2nd half mean {f[late].mean():.0f} sd {f[late].std():.1f}; "
            f"max |dppb| {np.abs(dppb).max():.0f}; tau>0 on {int((tau>0).sum())}/{len(a)}"
        )
        out.append(f"  in-loop residual (2nd half): sd {ph[late].std()*1000:.0f} ns, max |x| {np.abs(ph[late]).max()*1000:.0f} ns")
        if rf:
            cfo_ppb = cfo / rf * 1e9
            out.append(
                f"  CFO-implied TCXO rate (2nd half) {np.median(cfo_ppb[late]):.0f} ppb; "
                f"loop rate - CFO rate = {f[late].mean() - np.median(cfo_ppb[late]):+.0f} ppb"
            )
            r["loop_minus_cfo"] = f[late].mean() - np.median(cfo_ppb[late])
        r["f_end"] = f[-1]
    if len(pps) > SKIP_S + 60:
        d = np.array(pps)
        t, y = d[:, 0] - d[0, 0], d[:, 1].astype(float)
        out.append(f"  PPS vs GPSDO: offset {np.median(y)/1e6:.4f} ms, {len(y)} s")
        segs = []
        for a0 in range(0, int(t[-1]), 60):
            m = (t >= a0) & (t < a0 + 60)
            if m.sum() > 20:
                p = np.polyfit(t[m], y[m], 1)
                segs.append(f"{p[0]:+.0f}")
        out.append(f"    per-minute slope (ns/s = ppb): {' '.join(segs)}")
        m = t >= SKIP_S
        p = np.polyfit(t[m], y[m], 1)
        res = y[m] - np.polyval(p, t[m])
        x = y[m]
        ad = "  ".join(f"{k}s {adev(x, k):.3g}" for k in (1, 2, 5, 10, 20, 50) if 3 * k < len(x))
        out.append(f"    after {SKIP_S} s: slope {p[0]:+.1f} ppb, detrended rms {res.std():.0f} ns, p-p {np.ptp(x):.0f} ns")
        out.append(f"    ADEV: {ad} ppb")
        r["pps_slope"] = p[0]
    print("\n".join(out))
    return r


def main() -> None:
    for spec in sys.argv[1:]:
        path, _, label = spec.partition(":")
        report(Path(path), label or Path(path).stem)
        print()


if __name__ == "__main__":
    main()
