#!/usr/bin/env python3
"""Allan deviation chart in the TimeLab style: our receiver trace against
reference oscillators and instrument floors.

Layout: log-log plot with minor (2..9) grid lines, a tau / sigma(tau) table
for the current trace on the right, and a legend table underneath (Trace,
Notes, ADEV at 1 s, Instrument).

References are `ref/*.csv` files: `tau_s,adev` rows plus `#` comment
headers. `# Trace:`, `# Instrument:` and `# Notes:` fill the legend table;
the first comment line is the fallback trace name.

    uv run adev_chart.py ch7-sm-1794811922.log              # trace + all refs
    uv run adev_chart.py ch7-sm-1794811922.log --ref osa --ref morion
    uv run adev_chart.py --refs all                         # refs only
    uv run adev_chart.py LOG --exclude pair --exclude floor # all but pairs/floors
    uv run adev_chart.py LOG --ref gpsdo_hat                # one group (file prefix)
    uv run adev_chart.py --list                             # list refs
    uv run adev_chart.py --l1 ch31-atx-1795155681.log:31 --ref gpsdo   # L1 in-loop trace

`--l1 LOG:CH` takes the trace from the run's own L1 fixes (`phase_us`) on
channel CH instead of +PPSDIFF, for runs with no GPSDO attached. That trace
is the steered clock against the station's L1 time (in-loop), not against a
GPSDO; it uses adev_l1_runs.load's longest clean stretch.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter  # noqa: E402

from plot_stability import adev_ci, load_pps, quiet_stretch, series_name  # noqa: E402

HERE = Path(__file__).resolve().parent
REF_DIR = HERE / "ref"

TRACE_COLOR = "#0a2fb8"
# Fixed order over the sorted ref list, so a reference keeps its colour when
# others are filtered out.
REF_COLORS = [
    "#c8102e",  # red
    "#008a3e",  # green
    "#b0179e",  # magenta
    "#0092b3",  # cyan
    "#d46a00",  # orange
    "#6b4c00",  # brown
    "#6a3fd6",  # violet
    "#00806b",  # teal
    "#e6007e",  # pink
    "#4f7a00",  # olive
    "#1f77b4",  # mid blue
    "#8c2d04",  # rust
    "#222222",  # near-black
    "#5a5a5a",  # gray
]


@dataclass
class Series:
    name: str
    taus: np.ndarray
    adev: np.ndarray  # fractional
    color: str
    notes: str = ""
    instrument: str = ""
    style: str = "-"
    width: float = 1.6
    band: tuple[np.ndarray, np.ndarray] | None = None
    table: list[tuple[float, float]] = field(default_factory=list)


def read_ref(path: Path) -> tuple[dict[str, str], np.ndarray, np.ndarray]:
    meta: dict[str, str] = {}
    taus, devs = [], []
    first = None
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            body = line[1:].strip()
            if first is None:
                first = body
            for key in ("Trace", "Instrument", "Notes"):
                if body.startswith(key + ":"):
                    meta[key] = body[len(key) + 1 :].strip()
            continue
        t, a = line.split(",")[:2]
        taus.append(float(t))
        devs.append(float(a))
    meta.setdefault("Trace", (first or path.stem).split(",")[0])
    return meta, np.array(taus), np.array(devs)


def all_refs() -> list[Path]:
    return sorted(REF_DIR.glob("*.csv"))


def ref_kind(path: Path, trace: str) -> str:
    hay = (path.stem + " " + trace).lower()
    if "floor" in hay:
        return "floor"
    if "pair" in hay:
        return "pair"
    return "device"


KIND_STYLE = {"device": "-", "pair": ":", "floor": "--"}


def pick_refs(patterns: list[str], exclude: list[str]) -> list[tuple[int, Path]]:
    refs = list(enumerate(all_refs()))

    def hay(p: Path) -> str:
        return (p.stem + " " + read_ref(p)[0]["Trace"]).lower()

    if patterns == ["none"]:
        return []
    if patterns and patterns != ["all"]:
        refs = [(i, p) for i, p in refs if any(q.lower() in hay(p) for q in patterns)]
        if not refs:
            raise SystemExit(f"no reference matches {patterns}; try --list")
    return [(i, p) for i, p in refs if not any(q.lower() in hay(p) for q in exclude)]


def oadev(x: np.ndarray, m: int) -> float:
    """Overlapping ADEV of phase x (seconds, 1 s spacing) at tau = m s."""
    d = x[2 * m :] - 2 * x[m:-m] + x[: -2 * m]
    return math.sqrt(np.mean(d * d) / 2) / m


def trace_from_log(path: Path, label: str | None) -> Series:
    pps = load_pps(path)
    quiet = quiet_stretch(pps)
    x = np.array([y for _, y in quiet], dtype=float) * 1e-9
    n = len(x)
    tmax = (n - 2) // 2
    dense = np.unique(np.round(np.logspace(0, math.log10(tmax), 120)).astype(int))
    taus, devs, lo, hi = [], [], [], []
    for m in dense:
        a = oadev(x, int(m))
        c = adev_ci(a, n, int(m))
        taus.append(m)
        devs.append(a)
        lo.append(c[0])
        hi.append(c[1])
    table = []
    dec = 1
    while dec <= tmax:
        for k in (1, 2, 4, 8):
            if k * dec <= tmax:
                table.append((k * dec, oadev(x, k * dec)))
        dec *= 10
    hours = n / 3600
    return Series(
        name=label or f"{series_name(path)} ({hours:.1f} h)",
        taus=np.array(taus, dtype=float),
        adev=np.array(devs),
        color=TRACE_COLOR,
        notes="Ref = LBE-1421 GPSDO",
        instrument="BPSTuner PPSDIFF",
        width=2.4,
        band=(np.array(lo), np.array(hi)),
        table=table,
    )


def trace_from_l1(spec: str, label: str | None) -> Series:
    """Trace from L1 `phase_us` fixes (adev_l1_runs.load), 1 s grid."""
    from adev_l1_runs import load as load_l1

    path, ch = spec.rsplit(":", 1)
    d = load_l1(Path(path) if Path(path).is_absolute() else HERE / path, int(ch))
    x = d["res_ns"] * 1e-9
    n = len(x)
    # Stop at n/5: past that the overlapping estimate averages a handful of
    # terms and the last points dive (no confidence left).
    tmax = n // 5
    dense = np.unique(np.round(np.logspace(0, math.log10(tmax), 120)).astype(int))
    taus, devs, lo, hi = [], [], [], []
    for m in dense:
        a = oadev(x, int(m))
        c = adev_ci(a, n, int(m))
        taus.append(m)
        devs.append(a)
        lo.append(c[0])
        hi.append(c[1])
    table = []
    dec = 1
    while dec <= tmax:
        for k in (1, 2, 4, 8):
            if k * dec <= tmax:
                table.append((k * dec, oadev(x, k * dec)))
        dec *= 10
    hours = n / 3600
    return Series(
        name=label or f"Ch {ch} steered clock vs station L1 ({hours:.1f} h)",
        taus=np.array(taus, dtype=float),
        adev=np.array(devs),
        color=TRACE_COLOR,
        notes="In-loop vs station L1, no GPSDO",
        instrument="BPSTuner L1 phase",
        width=2.4,
        band=(np.array(lo), np.array(hi)),
        table=table,
    )


def at_1s(s: Series) -> str:
    if s.taus.min() <= 1.0 <= s.taus.max():
        v = 10 ** np.interp(0.0, np.log10(s.taus), np.log10(s.adev))
        return f"{v:.2E}"
    return "—"


def tau_label(v: float, _pos=None) -> str:
    if v >= 1:
        return f"{v:.0f}s"
    return f"{v:g}s"


def draw(series: list[Series], out: Path, formats: list[str], title: str, dpi: int = 220) -> list[Path]:
    row_in = 0.24  # legend row height, inches
    legend_in = row_in * (len(series) + 1)
    plot_in = 5.6
    fig_h = plot_in + legend_in + 1.35
    fig = plt.figure(figsize=(11.5, fig_h), dpi=110)
    has_table = bool(series and series[0].table)
    plot_w = 0.66 if has_table else 0.86
    legend_h = legend_in / fig_h
    plot_b = (legend_in + 0.85) / fig_h
    plot_h = plot_in / fig_h
    ax = fig.add_axes([0.08, plot_b, plot_w, plot_h])

    for s in series:
        if s.band is not None:
            ax.fill_between(s.taus, s.band[0], s.band[1], color=s.color, alpha=0.15, lw=0)
        ax.plot(s.taus, s.adev, s.style, color=s.color, lw=s.width, label=s.name)

    ax.set_xscale("log")
    ax.set_yscale("log")
    tmin = min(s.taus.min() for s in series)
    tmax = max(s.taus.max() for s in series)
    amin = min(np.min(s.band[0] if s.band is not None else s.adev) for s in series)
    amax = max(np.max(s.band[1] if s.band is not None else s.adev) for s in series)
    ax.set_xlim(10 ** math.floor(math.log10(tmin)), 10 ** math.ceil(math.log10(tmax)))
    ax.set_ylim(10 ** math.floor(math.log10(amin)), 10 ** math.ceil(math.log10(amax)))
    ax.axvline(1.0, color="#c8102e", ls="--", lw=0.9, alpha=0.7)

    for axis in (ax.xaxis, ax.yaxis):
        axis.set_major_locator(LogLocator(base=10, numticks=30))
        axis.set_minor_locator(LogLocator(base=10, subs=np.arange(2, 10), numticks=300))
        axis.set_minor_formatter(NullFormatter())
    ax.xaxis.set_major_formatter(FuncFormatter(tau_label))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _p: f"{v:.0E}".replace("E-0", "E-")))
    ax.grid(which="major", color="#9aa7b5", lw=0.8)
    ax.grid(which="minor", color="#d5dce4", lw=0.5)
    ax.set_facecolor("#ffffff")
    ax.tick_params(labelsize=9, colors="#333333")
    for sp in ax.spines.values():
        sp.set_color("#7a8794")
    ax.set_title(title, fontsize=15, color="#0a2fb8", fontweight="bold", pad=10)

    if has_table:
        tr = series[0]
        tax = fig.add_axes([plot_w + 0.11, plot_b, 0.86 - plot_w - 0.05, plot_h])
        tax.axis("off")
        rows = [[tau_label(t), f"{a:.2E}"] for t, a in tr.table]
        tb = tax.table(cellText=rows, colLabels=["Tau", "Sigma(Tau)"], loc="upper center",
                       cellLoc="left", colLoc="left")
        tb.auto_set_font_size(False)
        tb.set_fontsize(8.5)
        for (r, c), cell in tb.get_celld().items():
            cell.set_edgecolor("#ffffff")
            cell.set_height(min(1.0 / (len(rows) + 1), 0.055))
            if r == 0:
                cell.set_facecolor("#c9d6e8")
                cell.set_text_props(fontweight="bold")
            else:
                cell.set_facecolor("#e8eef6" if r % 2 else "#d8e2ef")
                cell.set_text_props(color=tr.color)

    lax = fig.add_axes([0.08, 0.15 / fig_h, 0.86, legend_h])
    lax.axis("off")
    rows = [[s.name, s.notes, at_1s(s), s.instrument] for s in series]
    lt = lax.table(cellText=rows, colLabels=["Trace", "Notes", "ADEV at 1s", "Instrument"],
                   bbox=[0, 0, 1, 1], cellLoc="left", colLoc="center",
                   colWidths=[0.33, 0.29, 0.11, 0.27])
    lt.auto_set_font_size(False)
    lt.set_fontsize(8.5)
    for (r, c), cell in lt.get_celld().items():
        cell.set_edgecolor("#7a8794")
        cell.set_linewidth(0.5)
        if r == 0:
            cell.set_text_props(fontweight="bold", color="#c8102e" if c == 2 else "#111111")
            cell.set_facecolor("#ffffff")
        else:
            s = series[r - 1]
            cell.set_text_props(color=s.color, fontweight="bold" if s.band is not None else "normal")
            cell.set_facecolor("#f4f7fb")

    out.parent.mkdir(parents=True, exist_ok=True)
    written = []
    for fmt in formats:
        p = out.with_suffix("." + fmt)
        fig.savefig(p, format=fmt, facecolor="#ffffff", dpi=dpi)
        written.append(p)
    plt.close(fig)
    return written


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*", type=Path, help="BPS log(s) for the current trace")
    ap.add_argument("--ref", action="append", default=[],
                    help="reference to include (substring of file name or trace); repeatable. "
                         "Default: all. 'none' for no references")
    ap.add_argument("--refs", choices=["all", "none"], help="shorthand for all / no references")
    ap.add_argument("--exclude", action="append", default=[],
                    help="drop references matching this substring (e.g. pair, floor); repeatable")
    ap.add_argument("--l1", action="append", default=[], metavar="LOG:CH",
                    help="trace from L1 phase_us on channel CH (runs without PPSDIFF); repeatable")
    ap.add_argument("--label", action="append", default=[],
                    help="legend name for each log trace (repeatable)")
    ap.add_argument("--list", action="store_true", help="list references and exit")
    ap.add_argument("-o", "--out", type=Path, default=HERE / "out" / "adev_chart")
    ap.add_argument("--format", default="svg,png", help="comma list: svg,png,pdf")
    ap.add_argument("--title", default="Allan Deviation σy(τ)")
    ap.add_argument("--dpi", type=int, default=220, help="PNG resolution (default 220)")
    args = ap.parse_args()

    if args.list:
        for i, p in enumerate(all_refs()):
            meta, t, a = read_ref(p)
            print(f"{p.stem:32s} {ref_kind(p, meta['Trace']):6s} {meta['Trace']:46s} "
              f"tau {t.min():g}..{t.max():g} s")
        return

    pats = [args.refs] if args.refs else args.ref
    series: list[Series] = []
    for k, log in enumerate(args.logs):
        lbl = args.label[k] if k < len(args.label) else None
        s = trace_from_log(log, lbl)
        if k:
            s.color = REF_COLORS[-1 - k]
            s.width = 1.9
            s.style = "--" if k == 2 else "-."
        series.append(s)
    for k, spec in enumerate(args.l1):
        lbl = args.label[len(args.logs) + k] if len(args.logs) + k < len(args.label) else None
        s = trace_from_l1(spec, lbl)
        if series:
            s.color = REF_COLORS[-1 - len(series)]
        series.append(s)
    for i, p in pick_refs(pats, args.exclude):
        meta, t, a = read_ref(p)
        kind = ref_kind(p, meta["Trace"])
        series.append(Series(
            name=meta["Trace"],
            taus=t,
            adev=a,
            color=REF_COLORS[i % len(REF_COLORS)],
            notes=meta.get("Notes", ""),
            instrument=meta.get("Instrument", ""),
            style=KIND_STYLE[kind],
            width=1.9 if kind == "pair" else 1.6,
        ))
    if not series:
        raise SystemExit("nothing to plot")
    for p in draw(series, args.out, args.format.split(","), args.title, args.dpi):
        print("wrote", p)


if __name__ == "__main__":
    main()
