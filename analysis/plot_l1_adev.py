"""Two-panel ADEV figure for adev_l1_runs.py (matplotlib, light theme)."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent

# Validated categorical slots 1-2 (light) + recessive ink/grid.
SERIES = ["#2a78d6", "#eb6834"]
SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK_2 = "#52514e"
MUTED = "#8a8984"
GRID = "#e4e3df"
REF = "#8a8984"
REF_CSV = HERE / "ref" / "tcxo_freerun_ch7-sm-1794804817.csv"


def load_ref(path: Path) -> list[tuple[float, float]]:
    pts = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        t, a = line.split(",")[:2]
        pts.append((float(t), float(a) * 1e9))
    return pts


def _style(ax, title: str, subtitle: str) -> None:
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_facecolor(SURFACE)
    ax.grid(True, which="major", color=GRID, linewidth=0.8)
    ax.grid(True, which="minor", color=GRID, linewidth=0.4, alpha=0.6)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=INK_2, which="both", labelsize=9)
    ax.set_xlabel("Averaging time τ (s)", color=INK_2, fontsize=10)
    ax.set_title(title, loc="left", color=INK, fontsize=12, fontweight="bold", pad=22)
    ax.text(0, 1.015, subtitle, transform=ax.transAxes, color=INK_2, fontsize=9, va="bottom")


def _series(ax, curve, color: str, label: str, direct: bool = True) -> None:
    t = [c[0] for c in curve]
    a = [c[1] for c in curve]
    lo = [c[2] for c in curve]
    hi = [c[3] for c in curve]
    ax.fill_between(t, lo, hi, color=color, alpha=0.15, linewidth=0)
    ax.plot(t, a, color=color, linewidth=2, label=label, solid_capstyle="round")
    ax.plot(t, a, "o", color=color, markersize=4.5, markeredgecolor=SURFACE, markeredgewidth=1.5)
    if not direct:
        return
    # Direct label at the right end (text in ink, the dot carries identity).
    ax.annotate(
        label,
        (t[-1], a[-1]),
        xytext=(6, 0),
        textcoords="offset points",
        va="center",
        color=INK,
        fontsize=9,
    )


def plot(results: dict, stem: Path) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.6), sharey=True, facecolor=SURFACE)
    labels = list(results)
    hrs = {k: results[k]["n"] / 3600 for k in labels}

    ax = axes[0]
    _style(
        ax,
        "Disciplined clock vs station",
        "In-loop L1 residual (station L1-Detail time − steered timebase)",
    )
    for i, k in enumerate(labels):
        # The two in-loop curves coincide; the legend names them.
        _series(ax, results[k]["adev_res"], SERIES[i], f"{k} ({hrs[k]:.1f} h)", direct=False)
    ax.text(
        0.98, 0.97, "Ch 14 and Ch 31 overlap", transform=ax.transAxes,
        ha="right", va="top", color=INK_2, fontsize=9,
    )
    ax.set_ylabel("Allan deviation (ppb)", color=INK_2, fontsize=10)

    ax = axes[1]
    _style(
        ax,
        "TCXO vs station",
        "Estimated from loop steering (f_mppb) + residual; valid well past τ_loop = 25 s",
    )
    ref = load_ref(REF_CSV)
    ax.plot(
        [p[0] for p in ref],
        [p[1] for p in ref],
        color=REF,
        linewidth=1.5,
        linestyle=(0, (4, 3)),
        label="Free-run TCXO vs GPSDO (ch 7, Nov 15)",
    )
    for i, k in enumerate(labels):
        _series(ax, results[k]["adev_tcxo"], SERIES[i], f"{k} ({hrs[k]:.1f} h)")
    ax.axvline(25, color=MUTED, linewidth=1, linestyle=":")
    ax.text(27, 40, "τ_loop 25 s", color=INK_2, fontsize=8, va="top")

    for ax in axes:
        ax.set_xlim(0.8, 3.5e4)
        ax.legend(frameon=False, fontsize=9, labelcolor=INK_2, loc="lower left")
    axes[0].set_ylim(1e-3, 60)

    fig.suptitle(
        "Austin ATSC 3.0 timing: Ch 14 (473 MHz) and Ch 31 (575 MHz), overnight runs Nov 20",
        x=0.01,
        ha="left",
        color=INK,
        fontsize=13,
        fontweight="bold",
    )
    fig.text(
        0.01,
        0.005,
        "No external reference in these runs (no +PPSDIFF). Ch 31: longest clean stretch "
        "(11 phase events / gaps excluded, 10 min settle each side). Bands: 68% confidence.",
        color=MUTED,
        fontsize=8,
    )
    fig.tight_layout(rect=(0, 0.03, 1, 0.95))
    for ext in ("png", "svg"):
        fig.savefig(f"{stem}_adev.{ext}", dpi=150, facecolor=SURFACE)
    plt.close(fig)
