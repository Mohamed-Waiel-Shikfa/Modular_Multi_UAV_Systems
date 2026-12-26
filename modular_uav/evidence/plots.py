"""Figures of the evidence harness (scorecard, ablation): static PNGs for docs and slides (matplotlib, Agg).

Colour by job (dataviz reference palette, validated): categorical slots in fixed order (blue #2a78d6 = full
noise / leave-one-out, orange #eb6834 = physics only / add-one-in); sequential = one blue ramp light -> dark;
status good/critical only with a PASS/FAIL text label, never colour alone. Thin marks, recessive grid, text in
ink colours (never the series colour), one y axis per panel, legend whenever two series share a panel.
"""
import math

import numpy as np

SURFACE, INK, INK2, GRID, BAND = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df", "#d9d8d3"
SERIES = ("#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948")
RAMP = ("#fcfcfb", "#cde2fb", "#9ec5f4", "#6da7ec", "#3987e5", "#256abf", "#184f95", "#0d366b")
GOOD, CRITICAL = "#0ca30c", "#d03b3b"


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "axes.edgecolor": INK2, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
        "text.color": INK, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
        "axes.spines.top": False, "axes.spines.right": False, "font.size": 10, "axes.titlesize": 11,
        "axes.titleweight": "bold", "axes.titlelocation": "left", "legend.frameon": False,
        "lines.linewidth": 2.0, "font.family": "DejaVu Sans"})
    return plt


def _xy(v):
    """(x, y, xlabel) from a series value: dict(x, y[, xlabel]), (x, y) pair, or y alone (x = sample index)."""
    if isinstance(v, dict):
        return np.asarray(v.get("x", np.arange(len(v["y"]))), float), np.asarray(v["y"], float), v.get("xlabel", "")
    if isinstance(v, (tuple, list)) and len(v) == 2 and np.ndim(v[0]) == 1 and len(v[0]) == len(v[1]) > 2:
        return np.asarray(v[0], float), np.asarray(v[1], float), ""
    y = np.asarray(v, float).ravel()
    return np.arange(y.size, dtype=float), y, "sample"


def series(row, path):
    """One panel per series of a scorecard entry (its bench or flight trace)."""
    plt = _plt()
    items = []
    for k, v in row["series"].items():
        try:
            items.append((k, _xy(v), v.get("window") if isinstance(v, dict) else None))
        except (TypeError, ValueError):      # a label among the series (e.g. the positioning source), not a trace
            continue
    items = [(k, xy, w) for k, xy, w in items if xy[1].size]
    if not items:
        return
    fig, axs = plt.subplots(len(items), 1, figsize=(7, 2.4 * len(items) + 0.6), squeeze=False)
    for ax, (name, (x, y, xl), window) in zip(axs[:, 0], items):
        if window:
            ax.axvspan(*window, color=BAND, alpha=0.7, lw=0)
        ax.plot(x, y, color=SERIES[0], lw=1.6 if y.size > 200 else 2.0, marker="o" if y.size <= 30 else None,
                ms=4)
        ax.set_title(name, fontsize=10, fontweight="normal", color=INK2)
        ax.set_xlabel(xl)
    state = {True: "PASS", False: "FAIL", None: "reported"}[row["pass"]]
    fig.suptitle(f"{row['name']}: {_num(row['value'])} {row['unit'] or ''} ({state}; band {row['band']})",
                 x=0.02, ha="left", fontweight="bold", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _num(v):
    return "-" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.3g}"


def scorecard(rows, path):
    """Every entry against its band: band = grey bar from 0 to 1 (band position = (value - lo) / (hi - lo)),
    measured = filled blue dot with its range over the runs, physics only = orange ring; PASS/FAIL beside each row."""
    plt = _plt()
    n = len(rows)
    fig, ax = plt.subplots(figsize=(9, 0.42 * n + 1.6))
    ax.grid(axis="y", visible=False)
    for i, r in enumerate(rows):
        y = n - 1 - i
        band = r["band"]
        ax.text(-1.05, y, r["name"], ha="right", va="center", fontsize=9, color=INK)
        if band is None or r["status"] != "measured":
            label = r["status"] if r["status"] != "measured" else f"{_num(r['value'])} {r['unit'] or ''} (no band)"
            ax.text(0.5, y, label, ha="center", va="center", fontsize=8.5, color=INK2, style="italic")
            continue
        lo, hi = band
        span = (hi - lo) or 1.0
        ax.barh(y, 1.0, left=0.0, height=0.5, color=BAND, edgecolor="none")
        ax.plot(np.clip([(r["low"] - lo) / span, (r["high"] - lo) / span], -0.95, 1.95), [y, y], color=SERIES[0], lw=2,
                solid_capstyle="round", zorder=3)
        for v, kw in ((r["physics_only"], dict(facecolor=SURFACE, edgecolor=SERIES[1], linewidth=2, s=70, zorder=3)),
                      (r["value"], dict(color=SERIES[0], s=55, zorder=4, edgecolors=SURFACE, linewidths=2))):
            if v is not None and math.isfinite(v):
                p = (v - lo) / span
                ax.scatter(np.clip(p, -0.95, 1.95), y, **kw)
                if p < -0.95 or p > 1.95:
                    ax.text(np.clip(p, -0.95, 1.95), y + 0.32, "off scale", fontsize=7, color=INK2, ha="center")
        ok = r["pass"]
        ax.text(2.05, y, f"{'PASS' if ok else 'FAIL'}  {_num(r['value'])} {r['unit'] or ''}", va="center",
                fontsize=8.5, color=GOOD if ok else CRITICAL, fontweight="bold")
    ax.set_xlim(-1, 2)
    ax.set_ylim(-0.8, n - 0.2)
    ax.set_yticks([])
    ax.set_xticks([-1, 0, 0.5, 1, 2], ["band lo - span", "band lo", "mid", "band hi", "band hi + span"])
    ax.axvline(0, color=INK2, lw=0.8)
    ax.axvline(1, color=INK2, lw=0.8)
    ax.scatter([], [], color=SERIES[0], s=55, label="measured (full realism): mean and range")
    ax.scatter([], [], facecolor=SURFACE, edgecolor=SERIES[1], linewidth=2, s=70, label="physics only (noise 0)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.06 - 0.5 / max(n, 1)), ncol=2, fontsize=9)
    ax.set_title("Realism scorecard: each entry against its published band (grey = inside)")
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def heatmap(effects, metrics, values, path, title):
    """effects x metrics matrix of normalised mean |delta| (sequential blue ramp, values written in cells)."""
    plt = _plt()
    from matplotlib.colors import LinearSegmentedColormap
    cmap = LinearSegmentedColormap.from_list("seq_blue", RAMP)
    V = np.array(values, float)
    vmax = np.nanmax(V) if np.isfinite(V).any() and np.nanmax(V) > 0 else 1.0
    fig, ax = plt.subplots(figsize=(1.0 * len(metrics) + 3.2, 0.42 * len(effects) + 1.8))
    ax.grid(False)
    im = ax.imshow(np.nan_to_num(V, nan=0.0), cmap=cmap, vmin=0, vmax=vmax, aspect="auto")
    for i in range(V.shape[0]):
        for j in range(V.shape[1]):
            v = V[i, j]
            ax.text(j, i, "-" if not np.isfinite(v) else f"{v:.2f}", ha="center", va="center", fontsize=8,
                    color=INK if not np.isfinite(v) or v < 0.55 * vmax else SURFACE)
    ax.set_xticks(range(len(metrics)), metrics, rotation=35, ha="right")
    ax.set_yticks(range(len(effects)), effects)
    cb = fig.colorbar(im, ax=ax, fraction=0.04, pad=0.02)
    cb.set_label("mean |delta| / metric scale")
    cb.outline.set_visible(False)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def ranked(rows, path, title):
    """Horizontal dot-and-whisker chart: composite score per effect, leave-one-out (blue) and add-one-in
    (orange), 95% CI whiskers; rows in ranking order (largest first)."""
    plt = _plt()
    n = len(rows)
    fig, ax = plt.subplots(figsize=(8, 0.45 * n + 1.6))
    ax.grid(axis="y", visible=False)
    for k, (design, color, dy, label) in enumerate((("loo", SERIES[0], 0.14, "leave one out (from full)"),
                                                    ("aoi", SERIES[1], -0.14, "add one in (from none)"))):
        first = True
        for i, r in enumerate(rows):
            c = r["composite"].get(design)
            if not c or c["mean"] is None or not math.isfinite(c["mean"]):
                continue
            y = n - 1 - i + dy
            lo, hi = c["ci95"]
            ax.plot([lo, hi], [y, y], color=color, lw=2, solid_capstyle="round")
            ax.scatter(c["mean"], y, color=color, s=50, zorder=3, edgecolors=SURFACE, linewidths=2,
                       label=label if first else None)
            first = False
    ax.set_yticks(range(n), [r["label"] for r in rows][::-1])
    ax.set_xlabel("composite effect: mean over metrics of |delta| / metric scale (95% CI over seeds x scenarios)")
    ax.set_xlim(left=0)
    ax.legend(loc="lower right", fontsize=9)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
