"""What each plot in the replay viewer means, and how a healthy run differs from a failing one.

Sources: docs/dev/realism/realism_viz.md ("Plots": panel names, units, solid / dashed / dotted / band meanings),
modular_uav/viz/replay/app.js (PANELS: exact titles and keys), modular_uav/viz/export.py (_series: track_cm is
|CoM - target|, est_cm the worst module's |estimate - truth|, rpm_* the commanded rotor speed in krpm,
aero_*_pct the air's force as % of each module's weight), docs/results.md ("The plots": --plot, --live_plot) and
modular_uav/viz/diff.py (sim: both writes diff_<scenario>.png).
The curves are the real series of two recorded runs (MuJoCo, realism: full, seed 0), sampled at 5 Hz from
replay.json["series"] of results/gallery/full/runs/mujoco/box_3x3_base (passes) and .../dodeca_tetradeca_base
(fails: no snap, peak error 58 cm, air force on the worst module about 100 % of its weight near 7 s).
The samples start one frame in (t = 1/30 s), which skips a one-frame command dip at t = 3.0 s in both runs.
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, BG, FONT, INK, MODULE, MUTED, THRUST, caption, hold, label, pace, source_note,
                   swap_caption, time_left, title)

MONO = "DejaVu Sans Mono"

PASS = {
    "t": np.array([0.03, 0.23, 0.43, 0.63, 0.83, 1.03, 1.23, 1.43, 1.63, 1.83, 2.03, 2.23, 2.43, 2.63, 2.83, 3.03, 3.23, 3.43, 3.63, 3.83, 4.03, 4.23, 4.43, 4.63, 4.83, 5.03, 5.23, 5.43, 5.63, 5.83, 6.03, 6.23, 6.43, 6.63, 6.83, 7.03, 7.23, 7.43, 7.63, 7.83, 8.03, 8.23, 8.43, 8.63, 8.83, 9.03, 9.23, 9.43, 9.63, 9.83, 10.03, 10.23, 10.43, 10.63, 10.83, 11.03, 11.23, 11.43, 11.63, 11.83, 12.03, 12.23, 12.43, 12.63, 12.83, 13.03, 13.23]),
    "z": np.array([0.03, 0.04, 0.12, 0.22, 0.31, 0.38, 0.45, 0.51, 0.58, 0.64, 0.7, 0.76, 0.83, 0.89, 0.95, 1.02, 1.04, 1.03, 1.02, 1.0, 1.0, 0.99, 0.99, 0.99, 0.99, 1.0, 1.0, 1.0, 0.99, 0.99, 0.99, 0.99, 0.98, 0.97, 0.97, 0.96, 0.96, 0.96, 0.96, 0.97, 0.97, 0.97, 0.98, 0.98, 0.98, 0.98, 0.98, 0.97, 0.94, 0.9, 0.85, 0.79, 0.73, 0.66, 0.59, 0.51, 0.44, 0.36, 0.29, 0.21, 0.14, 0.07, 0.03, 0.03, 0.03, 0.03, 0.03]),
    "zt": np.array([0.04, 0.11, 0.17, 0.23, 0.3, 0.36, 0.43, 0.49, 0.56, 0.62, 0.69, 0.75, 0.82, 0.88, 0.95, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.99, 0.93, 0.87, 0.81, 0.75, 0.69, 0.63, 0.57, 0.51, 0.45, 0.39, 0.33, 0.27, 0.21, 0.15, 0.09, 0.03, -0.0, 0.0, 0.0, 0.0, -0.0]),
    "err": np.array([1.6, 6.6, 4.9, 1.7, 0.7, 1.8, 2.1, 2.1, 1.9, 1.6, 1.3, 1.1, 1.0, 0.8, 0.7, 1.6, 3.9, 3.0, 1.6, 0.4, 0.3, 0.6, 0.7, 0.7, 0.6, 0.5, 0.4, 0.5, 0.6, 0.7, 0.7, 1.0, 2.0, 2.9, 3.5, 3.8, 4.0, 4.0, 3.7, 3.5, 3.2, 2.9, 2.6, 2.3, 2.0, 0.9, 5.0, 9.7, 13.2, 15.4, 16.3, 16.3, 15.8, 14.8, 13.5, 12.2, 10.7, 9.1, 7.6, 6.1, 4.7, 3.9, 2.5, 2.6, 2.6, 2.6, 2.6]),
    "est": np.array([0.3, 0.9, 1.2, 1.1, 0.9, 0.8, 0.7, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.3, 0.3, 0.3, 0.2, 0.2, 0.2, 0.2, 0.2, 0.1, 0.1, 0.2, 0.2, 0.2, 0.1, 0.5, 0.2, 0.2, 0.2, 0.2, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.2, 0.3, 0.4, 0.6, 0.7, 0.7, 0.8, 0.8, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.2, 0.2, 0.1, 0.1, 0.1]),
    "rmean": np.array([19.8, 16.2, 15.4, 15.2, 15.3, 15.4, 15.4, 15.4, 15.5, 15.5, 15.5, 15.5, 15.5, 15.5, 15.5, 12.9, 15.0, 15.3, 15.4, 15.4, 15.4, 15.3, 15.3, 15.3, 15.3, 15.3, 15.3, 15.4, 15.4, 15.5, 15.4, 15.6, 15.6, 15.7, 15.7, 15.7, 15.7, 15.6, 15.6, 15.7, 15.6, 15.6, 15.6, 15.7, 15.7, 15.6, 15.4, 15.4, 15.4, 15.4, 15.4, 15.4, 15.5, 15.5, 15.5, 15.5, 15.5, 15.5, 15.5, 15.5, 15.5, 15.4, 0.0, 0.0, 0.0, 0.0, 0.0]),
    "rmin": np.array([19.5, 14.3, 14.0, 13.5, 14.1, 14.4, 13.9, 14.1, 14.0, 14.0, 13.9, 14.2, 14.1, 14.1, 13.9, 11.6, 13.5, 14.0, 13.9, 13.7, 13.8, 13.7, 13.8, 13.8, 13.9, 13.7, 14.0, 14.1, 14.1, 13.8, 14.5, 14.6, 15.5, 15.4, 15.4, 15.4, 15.3, 15.2, 15.4, 15.3, 15.1, 15.5, 15.5, 15.3, 15.3, 15.4, 15.0, 15.1, 15.0, 15.2, 15.1, 15.1, 15.2, 15.3, 15.2, 15.1, 15.2, 15.3, 15.2, 15.0, 15.1, 15.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    "rmax": np.array([20.1, 18.0, 16.7, 16.3, 16.5, 16.6, 16.5, 16.7, 16.5, 17.0, 16.6, 16.6, 16.9, 16.7, 16.5, 14.3, 16.2, 16.5, 16.6, 16.6, 16.6, 16.8, 16.4, 16.6, 16.6, 16.5, 16.5, 16.7, 16.8, 16.5, 16.2, 16.5, 15.8, 15.9, 15.9, 15.9, 16.0, 16.1, 15.9, 16.0, 16.1, 15.8, 15.8, 16.0, 16.0, 15.8, 15.8, 15.7, 15.7, 15.6, 15.8, 15.7, 15.8, 15.7, 15.7, 15.8, 15.8, 15.7, 15.9, 16.0, 15.9, 15.6, 0.0, 0.0, 0.0, 0.0, 0.0]),
    "amax": np.array([4.4, 14.6, 2.6, 3.3, 3.7, 3.5, 2.6, 3.4, 3.9, 4.1, 4.0, 4.0, 4.0, 4.1, 3.6, 3.0, 1.2, 1.2, 1.8, 1.7, 1.5, 1.3, 1.6, 1.6, 1.7, 1.6, 2.2, 2.8, 3.4, 3.4, 7.4, 7.5, 6.5, 7.9, 7.6, 7.8, 9.1, 8.0, 9.3, 7.3, 8.0, 9.3, 11.2, 9.1, 9.3, 9.8, 8.5, 8.8, 7.7, 7.1, 9.4, 7.0, 7.4, 6.3, 9.3, 8.6, 7.6, 7.7, 9.2, 5.6, 5.5, 4.1, 12.1, 1.8, 0.7, 0.4, 0.3]),
    "amean": np.array([4.1, 12.3, 1.4, 2.7, 3.1, 2.8, 2.1, 3.0, 3.2, 3.7, 3.2, 2.9, 3.4, 3.4, 2.9, 2.5, 0.7, 0.9, 0.9, 1.1, 1.0, 0.9, 1.1, 1.1, 1.3, 1.2, 1.5, 2.0, 2.7, 2.8, 2.7, 5.0, 4.9, 4.7, 4.4, 5.1, 5.2, 4.9, 5.5, 6.1, 4.7, 6.0, 6.0, 5.9, 6.1, 6.5, 5.9, 5.4, 5.1, 5.0, 4.5, 4.6, 4.6, 3.6, 3.5, 3.9, 4.3, 4.1, 3.6, 3.5, 2.7, 2.2, 8.4, 1.3, 0.5, 0.3, 0.2]),
}
FAIL = {
    "t": np.array([0.03, 0.23, 0.43, 0.63, 0.83, 1.03, 1.23, 1.43, 1.63, 1.83, 2.03, 2.23, 2.43, 2.63, 2.83, 3.03, 3.23, 3.43, 3.63, 3.83, 4.03, 4.23, 4.43, 4.63, 4.83, 5.03, 5.23, 5.43, 5.63, 5.83, 6.03, 6.23, 6.43, 6.63, 6.83, 7.03, 7.23, 7.43, 7.63, 7.83, 8.03, 8.23, 8.43, 8.63, 8.83, 9.03, 9.23, 9.43, 9.63, 9.83, 10.03, 10.23, 10.43, 10.63, 10.83, 11.03, 11.23, 11.43, 11.63, 11.83]),
    "z": np.array([0.08, 0.09, 0.15, 0.24, 0.33, 0.41, 0.48, 0.55, 0.61, 0.67, 0.73, 0.78, 0.84, 0.9, 0.95, 1.01, 1.03, 1.02, 1.0, 0.99, 0.99, 0.98, 0.98, 0.98, 0.98, 0.98, 0.98, 0.97, 0.97, 0.96, 0.96, 0.96, 0.96, 0.96, 0.96, 0.95, 0.93, 0.93, 0.94, 0.94, 0.94, 0.95, 0.97, 1.0, 1.0, 0.99, 1.0, 1.02, 1.02, 1.0, 0.94, 0.87, 0.79, 0.63, 0.5, 0.49, 0.47, 0.46, 0.45, 0.5]),
    "zt": np.array([0.1, 0.16, 0.22, 0.28, 0.34, 0.4, 0.46, 0.52, 0.59, 0.65, 0.71, 0.77, 0.83, 0.89, 0.95, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]),
    "err": np.array([1.5, 7.1, 7.6, 4.6, 1.6, 0.8, 1.8, 2.3, 2.4, 2.2, 1.9, 1.6, 1.3, 0.9, 0.4, 1.0, 2.7, 1.5, 0.3, 0.6, 1.2, 1.6, 1.7, 1.9, 2.0, 2.1, 2.3, 2.6, 3.1, 3.9, 4.4, 4.4, 4.3, 4.3, 4.5, 5.6, 7.2, 7.0, 6.0, 5.9, 5.6, 5.1, 3.0, 2.6, 0.9, 6.3, 6.9, 4.3, 5.1, 3.8, 6.7, 14.8, 21.2, 39.7, 57.0, 58.2, 57.6, 56.6, 56.6, 51.9]),
    "est": np.array([0.3, 0.7, 1.4, 1.4, 1.2, 0.9, 0.8, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.8, 0.2, 0.4, 0.4, 0.2, 0.2, 0.2, 0.1, 0.1, 0.1, 0.2, 0.1, 0.1, 0.2, 0.2, 0.2, 0.1, 0.2, 0.2, 0.3, 1.2, 1.7, 0.9, 2.2, 2.1, 1.4, 1.1, 1.1, 2.7, 2.6, 1.8, 1.6, 1.9, 1.5, 1.7, 2.8, 1.5, 2.6, 6.7, 8.4, 10.9, 9.8, 9.0, 7.5, 4.6]),
    "rmean": np.array([19.8, 17.0, 16.0, 15.5, 15.4, 15.5, 15.5, 15.5, 15.6, 15.6, 15.6, 15.6, 15.6, 15.7, 15.8, 13.4, 15.4, 15.7, 15.7, 15.8, 15.8, 15.8, 15.8, 15.9, 16.0, 16.0, 16.1, 16.3, 16.5, 16.6, 16.6, 16.7, 16.7, 16.8, 17.0, 17.5, 17.4, 17.1, 17.6, 17.1, 16.3, 16.5, 16.8, 16.0, 16.6, 17.2, 16.6, 16.3, 17.0, 15.2, 16.4, 16.2, 14.8, 14.8, 13.3, 12.7, 14.5, 14.6, 14.5, 13.4]),
    "rmin": np.array([18.2, 14.1, 15.0, 13.8, 14.0, 14.2, 13.9, 14.1, 14.2, 14.1, 14.3, 14.1, 13.9, 14.0, 13.9, 8.0, 13.3, 14.0, 14.2, 14.3, 13.8, 14.5, 13.9, 13.7, 13.8, 13.5, 12.9, 14.1, 13.9, 14.1, 14.3, 14.0, 14.1, 13.7, 12.8, 13.9, 12.9, 9.7, 13.8, 14.2, 0.0, 0.0, 0.0, 0.0, 0.0, 7.0, 8.0, 7.6, 11.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    "rmax": np.array([21.1, 20.5, 17.7, 17.5, 17.3, 17.4, 16.9, 17.7, 17.1, 17.5, 17.5, 17.1, 17.3, 17.5, 17.6, 15.9, 16.9, 17.0, 17.3, 17.0, 17.4, 17.5, 17.5, 17.5, 17.5, 17.6, 18.0, 18.6, 19.1, 19.4, 19.6, 19.8, 21.3, 21.6, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9, 22.9]),
    "amax": np.array([1.2, 2.4, 5.4, 5.3, 5.8, 6.2, 5.0, 5.2, 6.0, 6.9, 5.6, 5.8, 6.5, 12.6, 9.0, 11.6, 15.7, 6.5, 7.7, 8.6, 10.4, 11.4, 13.6, 15.5, 15.6, 15.7, 21.7, 21.3, 31.1, 35.1, 35.1, 35.0, 41.6, 40.5, 57.6, 97.9, 47.6, 49.9, 92.9, 74.3, 66.4, 32.3, 52.4, 54.4, 77.7, 32.4, 37.6, 43.1, 43.1, 60.5, 41.5, 51.8, 46.6, 51.7, 32.5, 19.2, 11.0, 29.9, 19.8, 32.2]),
    "amean": np.array([1.1, 1.6, 3.9, 4.5, 5.1, 4.5, 4.0, 4.2, 4.7, 5.2, 4.8, 4.4, 5.4, 6.4, 6.2, 7.1, 5.4, 3.6, 4.7, 6.0, 6.2, 6.8, 8.2, 8.6, 8.7, 9.8, 11.7, 13.0, 17.6, 18.0, 17.4, 18.3, 20.7, 20.5, 27.4, 29.4, 25.3, 23.2, 31.7, 26.7, 18.6, 15.0, 23.6, 21.9, 23.0, 10.9, 15.5, 16.9, 23.0, 27.0, 21.5, 22.1, 26.5, 25.2, 11.2, 7.1, 5.4, 6.2, 6.1, 7.6]),
}

PHASES = [("approach", 0.0, 6.0), ("hover", 6.0, 9.0), ("land", 9.0, 12.41)]   # box_3x3_base, s
SNAP_T = 6.0


def mono(text, color=AIR, scale=0.32):
    return Text(text, font=MONO, color=color).scale(scale)


def axes(ymax, ystep, x_len=5.25, y_len=2.5):
    decimals = len(f"{ystep:g}".partition(".")[2])
    ax = Axes(x_range=[0, 14, 2], y_range=[0, ymax, ystep], x_length=x_len, y_length=y_len, tips=False,
              axis_config={"color": MUTED, "stroke_width": 1.5, "include_ticks": True, "tick_size": 0.04},
              y_axis_config={"include_numbers": True, "font_size": 20, "decimal_number_config": {"num_decimal_places": decimals}},
              x_axis_config={"include_numbers": True, "font_size": 20, "numbers_to_include": [0, 4, 8, 12]})
    for n in ax.get_x_axis().numbers.submobjects + ax.get_y_axis().numbers.submobjects:
        n.set_color(MUTED)
    return ax


def curve(ax, t, y, color, style="solid", width=3):
    pts = [ax.c2p(a, b) for a, b in zip(t, y)]
    line = VMobject(color=color, stroke_width=width).set_points_as_corners(pts)
    if style == "dashed":
        return DashedVMobject(line, num_dashes=60, dashed_ratio=0.55)
    if style == "dotted":
        return DashedVMobject(line, num_dashes=110, dashed_ratio=0.3)
    return line


def band(ax, t, lo, hi, color):
    pts = [ax.c2p(a, b) for a, b in zip(t, hi)] + [ax.c2p(a, b) for a, b in zip(t[::-1], lo[::-1])]
    return Polygon(*pts, stroke_width=0, fill_color=color, fill_opacity=0.28)


def pair(ymax, ystep, unit):
    """Two plots side by side: the passing run on the left, the failing one on the right."""
    a, b = axes(ymax, ystep), axes(ymax, ystep)
    VGroup(a, b).arrange(RIGHT, buff=1.3).move_to([0.05, 0.55, 0])
    ta = label("Box 3x3: passes", INK, 0.36).next_to(a, UP, buff=0.18)
    tb = label("Tetradeca: fails", ALERT, 0.36).next_to(b, UP, buff=0.18)
    xs = VGroup(label("time, s", MUTED, 0.28).next_to(a.x_axis, DOWN, buff=0.34).align_to(a.x_axis, RIGHT),
                label("time, s", MUTED, 0.28).next_to(b.x_axis, DOWN, buff=0.34).align_to(b.x_axis, RIGHT))
    us = VGroup(label(unit, MUTED, 0.28).next_to(a.y_axis, UP, buff=0.1),
                label(unit, MUTED, 0.28).next_to(b.y_axis, UP, buff=0.1))
    return a, b, VGroup(ta, tb, xs, us)


def heading(text):
    return Text(text, font=FONT, color=INK, weight="SEMIBOLD").scale(0.5).move_to([0, 2.95, 0])


def key(items):
    """A legend line: (style, colour, words) entries."""
    g = VGroup()
    for style, color, words in items:
        if style == "band":
            sw = Rectangle(width=0.5, height=0.16, stroke_width=0, fill_color=color, fill_opacity=0.4)
        else:
            ln = Line(LEFT * 0.25, RIGHT * 0.25, color=color, stroke_width=3)
            sw = DashedVMobject(ln, num_dashes=3 if style == "dashed" else 6, dashed_ratio=0.5 if style == "dashed" else 0.3) \
                if style != "solid" else ln
        g.add(VGroup(sw, label(words, INK, 0.32)).arrange(RIGHT, buff=0.15))
    return g.arrange(RIGHT, buff=0.6).move_to([0, -2.15, 0])


SCENE = "PlotsExplained"
# the viewer's plot column (right ~24 % of a 1920-px page, rendered at scale 2): top two and bottom two panels
CLIPS = [
    ("plots-explained_pass.mp4",
     "The real plot column of the passing run. The height follows its target and the error stays small.", "iw*0.24:ih*0.43:iw*0.76:ih*0.081"),
    ("plots-explained_fail.mp4",
     "The failing run. Its height sags near the end and the position error jumps to about 58 cm.", "iw*0.24:ih*0.43:iw*0.76:ih*0.081"),
    ("plots-explained_fail.mp4",
     "In the same run, the rotor band spreads and the air pushes on one module about as hard as its weight.", "iw*0.24:ih*0.43:iw*0.76:ih*0.512"),
]


class PlotsExplained(Scene):
    def plot_section(self, head, ymax, ystep, unit, keys, draw, captions):
        """One plot: heading, two axes, the key, the curves (draw(ax, run) -> mobjects) and its captions."""
        h = heading(head)
        a, b, deco = pair(ymax, ystep, unit)
        k = key(keys)
        cap = swap_caption(self, None, captions[0])
        self.play(FadeIn(h, shift=DOWN * 0.1), Create(a), Create(b), FadeIn(deco))
        self.play(FadeIn(k))
        ca, cb = draw(a, PASS), draw(b, FAIL)
        self.play(*[Create(m) if not isinstance(m, Polygon) else FadeIn(m) for m in ca], run_time=2.5, rate_func=linear)
        for c in captions[1:-1]:
            hold(self)
            cap = swap_caption(self, cap, c)
        hold(self)
        self.play(*[Create(m) if not isinstance(m, Polygon) else FadeIn(m) for m in cb], run_time=2.5, rate_func=linear)
        cap = swap_caption(self, cap, captions[-1])
        hold(self, 0.8)
        self.play(*[FadeOut(m) for m in (h, a, b, deco, k, cap, *ca, *cb)])

    def construct(self):
        # 1. Title
        head = title("Reading the plots", "What each plot shows, and how a good run differs from a failing one")
        pace(self, "Reading the plots: what each plot shows, and how a good run differs from a failing one.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 2. The plot column
        cap = swap_caption(self, None, "The replay viewer stacks four plots on the right of the 3-D view.")
        names = ["Height, m", "Position error, cm", "Rotor command, krpm", "Air's force on a module, % of its weight"]
        col = VGroup()
        for i, nm in enumerate(names):
            box = Rectangle(width=5.4, height=1.12, color=MUTED, stroke_width=1.2)
            t = label(nm, INK, 0.3).next_to(box.get_corner(UL), DR, buff=0.08)
            col.add(VGroup(box, t))
        col.arrange(DOWN, buff=0.12).move_to([1.6, 0.15, 0])
        x0, x1 = col.get_left()[0] + 0.15, col.get_right()[0] - 0.15
        tx = lambda s: x0 + (x1 - x0) * s / 14.0
        series = [(PASS["z"], 1.1), (PASS["err"], 18), (PASS["rmean"], 22), (PASS["amax"], 16)]
        lines = VGroup()
        for (ys, top), panel in zip(series, col):
            box = panel[0]
            yb, yt = box.get_bottom()[1] + 0.1, box.get_top()[1] - 0.32
            pts = [[tx(t), yb + (yt - yb) * min(v, top) / top, 0] for t, v in zip(PASS["t"], ys)]
            lines.add(VMobject(color=AIR, stroke_width=2.5).set_points_as_corners(pts))
        sketch = VGroup(Rectangle(width=4.6, height=4.9, color=MUTED, stroke_width=1.2), label("3-D view", MUTED, 0.3))
        sketch[1].move_to(sketch[0])
        sketch.next_to(col, LEFT, buff=0.2)
        self.play(FadeIn(sketch), LaggedStart(*[FadeIn(p) for p in col], lag_ratio=0.2))
        self.play(*[Create(l) for l in lines], run_time=2)
        hold(self)
        cap = swap_caption(self, cap, "All four share the replay's timeline, from the start of the run on the left to the end on the right.")
        hold(self)
        # phase bands and the snap event
        bands = VGroup()
        for i, (nm, t0, t1) in enumerate(PHASES):
            r = Rectangle(width=tx(t1) - tx(t0), height=col.height, stroke_width=0, fill_color=MUTED,
                          fill_opacity=0.10 if i % 2 == 0 else 0.20).move_to([(tx(t0) + tx(t1)) / 2, col.get_center()[1], 0])
            bands.add(r)
        btags = VGroup(*[label(nm, MUTED, 0.28).next_to(bands[i], UP, buff=0.06) for i, (nm, _, _) in enumerate(PHASES)])
        snap = DashedLine([tx(SNAP_T), col.get_bottom()[1], 0], [tx(SNAP_T), col.get_top()[1], 0], color=INK,
                          stroke_width=2, dash_length=0.08)
        cap = swap_caption(self, cap, "Shaded bands are the phases of the flight. A dashed line marks an event, such as the moment the modules snap together.")
        self.play(FadeIn(bands), FadeIn(btags), Create(snap))
        self.bring_to_front(lines)
        hold(self)
        # playhead and the read-out
        ph = ValueTracker(2.0)
        head_line = always_redraw(lambda: Line([tx(ph.get_value()), col.get_bottom()[1], 0],
                                               [tx(ph.get_value()), col.get_top()[1], 0], color=THRUST, stroke_width=2.5))

        def readout():
            k = int(np.clip(np.searchsorted(PASS["t"], ph.get_value()), 0, len(PASS["t"]) - 1))
            return label(f"{PASS['z'][k]:.2f}", THRUST, 0.32).next_to(col[0][0].get_corner(UR), DL, buff=0.08)

        rd = always_redraw(readout)
        cap = swap_caption(self, cap, "The number at the top of a plot is its value at the playhead. Click or drag on a plot to jump in time.")
        self.add(head_line, rd)
        self.play(ph.animate.set_value(11.0), run_time=max(4, time_left(self)), rate_func=smooth)
        self.remove(head_line, rd)
        self.play(*[FadeOut(m) for m in (col, lines, sketch, bands, btags, snap, cap)])

        # 3. Height
        def draw_height(ax, r):
            return [curve(ax, r["t"], r["zt"], MUTED, "dashed"), curve(ax, r["t"], r["z"], AIR)]

        self.plot_section(
            "Height", 1.2, 0.5, "m",
            [("solid", AIR, "assembly centre"), ("dashed", MUTED, "target")], draw_height,
            ["Height shows how high the centre of the assembly is, with its target as a dashed line.",
             "The failing stack holds 1 m for a while, then sinks to about half a metre near the end."])

        # 4. Position error
        def draw_error(ax, r):
            return [curve(ax, r["t"], r["est"], MUTED, "dotted"), curve(ax, r["t"], np.minimum(r["err"], 60), AIR)]

        self.plot_section(
            "Position error", 60, 20, "cm",
            [("solid", AIR, "centre to target"), ("dotted", MUTED, "estimate to truth, worst module")], draw_error,
            ["Position error is the distance from the assembly's centre to its target, in centimetres.",
             "The dotted line shows how far the worst module's own estimate of its position is from the truth.",
             "The failing run's error jumps to almost 60 cm, and one module's estimate is off by up to 11 cm."])

        # 5. Rotor command
        def draw_rotor(ax, r):
            return [band(ax, r["t"], r["rmin"], r["rmax"], THRUST), curve(ax, r["t"], r["rmean"], THRUST)]

        self.plot_section(
            "Rotor command", 25, 5, "krpm",
            [("solid", THRUST, "mean over all rotors"), ("band", THRUST, "slowest to fastest rotor")], draw_rotor,
            ["Rotor command is the speed the controller asks of the rotors, in thousands of turns per minute.",
             "In the failing run the band spreads: some rotors are switched off while the highest command levels off near 23,000 rpm."])

        # 6. Air's force on a module
        def draw_air(ax, r):
            return [curve(ax, r["t"], r["amean"], AIR, "dashed"), curve(ax, r["t"], r["amax"], AIR)]

        self.plot_section(
            "Air's force on a module", 100, 25, "% of its weight",
            [("solid", AIR, "module that feels it most"), ("dashed", AIR, "mean over modules")], draw_air,
            ["This plot shows how hard the air pushes on a module, beyond what its own rotors give, as a share of its weight.",
             "In the failing run, jets from the modules above push one module about as hard as its own weight."])

        # 8. Recap
        lines = [
            "Compare height and position against their targets.",
            "Look for diverging rotor commands and large air forces.",
            "Use the phase bands to check what happened first.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28).move_to([0, 0.3, 0])
        for mob, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(mob, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/results.md and docs/dev/realism/realism_viz.md, section Plots. Next: the real plots.")
        self.play(FadeIn(src))
        self.wait(2.5)
