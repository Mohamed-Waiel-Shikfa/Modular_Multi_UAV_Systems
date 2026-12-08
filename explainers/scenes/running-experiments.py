"""Running experiments: from one flight to many.

High level only. Sources of every number, name and command:
- docs/experiments.md (gate, scorecard, ablation, studies; about half an hour on 16 threads; ablation about
  2,250 runs over 8 seeds and 5 scenarios), docs/scenarios.md (scenario files, world files),
  docs/realism.md ("Randomness": seed 0 by default; which scenarios fail under realism: full).
- docs/dev/realism/realism-evidence.md (gate discovery, 83 files; ablation design and seed pairing).
- the developer notes (realism gate counts): under realism: ideal all 75 docking scenarios pass on both simulators, under
  realism: full 63 of the 83 gate scenarios pass on each simulator.
- results/gallery/full/gate.md (main checkout, a realism: full gate): 126 / 166 runs passed, 1982 s wall on 16
  workers, 28456 s of summed run time (14.4x).
- scenarios/realism/scorecard.yaml (motor_step 72 ms [70, 74], battery 3.67 V [3.62, 3.72], stacked_pair 0.65
  [0.58, 0.72] of hover thrust 13 cm below another drone), modular_uav/config/fields.py (include_gap 0.5 m;
  26 effect switches), scenarios/world/paper.yaml, scenarios/tetra/4.yaml, scenarios/studies/*.yaml,
  docs/dev/performance/README.md and scalability.md (9 to 256 modules).
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, pace,
                   source_note, swap_caption, time_left, title)

MONO = "DejaVu Sans Mono"


def code(lines, scale=0.3, color=INK, width=None):
    """A block of code or a command in a rounded box."""
    txt = VGroup(*[Text(l if l else " ", font=MONO, color=color).scale(scale) for l in lines]) \
        .arrange(DOWN, aligned_edge=LEFT, buff=0.12)
    box = RoundedRectangle(corner_radius=0.12, width=max(txt.width + 0.5, width or 0), height=txt.height + 0.4,
                           stroke_color=MUTED, stroke_width=1.5, fill_color="#171A20", fill_opacity=1)
    txt.move_to(box).align_to(box, LEFT).shift(RIGHT * 0.25)
    return VGroup(box, txt)


# the 83 gate scenarios (docs/scenarios.md) and the 20 that fail under realism: full (docs/realism.md)
LAYOUTS = {"box": ["pair", "3x3", "diamond", "rows"], "tetra": ["4", "10", "recursive"],
           "triangle": ["edge3", "edge6", "face4", "face6"], "hex": ["pair", "7"],
           "dodeca": ["quad", "hexa", "hexa6dof", "tetraquad", "tetradeca", "tetrahexadeca"],
           "tiling": ["rhombitri", "kagome", "snub", "elongated", "octagons", "dodecagons"]}
FAILING = {"tetradeca", "tetrahexadeca", "rhombitri", "kagome", "octagons", "dodecagons"}
GATE = ([("world", True)] * 2                                     # world files run first; both include failing ones
        + [(lay, lay in FAILING) for cage, lays in LAYOUTS.items() for lay in lays for _ in range(3)]
        + [("hover", False)] * 6)
assert len(GATE) == 83 and sum(f for _, f in GATE) == 20


def grid(cols=12, size=0.22, gap=0.07):
    cells = VGroup(*[Square(size, stroke_color=MUTED, stroke_width=1.2, fill_opacity=0) for _ in GATE])
    cells.arrange_in_grid(cols=cols, buff=gap)
    return cells


def pill(text, on=True):
    t = Text(text, font=FONT, color=BG_INK if on else MUTED).scale(0.32)
    box = RoundedRectangle(corner_radius=0.2, width=t.width + 0.4, height=0.42, stroke_color=THRUST,
                           stroke_width=2, fill_color=THRUST, fill_opacity=1 if on else 0)
    t.move_to(box)
    return VGroup(box, t)


BG_INK = "#0F1115"   # text on a filled pill (the background colour)


def set_pill(p, on):
    return [p[0].animate.set_fill(THRUST, opacity=1 if on else 0), p[1].animate.set_color(BG_INK if on else MUTED)]


SCENE = "RunningExperiments"
# simulator clips shown after the animation: (file in clips/, caption, crop); see explainers/README.md
CLIPS = [
    ("exp_world_paper.mp4",
     "Simulator replay of world/paper.yaml: six assemblies fly in one simulation, each with its own checks.",
     "iw*0.8:ih*0.8:iw*0.1:ih*0.1"),
    ("exp_pass_fail.mp4",
     "Two gate runs on one clock. tetra/4/base docks and passes; dodeca/tetradeca/base never docks and fails.",
     "iw*0.9:ih*0.9:iw*0.05:ih*0.05"),
]


class RunningExperiments(Scene):
    def construct(self):
        # 1. Title
        head = title("Running experiments", "From one flight to many: world files, the gate, the scorecard and the ablation")
        pace(self, "Running experiments: from one flight to many, with world files, the gate, the scorecard and the ablation.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 2. A new experiment is a scenario file
        yaml = code(["task: dock", "cage: tetra", "layout: pyramid", "size: 2", "circle: true", "radius: 1.0",
                     "laps: 2"], scale=0.34)
        yname = label("scenarios/tetra/4.yaml", MUTED, 0.3).next_to(yaml, UP, buff=0.15, aligned_edge=LEFT)
        left = VGroup(yname, yaml).move_to(LEFT * 3.4 + UP * 0.6)
        cmd = code(["python simulate.py --scenario scenarios/tetra/4.yaml --circle true"], scale=0.28) \
            .next_to(left, RIGHT, buff=0.8).shift(DOWN * 0.2)
        arrow = Arrow(left.get_right(), cmd.get_left(), buff=0.1, color=MUTED, stroke_width=3)
        cap = swap_caption(self, None, "A new experiment is a new scenario file: a short list of settings. You never write a new script.")
        self.play(FadeIn(left, shift=RIGHT * 0.2))
        self.play(GrowArrow(arrow), FadeIn(cmd))
        hold(self)
        cap = swap_caption(self, cap, "Copy the closest file, change the settings you need, and run it with the same command.")
        hold(self)
        self.play(*[FadeOut(m) for m in (left, cmd, arrow, cap)])

        # 3. A world file: several scenarios at once
        world = code(["task: dock", "include:", "  - scenarios/dodeca/quad.yaml", "  - scenarios/dodeca/hexa.yaml",
                      "  - scenarios/dodeca/hexa6dof.yaml", "  ... three more"], scale=0.28)
        wname = label("scenarios/world/paper.yaml", MUTED, 0.3).next_to(world, UP, buff=0.15, aligned_edge=LEFT)
        wl = VGroup(wname, world).move_to(LEFT * 3.3 + UP * 0.7)
        names = ["quad", "hexa", "hexa6dof", "tetraquad", "tetradeca", "tetrahexadeca"]
        tiles = VGroup(*[VGroup(RoundedRectangle(corner_radius=0.08, width=1.5, height=1.0, stroke_color=MODULE,
                                                 stroke_width=2),
                                label(n, INK, 0.3)) for n in names]).arrange_in_grid(rows=2, buff=0.45)
        for t in tiles:
            t[1].move_to(t[0])
        tiles.move_to(RIGHT * 3.2 + UP * 0.7)
        a, b = tiles[3][0].get_right(), tiles[4][0].get_left()
        gapb = BraceBetweenPoints(a + DOWN * 0.55, b + DOWN * 0.55, DOWN, color=MUTED)
        gapl = label("0.5 m apart", MUTED, 0.3).next_to(gapb, DOWN, buff=0.08)
        cap = swap_caption(self, None, "A world file runs several scenarios in one simulation. It lists them under include.")
        self.play(FadeIn(wl, shift=RIGHT * 0.2))
        self.play(LaggedStart(*[FadeIn(t, scale=0.9) for t in tiles], lag_ratio=0.15))
        hold(self)
        cap = swap_caption(self, cap, "Each one keeps its own phases and checks. The simulator spaces them apart as separate flight groups.")
        self.play(GrowFromCenter(gapb), FadeIn(gapl))
        hold(self)
        self.play(*[FadeOut(m) for m in (wl, tiles, gapb, gapl, cap)])

        # 4. The gate: every scenario on both simulators, in parallel
        gcmd = code(["python simulate.py --scenario scenarios/realism/gate.yaml"], scale=0.28).to_edge(UP, buff=0.9)
        g1, g2 = grid(), grid()
        grids = VGroup(g1, g2).arrange(RIGHT, buff=1.2).next_to(gcmd, DOWN, buff=0.75)
        l1 = label("MuJoCo", INK, 0.34).next_to(g1, UP, buff=0.15)
        l2 = label("PyBullet", INK, 0.34).next_to(g2, UP, buff=0.15)
        cap = swap_caption(self, None, "The gate flies every scenario on both simulators: 83 scenarios, so 166 runs.")
        self.play(FadeIn(gcmd), Create(g1), Create(g2), FadeIn(l1), FadeIn(l2))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "It runs them in parallel, one run per processor thread, 16 at a time on this laptop.")
        cells = [(c, f) for g in (g1, g2) for c, (_, f) in zip(g, GATE)]
        order = [cells[i] for k in range(83) for i in (k, 83 + k)]     # each scenario on both simulators
        for start in range(0, len(order), 16):
            batch = order[start:start + 16]
            self.play(*[c.animate.set_fill(ALERT if f else AIR, opacity=0.9).set_stroke(ALERT if f else AIR)
                        for c, f in batch], run_time=0.3)
        hold(self, 0.2)
        n1 = label("63 of 83 pass", INK, 0.34).next_to(g1, DOWN, buff=0.2)
        n2 = label("63 of 83 pass", INK, 0.34).next_to(g2, DOWN, buff=0.2)
        cap = swap_caption(self, cap, "With full realism, 63 of 83 pass on each simulator. The red ones are stacked or mixed-size assemblies.")
        self.play(FadeIn(n1), FadeIn(n2))
        hold(self)
        ideal = label("With realism turned off (realism: ideal), all 75 docking scenarios pass.", MUTED, 0.32) \
            .next_to(VGroup(n1, n2), DOWN, buff=0.25)
        cap = swap_caption(self, cap, "The gate exits with code 0 only if every run passes. Its report is gate.md.")
        self.play(FadeIn(ideal))
        hold(self)
        self.play(*[FadeOut(m) for m in (gcmd, g1, g2, l1, l2, n1, n2, ideal, cap)])

        # 5. The scorecard: each part against published numbers
        scmd = code(["python simulate.py --scenario scenarios/realism/scorecard.yaml"], scale=0.28).to_edge(UP, buff=0.9)
        entries = [("Motor rise time", 70, 74, 72, "ms", 66, 78, "Eschmann et al. 2024"),
                   ("Battery voltage in hover", 3.62, 3.72, 3.67, "V", 3.52, 3.82, "Bitcraze"),
                   ("Thrust kept 13 cm below another drone", 58, 72, 65, "%", 50, 80, "Kiran et al. 2025")]
        rows = VGroup()
        for name, lo, hi, tgt, unit, a0, a1, src in entries:
            nl = NumberLine(x_range=[a0, a1, (a1 - a0) / 4], length=5.0, color=MUTED, include_ticks=False)
            band = Rectangle(width=nl.n2p(hi)[0] - nl.n2p(lo)[0], height=0.3, stroke_width=0, fill_color=AIR,
                             fill_opacity=0.35).move_to([(nl.n2p(lo)[0] + nl.n2p(hi)[0]) / 2, 0, 0])
            tick = Line(nl.n2p(tgt) + UP * 0.2, nl.n2p(tgt) + DOWN * 0.2, color=AIR, stroke_width=4)
            fmt = (lambda v: f"{v:g}")
            lo_l = label(f"{fmt(lo)} {unit}", MUTED, 0.26).next_to(band, DOWN, buff=0.08).align_to(band, LEFT)
            hi_l = label(f"{fmt(hi)} {unit}", MUTED, 0.26).next_to(band, DOWN, buff=0.08).align_to(band, RIGHT)
            right = VGroup(nl, band, tick, lo_l, hi_l)
            left = VGroup(label(name, INK, 0.32), label(src, MUTED, 0.26)).arrange(DOWN, aligned_edge=RIGHT, buff=0.08)
            rows.add(VGroup(left, right))
        for r in rows:
            r[0].next_to(r[1], LEFT, buff=0.5)
        rows.arrange(DOWN, buff=0.45, aligned_edge=RIGHT).next_to(scmd, DOWN, buff=0.6)
        rows.shift(RIGHT * (0 - rows.get_center()[0]))
        key = label("Shaded: the published band. Tick: the published value.", MUTED, 0.3).next_to(rows, DOWN, buff=0.3)
        cap = swap_caption(self, None, "The scorecard asks whether each part behaves like the real Crazyflie drone.")
        self.play(FadeIn(scmd))
        self.play(LaggedStart(*[FadeIn(r, shift=UP * 0.1) for r in rows], lag_ratio=0.3), FadeIn(key))
        hold(self)
        cap = swap_caption(self, cap, "Each entry repeats a published measurement in simulation. It passes when the result lands inside the band.")
        hold(self)
        cap = swap_caption(self, cap, "Each entry also runs again with all noise off, to show how much comes from physics alone.")
        hold(self)
        self.play(*[FadeOut(m) for m in (scmd, rows, key, cap)])

        # 6. The ablation: one effect at a time
        acmd = code(["python simulate.py --scenario scenarios/realism/ablation.yaml"], scale=0.28).to_edge(UP, buff=0.9)
        fx = ["motor lag", "battery sag", "ground effect", "jets", "wind", "IMU noise"]
        loo = VGroup(*[pill(f, True) for f in fx]).arrange(RIGHT, buff=0.18)
        aoi = VGroup(*[pill(f, False) for f in fx]).arrange(RIGHT, buff=0.18)
        lt1 = label("Leave one out: start from full realism", INK, 0.32)
        lt2 = label("Add one in: start from no effects", INK, 0.32)
        blockA = VGroup(lt1, loo).arrange(DOWN, buff=0.2, aligned_edge=LEFT)
        blockB = VGroup(lt2, aoi).arrange(DOWN, buff=0.2, aligned_edge=LEFT)
        VGroup(blockA, blockB).arrange(DOWN, buff=0.6, aligned_edge=LEFT).next_to(acmd, DOWN, buff=0.6)
        more = label("26 effect switches in all; six are shown here.", MUTED, 0.3).next_to(blockB, DOWN, buff=0.3, aligned_edge=LEFT)
        cap = swap_caption(self, None, "The ablation asks which realism effect changes the flight the most.")
        self.play(FadeIn(acmd), FadeIn(blockA), FadeIn(blockB), FadeIn(more))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "It turns each effect off, one at a time, from full realism. It also turns each one on, one at a time, from none.")
        for i in range(len(fx)):
            self.play(*set_pill(loo[i], False), *set_pill(aoi[i], True), run_time=0.35)
            self.wait(0.25)
            self.play(*set_pill(loo[i], True), *set_pill(aoi[i], False), run_time=0.35)
        hold(self)
        cap = swap_caption(self, cap, "Over 8 seeds and 5 scenarios that is about 2,250 runs. Its report ranks the effects by how much they matter.")
        hold(self)
        self.play(*[FadeOut(m) for m in (acmd, blockA, blockB, more, cap)])

        # 7. The studies
        cards = [("benchmark.yaml", "Compares the central controller with controllers that run on each module, on both simulators."),
                 ("scalability.yaml", "Measures run time and accuracy of docked box assemblies from 9 to 256 modules."),
                 ("report.yaml", "Rebuilds the performance report from earlier results. It runs no simulation.")]
        cg = VGroup()
        for f, d in cards:
            t = Text(f, font=MONO, color=THRUST).scale(0.3)
            body = Paragraph(*self._wrap(d, 30), font=FONT, color=INK, line_spacing=0.6).scale(0.3)
            inner = VGroup(t, body).arrange(DOWN, buff=0.25, aligned_edge=LEFT)
            box = RoundedRectangle(corner_radius=0.12, width=3.9, height=2.0, stroke_color=MUTED, stroke_width=1.5)
            inner.move_to(box).align_to(box, LEFT).shift(RIGHT * 0.25)
            cg.add(VGroup(box, inner))
        cg.arrange(RIGHT, buff=0.3).move_to(UP * 0.6)
        folder = label("scenarios/studies/", MUTED, 0.34).next_to(cg, UP, buff=0.3, aligned_edge=LEFT)
        cap = swap_caption(self, None, "The studies measure the controllers and the compute time. Their results go to reports/performance.")
        self.play(FadeIn(folder), LaggedStart(*[FadeIn(c, shift=UP * 0.1) for c in cg], lag_ratio=0.25))
        hold(self, 1.5)
        self.play(*[FadeOut(m) for m in (cg, folder, cap)])

        # 9. Recap
        lines = [
            "Use a scenario for one flight and a world to group flights.",
            "Use the gate to check scenarios across both simulators.",
            "Use the scorecard and ablation to understand realism effects.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/experiments.md and docs/dev/realism/realism-evidence.md. Studies: docs/dev/performance/.")
        self.play(FadeIn(src))
        self.wait(2.5)

    @staticmethod
    def _wrap(text, width):
        words, lines, cur = text.split(), [], ""
        for w in words:
            if len(cur) + len(w) + 1 > width and cur:
                lines.append(cur)
                cur = w
            else:
                cur = f"{cur} {w}".strip()
        lines.append(cur)
        return lines
