"""Self-checks: the error report every run gives (PASS/FAIL lines, exit code, summary.json, the gate report).

High level only. Sources of every check, threshold, line and number:
- modular_uav/dock/checks.py (the check list and when each applies), modular_uav/dock/mission.py (what each check
  measures: snap gap of every neighbour pair; hover error and worst slot error at the end of HOVER; landing values
  1 s after DONE starts; NO SNAP after rise_t + close_t + snap_timeout), modular_uav/tasks/hover.py (hover task).
- modular_uav/config/fields.py, group "checks" (check_hover_cm 5, check_slot_cm 0.5, check_upset_deg 2,
  check_upset_drop 0.05 m, check_recover_margin 0.1 m, check_final_cm 5, check_circle_cm 10, check_land_cm 2.5,
  check_land_tilt_deg 5, check_land_speed 0.05 m/s), snap_gap 0.03 m, hover_t (3 s under realism: full).
- docs/realism.md (the checks judge the true state), docs/results.md (summary_json, replay viewer, gallery, plots),
  docs/dev/realism/realism-evidence.md (summary.json contents, gate.md and gate.json), modular_uav/tasks/gate.py.
- Real runs, main checkout results/gallery/full/ (realism: full gate): runs/mujoco/dodeca_tetradeca_base
  (stdout.log, summary.json: NO SNAP at 12.00 s, 148.1 cm, three FAIL lines, exit 1), runs/mujoco/tetra_4_fail
  (six PASS lines; snap 6.06 s at 2.998 cm, hover 0.22 cm, slot 0.001 cm, final 0.64 cm), gate.md (126 / 166).
"""
import sys
from pathlib import Path

from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, pace,
                   source_note, swap_caption, time_left, title)

MONO = "DejaVu Sans Mono"
PASS_C = AIR   # a passing check reads as data; a failing one as failure


def term(lines, scale=0.27, colors=None, width=None):
    """Terminal or file excerpt: monospace lines in a rounded box; colors[i] colours line i."""
    colors = colors or [INK] * len(lines)
    txt = VGroup(*[
        Text(line, font=MONO, color=color).scale(scale) if line else VectorizedPoint()
        for line, color in zip(lines, colors)
    ])
    pitch = max(line.height for line in txt) + 0.13
    for index, line in enumerate(txt):
        line.move_to(DOWN * pitch * index, aligned_edge=UL)
    box = RoundedRectangle(corner_radius=0.12, width=max(txt.width + 0.5, width or 0), height=txt.height + 0.45,
                           stroke_color=MUTED, stroke_width=1.5, fill_color="#171A20", fill_opacity=1)
    txt.move_to(box).align_to(box, LEFT).shift(RIGHT * 0.25)
    return VGroup(box, txt)


def square(c=MODULE, s=0.7):
    return Square(s, color=c, stroke_width=3)


SCENE = "SelfChecks"
# simulator clips shown after the animation: (file in clips/, caption, crop); see explainers/README.md
CLIPS = [
    ("downwash_tetradeca.mp4",
     "Replay of the failing run, dodeca/tetradeca/base. Smoke shows the air. The modules never reach their places.",
     VIEW_CROP),
    ("checks_pass_tetra4.mp4",
     "Replay of a passing run, tetra/4/fail. It docks, loses thrust on some modules, recovers and lands.",
     VIEW_CROP),
]

PASS_LINES = ["[PASS] all 4 modules snapped within snap_gap (3 cm)",
              "[PASS] assembly hovers (< 5 cm) and stays rigid (< 0.5 cm slot error)",
              "[PASS] failure measurably upsets the assembly (> 2 deg tilt or > 5 cm drop)",
              "[PASS] recovered to a stable hover without touching the ground",
              "[PASS] final hover holds (< 5 cm)",
              "[PASS] landed upright and at rest"]


class SelfChecks(Scene):
    def construct(self):
        # 1. Title
        head = title("Self-checks", "How a run tells you whether it worked")
        pace(self, "Self-checks: how a run tells you whether it worked.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 2. PASS lines and the exit code
        out = term(["$ python simulate.py --scenario scenarios/tetra/4.yaml --failure true --sim mujoco", "..."] + PASS_LINES
                   + ["", "$ echo $?", "0"],
                   colors=[MUTED, MUTED] + [PASS_C] * 6 + [INK, MUTED, INK]).move_to(UP * 0.5)
        lines = out[1]
        cap = swap_caption(self, None, "At the end of every run, the simulator checks what happened. It prints one line per check, PASS or FAIL.")
        self.play(FadeIn(out[0]), FadeIn(lines[:2]))
        self.play(LaggedStart(*[FadeIn(l, shift=RIGHT * 0.1) for l in lines[2:8]], lag_ratio=0.25))
        hold(self)
        code_box = SurroundingRectangle(lines[9:], color=THRUST, buff=0.08)
        cap = swap_caption(self, cap, "The exit code is 0 only when every check passes. One failed check makes it 1.")
        self.play(FadeIn(lines[8:]), Create(code_box))
        hold(self)
        cap = swap_caption(self, cap, "The checks judge where the drones really are, not what their own sensors estimate.")
        hold(self)
        self.play(*[FadeOut(m) for m in (out, code_box, cap)])

        # 3. Each check belongs to a phase of the flight
        phases = ["Approach", "Hover", "Failure", "Recover", "Final", "Circle", "Land"]
        chips = VGroup(*[VGroup(RoundedRectangle(corner_radius=0.1, width=1.55, height=0.5, stroke_color=MODULE,
                                                 stroke_width=2), label(p, INK, 0.3)) for p in phases]) \
            .arrange(RIGHT, buff=0.2).to_edge(UP, buff=1.0)
        for c in chips:
            c[1].move_to(c[0])
        opt = VGroup(*[chips[i] for i in (2, 3, 4, 5)])
        optl = label("Only in fail and circle scenarios", MUTED, 0.28).next_to(opt, DOWN, buff=0.12)
        cap = swap_caption(self, None, "Each check belongs to one phase of the flight. A check fails if its phase never happens.")
        self.play(LaggedStart(*[FadeIn(c, shift=UP * 0.1) for c in chips], lag_ratio=0.1))
        self.play(opt.animate.set_opacity(0.45), FadeIn(optl))
        hold(self)

        # 3a. docked: every neighbour pair within 3 cm of its slot
        a = square().move_to(LEFT * 1.6 + DOWN * 0.6)
        slot = DashedVMobject(Square(0.7, color=MUTED, stroke_width=2), num_dashes=16).next_to(a, RIGHT, buff=0)
        b = square(THRUST).move_to(slot.get_center() + RIGHT * 1.4 + UP * 0.5)
        gap = always_redraw(lambda: DashedLine(b.get_center(), slot.get_center(), color=MUTED, stroke_width=2))
        hl = SurroundingRectangle(chips[0], color=AIR, buff=0.06)
        rule = label("Docked: each pair of neighbours is within 3 cm of where it should sit.", INK, 0.36) \
            .move_to(DOWN * 1.9)
        self.play(Create(hl), FadeIn(a), Create(slot), FadeIn(b))
        self.add(gap)
        cap = swap_caption(self, cap, "Docking succeeds when every pair of neighbours is within 3 cm of its place. Then they lock together.")
        self.play(FadeIn(rule))
        self.play(b.animate.move_to(slot.get_center() + RIGHT * 0.05), run_time=2)
        self.remove(gap)
        self.play(b.animate.move_to(slot.get_center()), slot.animate.set_opacity(0), run_time=0.4)
        hold(self)
        self.play(FadeOut(rule), FadeOut(a), FadeOut(b), FadeOut(slot))

        # 3b. hover: within 5 cm of the target, rigid within 0.5 cm
        asm = VGroup(square(), square(), square()).arrange(RIGHT, buff=0).move_to(DOWN * 0.6 + RIGHT * 0.3)
        tgt = VGroup(Line(LEFT * 0.25, RIGHT * 0.25), Line(UP * 0.25, DOWN * 0.25)).set_color(AIR) \
            .move_to(DOWN * 0.6)
        ring = Circle(radius=0.6, color=AIR, stroke_width=2).move_to(tgt)
        ringl = label("5 cm", AIR, 0.3).next_to(ring, UP, buff=0.05).shift(RIGHT * 1.4)
        rule = label("Hover: after 3 s the centre is within 5 cm of its target, and no module is 0.5 cm out of its slot.",
                     INK, 0.36).move_to(DOWN * 1.9)
        self.play(hl.animate.move_to(chips[1]), FadeIn(asm), FadeIn(tgt), Create(ring), FadeIn(ringl))
        cap = swap_caption(self, cap, "Hover: after 3 seconds, the centre must be within 5 cm of its target and the assembly must stay rigid.")
        self.play(FadeIn(rule), asm.animate.shift(LEFT * 0.25 + UP * 0.05), run_time=1.5)
        hold(self)
        self.play(FadeOut(rule), FadeOut(asm), FadeOut(tgt), FadeOut(ring), FadeOut(ringl))

        self.play(*[FadeOut(m) for m in (chips, optl, hl, cap)])

        # 4. How a failure reads
        fail = term(["$ python simulate.py --scenario scenarios/dodeca/tetradeca.yaml --sim mujoco", "...",
                     "t=12.00s NO SNAP: worst neighbour offset error still 148.1 cm, modules (6, 8)", "",
                     "[FAIL] all 10 modules snapped within snap_gap (3 cm)",
                     "[FAIL] assembly hovers (< 5 cm) and stays rigid (< 0.5 cm slot error)",
                     "[FAIL] landed upright and at rest", "", "$ echo $?", "1"],
                    colors=[MUTED, MUTED, INK, INK, ALERT, ALERT, ALERT, INK, MUTED, INK]).move_to(UP * 0.5)
        fl = fail[1]
        cap = swap_caption(self, None, "Here is a real failure. Ten stacked modules try to dock under full realism.")
        self.play(FadeIn(fail[0]), FadeIn(fl[:2]))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "After 12 seconds, the worst pair of neighbours is still 148 cm from its place, so the run stops.")
        self.play(FadeIn(fl[2], shift=RIGHT * 0.1))
        hold(self)
        self.play(LaggedStart(*[FadeIn(l) for l in fl[4:7]], lag_ratio=0.3), FadeIn(fl[8:]))
        first = SurroundingRectangle(fl[4], color=ALERT, buff=0.06)
        cap = swap_caption(self, cap, "Read the first FAIL line first. Hover and landing never happened, so their checks fail too.")
        self.play(Create(first), fl[5:7].animate.set_opacity(0.45))
        hold(self)
        self.play(FadeOut(fail), FadeOut(first), FadeOut(cap))

        # 5. summary.json
        bad = term(['"exit_code": 1,', '"seed": 0,', '"phases": {', '  "APPROACH": [0.0, 12.0]', '},',
                    '"log": {}'], scale=0.27, colors=[ALERT] + [INK] * 5, width=5.4)
        good = term(['"exit_code": 0,', '"snap": {"t": 6.06, "gap_cm": 2.998},',
                     '"hover": {"err_cm": 0.22, "slot_cm": 0.001},', '"final": {"err_cm": 0.64},',
                     '"phases": {"APPROACH": ..., "HOVER": ...,', '  ... "LAND": ..., "DONE": ...}'],
                    scale=0.27, colors=[PASS_C] + [INK] * 5, width=5.4)
        VGroup(bad, good).arrange(RIGHT, buff=0.5, aligned_edge=UP).move_to(UP * 0.3)
        bl = label("dodeca/tetradeca/base: FAIL", ALERT, 0.32).next_to(bad, UP, buff=0.15, aligned_edge=LEFT)
        gl = label("tetra/4/fail: PASS", PASS_C, 0.32).next_to(good, UP, buff=0.15, aligned_edge=LEFT)
        sj = term(["--summary_json results/box3x3-fail/summary.json"], scale=0.27).next_to(VGroup(bad, good), DOWN, buff=0.35)
        cap = swap_caption(self, None, "With one more setting, the run also saves its checks and measured values in summary.json.")
        self.play(FadeIn(sj))
        self.play(FadeIn(bad), FadeIn(bl), FadeIn(good), FadeIn(gl))
        hold(self)
        cap = swap_caption(self, cap, "The passing run docked at 6.1 s and hovered 0.2 cm from its target. The failing run never left the approach.")
        hold(self)
        cap = swap_caption(self, cap, "It also records the seed, so you can run exactly the same flight again.")
        self.play(Indicate(bad[1][1], color=THRUST))
        hold(self)
        self.play(*[FadeOut(m) for m in (bad, good, bl, gl, sj, cap)])

        # 6. The gate's report
        gate = term(["# Gate", "126 / 166 runs passed (83 scenarios x mujoco, pybullet)", "",
                     "| Scenario                              | mujoco     | pybullet   |",
                     "| scenarios/tetra/4.yaml           | PASS 86 s  | PASS 76 s  |",
                     "| scenarios/dodeca/tetradeca.yaml  | FAIL 140 s | FAIL 124 s |", "",
                     "## Failures",
                     "- scenarios/dodeca/tetradeca.yaml on mujoco (exit 1):",
                     "  - all 10 modules snapped within snap_gap (3 cm)",
                     "  - assembly hovers (< 5 cm) and stays rigid (< 0.5 cm slot error)",
                     "  - landed upright and at rest"],
                    scale=0.25, colors=[INK, INK, INK, MUTED, PASS_C, ALERT, INK, INK, INK, ALERT, ALERT, ALERT]) \
            .move_to(UP * 0.4)
        gname = label("gate.md (two of its 83 rows)", MUTED, 0.3).next_to(gate, UP, buff=0.15, aligned_edge=LEFT)
        cap = swap_caption(self, None, "The gate gathers every run into gate.md: a pass table for both simulators, then the failed checks of each failed run.")
        self.play(FadeIn(gname), FadeIn(gate))
        hold(self)
        cap = swap_caption(self, cap, "gate.json holds the same results for programs. Each run's full output is in its own folder under runs.")
        hold(self)
        self.play(*[FadeOut(m) for m in (gate, gname, cap)])

        # 8. Recap
        rec_lines = [
            "Start with the first failed check.",
            "Open the run summary or the gate report for details.",
            "Use the replay and its plots to see when the problem began.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in rec_lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28)
        for m, line in zip(rec, rec_lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: modular_uav/dock/checks.py, docs/results.md, docs/dev/realism/realism-evidence.md. Settings: --help checks.")
        self.play(FadeIn(src))
        self.wait(2.5)
