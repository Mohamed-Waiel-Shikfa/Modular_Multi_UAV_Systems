"""How modules join: layouts on a lattice, the approach, the snap ("magic glue"), the compliant breakable weld
(realism: full) and the assembly controller that flies the docked structure.

High level only. Sources of every number and name:
- docs/dev/dock.md: "Layouts and module numbers" (box lattice pitch 0.12 m), "Phases", "Docking ("magic glue")"
  (one weld per neighbour pair, 12 for the 3 x 3; PyBullet createConstraint(JOINT_FIXED); MuJoCo pre-declared
  <weld>, eq_active set at the snap), "Assembly controller" (CoM = mean of module positions, position loop
  wn 2.5 rad/s, zeta 0.9, integral kept from the approach; attitude wn 20 rad/s roll/pitch, 8 rad/s yaw).
- docs/dev/realism/realism_actuators.md, section 5 and modular_uav/physics/bushing.py: the compliant weld
  f = K (delta - e0 s) + C (delta' - e0 s'), K = w_b^2 W^-1, C = 2 zeta w_b W^-1, break when |F| or |M| passes
  the pull-off limits (scaled k^3 and k^4); box pair stiffness 3790 N/m axial, 974 N/m shear.
- modular_uav/config/fields.py defaults: snap_gap 0.03 m, structure: compliant, bushing_freq_hz 80,
  bushing_damping_ratio 0.3, bushing_pull_off_force 9.8 N, bushing_pull_off_moment 0.29 N m,
  bushing_capture_t 0.1 s, outage 0.5, outage_t 0.5 s, pos_wn 2.5, pos_zeta 0.9.
- Phase times: results/gallery/full/runs/mujoco/box_3x3_fail/summary.json (realism: full, MuJoCo): snap 6.0 s,
  failure 10.0 to 10.5 s, max tilt 3.8 deg, drop 12.8 cm, stable 3.5 s after recovery starts.
Top view: x right, y up the screen, 1 scene unit = 12 cm / 0.9 (one box slot is 0.9 units).
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, mlabel, pace,
                   source_note, swap_caption, time_left, title)

SLOT = 0.9   # scene units per 12 cm box slot


def box(side=0.8, color=MODULE):
    """A box-caged module seen from above: the cage square and four rotors in an X."""
    cage = Square(side, color=color, stroke_width=3)
    d = side * 0.27
    rotors = VGroup(*[Circle(radius=side * 0.17, color=THRUST, stroke_width=2).move_to([sx * d, sy * d, 0])
                      for sx in (-1, 1) for sy in (-1, 1)])
    return VGroup(cage, rotors)


def grid3(spacing, side=0.8):
    return VGroup(*[box(side).move_to([(c - 1) * spacing, (1 - r) * spacing, 0]) for r in range(3) for c in range(3)])


def spring(a, b, coils=6, width=0.18, color=INK):
    """A zigzag spring from point a to point b (horizontal)."""
    a, b = np.array(a, float), np.array(b, float)
    n = 2 * coils
    pts = [a]
    for i in range(1, n):
        p = a + (b - a) * i / n
        pts.append(p + np.array([0, width * (1 if i % 2 else -1), 0]))
    pts.append(b)
    return VMobject(color=color, stroke_width=3).set_points_as_corners(pts)


def key(*rows, scale=0.5):
    return VGroup(*[MathTex(r, color=MUTED).scale(scale) for r in rows]).arrange(DOWN, aligned_edge=LEFT, buff=0.12)


def code(s, color=MUTED, scale=0.28):
    """A file or setting name, typeset by LaTeX in typewriter type (never an underscore in a Text)."""
    s = s.replace("_", r"\_").replace("*", r"$*$")
    return Tex(r"\texttt{" + s + "}", color=color).scale(scale * 1.75)


def note(parts):
    """source_note built from (text, is_code) parts, bottom left like style.source_note."""
    g = VGroup(*[code(t) if c else Text(t, font=FONT, color=MUTED).scale(0.28) for t, c in parts])
    g.arrange(RIGHT, buff=0.06, aligned_edge=DOWN)
    if g.width > 13.4:
        g.scale_to_fit_width(13.4)
    return g.to_corner(DOWN + LEFT, buff=0.2)


SCENE = "DockingAndWelds"
# fail clip: docking_fail.mp4 trimmed to 9.0-17.0 s of sim time (the failure starts at 10.0 s), see the report
CLIPS = [
    ("docking_box3x3.mp4",
     "Simulator replay (realism: full): nine box modules fly in and snap into a 3 by 3 square at 6.0 s.", VIEW_CROP),
    ("docking_box3x3.mp4",
     "The lines show weld strain. Hovering pairs stay within about a quarter of a millimetre of their slots.",
     VIEW_CROP),
    ("docking_fail_cut.mp4",
     "Now the left column keeps only half its thrust for half a second. No module is told about it.", VIEW_CROP),
    ("docking_fail_cut.mp4",
     "The square tilts about 4 degrees and drops 13 cm. It is steady again 3.5 seconds later.", VIEW_CROP),
]


class DockingAndWelds(Scene):
    def construct(self):
        # 0. Title
        head = title("Docking and welds", "How separate modules join into one rigid flying structure")
        pace(self, "Docking and welds: how separate modules join into one rigid flying structure.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 1. A layout is a shape on the lattice
        dots = VGroup(*[Dot([x * SLOT, y * SLOT, 0], radius=0.035, color=MUTED)
                        for x in range(-4, 5) for y in range(-2, 3)]).shift(UP * 0.4)
        cap = swap_caption(self, None, "Every cage type has a lattice: a grid of places where a module can sit.")
        self.play(FadeIn(dots, lag_ratio=0.02), run_time=1.2)
        pitch = Brace(VGroup(dots[15], dots[20]), DOWN, color=MUTED, buff=0.1)
        pitch_l = label("one slot is 12 cm, the width of a box cage", MUTED, 0.34).next_to(pitch, DOWN, buff=0.1)
        hold(self, 0.2)
        cap = swap_caption(self, cap, "A layout is a shape drawn on that lattice. Here the shape is a square of size 3.")
        sq = grid3(SLOT).shift(UP * 0.4)
        self.play(LaggedStart(*[FadeIn(m, scale=0.7) for m in sq], lag_ratio=0.1), run_time=1.6)
        self.play(GrowFromCenter(pitch), FadeIn(pitch_l))
        others = label("Other shapes: rows, triangle, rhombus, hexagon, and pyramids stacked in 3-D.", INK, 0.38) \
            .to_edge(UP, buff=0.9)
        self.play(FadeIn(others))
        hold(self)
        self.play(*[FadeOut(m) for m in (dots, pitch, pitch_l, others, cap)])

        # 2. Approach: from staging points the layout contracts onto the slots
        slots = VGroup(*[DashedVMobject(Square(0.8, color=MUTED, stroke_width=2), num_dashes=16)
                         .move_to(m.get_center()) for m in sq])
        cap = swap_caption(self, None, "Each module first flies to a staging point. The staging points are the same shape, spread out.")
        self.add(slots)
        self.play(sq.animate.arrange_in_grid(3, 3, buff=SLOT * 2.3 - 0.8).move_to(UP * 0.4), run_time=1.5)
        hold(self, 0.2)
        cap = swap_caption(self, cap, "Then the whole shape shrinks until every module reaches its slot.")
        self.play(sq.animate.arrange_in_grid(3, 3, buff=SLOT * 1.035 - 0.8).move_to(UP * 0.4), run_time=3,
                  rate_func=smooth)
        hold(self)
        self.play(FadeOut(cap))

        # 3. The snap
        cap = swap_caption(self, None, "When every pair of neighbours is within 3 cm of its slot, all pairs are joined at once.")
        gate = MathTex(r"\lVert \mathbf{e}_{ij} \rVert < 3\ \text{cm}", r"\quad\text{for every neighbour pair } i,j",
                       color=INK).scale(0.7).to_edge(UP, buff=0.9)
        gate_k = key(r"\mathbf{e}_{ij}\;\;\text{error in the target offset of pair } i,j").next_to(gate, DOWN, buff=0.2)
        self.play(Write(gate), FadeIn(gate_k))
        self.play(sq.animate.arrange_in_grid(3, 3, buff=SLOT - 0.8).move_to(UP * 0.4).shift(DOWN * 0.25),
                  slots.animate.shift(DOWN * 0.25), run_time=0.6)
        welds = VGroup()
        cs = [m.get_center() for m in sq]
        for r in range(3):
            for c in range(3):
                i = 3 * r + c
                if c < 2:
                    welds.add(Line(cs[i], cs[i + 1], color=INK, stroke_width=5))
                if r < 2:
                    welds.add(Line(cs[i], cs[i + 3], color=INK, stroke_width=5))
        self.play(Flash(sq.get_center(), color=INK, flash_radius=2.0, line_length=0.4), Create(welds), run_time=0.8)
        nweld = label("12 pairs are welded.", INK, 0.38).next_to(sq, RIGHT, buff=0.6)
        self.play(FadeIn(nweld))
        hold(self)
        self.play(*[FadeOut(m) for m in (sq, welds, nweld, gate, gate_k, slots, cap)])

        # 4. Compliant weld under realism: full
        a = box(1.3).move_to([-4.4, 0.6, 0])
        b = box(1.3).move_to([-1.6, 0.6, 0])
        mid = Dot([-3.0, 0.6, 0], color=THRUST, radius=0.07)
        spr = spring([-3.75, 0.6, 0], [-2.25, 0.6, 0], color=INK)
        cap = swap_caption(self, None, "Under realism: full, the default, each weld acts like a stiff spring with a damper.")
        self.play(FadeIn(a), FadeIn(b))
        self.play(Create(spr), FadeIn(mid))
        mid_l = label("halfway between the two centres", MUTED, 0.34).next_to(mid, DOWN, buff=0.85)
        mid_ar = Arrow(mid_l.get_top(), mid.get_center() + DOWN * 0.1, buff=0.08, color=MUTED, stroke_width=2,
                       max_tip_length_to_length_ratio=0.15)
        self.play(FadeIn(mid_l), GrowArrow(mid_ar))
        eqs = VGroup(
            MathTex(r"\mathbf{f} = K\,(\boldsymbol{\delta} - \mathbf{e}_0 s) + C\,(\dot{\boldsymbol{\delta}} - \mathbf{e}_0 \dot{s})", color=INK),
            MathTex(r"K = \omega_b^2\, W^{-1} \qquad C = 2\,\zeta\,\omega_b\, W^{-1}", color=INK),
            MathTex(r"\omega_b = 2\pi \cdot 80\ \text{Hz} \qquad \zeta = 0.3", color=THRUST),
        ).scale(0.62).arrange(DOWN, aligned_edge=LEFT, buff=0.3).move_to([3.3, 1.5, 0])
        k1 = key(r"\boldsymbol{\delta}\;\;\text{joint shift and twist}",
                 r"\mathbf{e}_0 s\;\;\text{remaining gap, faded out over } 0.1\ \text{s}",
                 r"W\;\;\text{how readily the joint moves}", scale=0.46) \
            .next_to(eqs, DOWN, buff=0.35, aligned_edge=LEFT)
        if k1.width > 6.2:
            k1.scale_to_fit_width(6.2).next_to(eqs, DOWN, buff=0.35, aligned_edge=LEFT)
        self.play(Write(eqs[0]))
        self.play(FadeIn(k1[0]), FadeIn(k1[1]))
        hold(self, 0.6)
        cap = swap_caption(self, cap, "The stiffness is chosen so that the target joint frequency is 80 Hz for light and heavy pairs.")
        self.play(Write(eqs[1]), FadeIn(k1[2]))
        self.play(Write(eqs[2]))
        # a slowed-down wobble of the right module, decaying with damping ratio 0.3
        t = ValueTracker(0)
        b0 = b.get_center()
        b.add_updater(lambda m: m.move_to(b0 + RIGHT * 0.35 * np.exp(-0.3 * 2 * PI * t.get_value())
                                          * np.cos(2 * PI * t.get_value())))
        spr.add_updater(lambda m: m.become(spring([-3.75, 0.6, 0], b.get_center() + LEFT * 0.65, color=INK)))
        slow = label("motion slowed down to be visible", MUTED, 0.3).next_to(VGroup(a, b), UP, buff=0.35)
        self.play(FadeIn(slow))
        self.play(t.animate.set_value(3), run_time=4, rate_func=linear)
        b.clear_updaters()
        spr.clear_updaters()
        hold(self)
        cap = swap_caption(self, cap, "For two 30 g box modules that gives 3790 N/m along the joint and 974 N/m across it.")
        hold(self)
        self.play(*[FadeOut(m) for m in (k1, eqs, slow, mid_l, mid_ar, cap)])

        # 5. The weld breaks above its pull-off load
        cap = swap_caption(self, None, "A real connector can be pulled apart, so a weld breaks when its load is too high.")
        brk = MathTex(r"\lVert \mathbf{F} \rVert > 9.8\ \text{N}\cdot k^3", r"\quad\text{or}\quad",
                      r"\lVert \mathbf{M} \rVert > 0.29\ \text{N\,m}\cdot k^4", color=INK).scale(0.7).to_edge(UP, buff=0.9)
        brk_k = key(r"\mathbf{F},\ \mathbf{M}\;\;\text{force and twisting moment carried by the weld}",
                    r"k\;\;\text{size of the drone compared with a Crazyflie (1 for these modules)}") \
            .next_to(brk, DOWN, buff=0.2)
        self.play(Write(brk), FadeIn(brk_k))
        # load meter
        meter = Rectangle(width=0.35, height=3.0, color=MUTED, stroke_width=2).move_to([2.8, -0.6, 0])
        limit_y = meter.get_bottom()[1] + 3.0 * 0.8
        lim = DashedLine([2.45, limit_y, 0], [3.15, limit_y, 0], color=ALERT)
        lim_l = MathTex(r"9.8\ \text{N}", color=ALERT).scale(0.55).next_to(lim, RIGHT, buff=0.15)
        load = ValueTracker(0.05)
        fill = always_redraw(lambda: Rectangle(width=0.33, height=max(0.01, 3.0 * load.get_value()), stroke_width=0,
                                               fill_color=THRUST if load.get_value() < 0.8 else ALERT, fill_opacity=0.8)
                             .align_to(meter, DOWN).set_x(2.8))
        meter_l = label("load on the weld", MUTED, 0.32).next_to(meter, LEFT, buff=0.2).align_to(meter, DOWN)
        wy = meter.get_bottom()[1] + 3.0 * 0.8 * 0.3 / 9.8
        wtick = Line([3.25 - 0.8, wy, 0], [3.95 - 0.8, wy, 0], color=INK, stroke_width=2)
        weight_l = label("one module weighs about 0.3 N", INK, 0.3).next_to(wtick, RIGHT, buff=0.15)
        pull = Arrow(b.get_right(), b.get_right() + RIGHT * 0.2, buff=0, color=THRUST)
        self.play(Create(meter), Create(lim), FadeIn(lim_l), FadeIn(meter_l), FadeIn(weight_l), Create(wtick))
        self.add(fill)
        hold(self, 0.2)
        cap = swap_caption(self, cap, "9.8 N is the pull-off force of the magnetic faces of the ModQuad robots, used as a reference.")
        pull.add_updater(lambda m: m.become(Arrow(b.get_right(), b.get_right() + RIGHT * (0.2 + 1.3 * load.get_value()),
                                                  buff=0, color=THRUST if load.get_value() < 0.8 else ALERT)))
        self.add(pull)
        spr.add_updater(lambda m: m.become(spring([-3.75, 0.6, 0], b.get_center() + LEFT * 0.65,
                                                  color=INK if load.get_value() < 0.8 else ALERT)))
        b0 = b.get_center()
        b.add_updater(lambda m: m.move_to(b0 + RIGHT * 0.25 * load.get_value()))
        self.play(load.animate.set_value(0.83), run_time=3, rate_func=rate_functions.ease_in_quad)
        b.clear_updaters()
        spr.clear_updaters()
        pull.clear_updaters()
        self.remove(spr)
        broke = VGroup(spring([-3.75, 0.6, 0], [-3.2, 0.6, 0], coils=2, color=ALERT),
                       spring(b.get_center() + LEFT * 1.0, b.get_center() + LEFT * 0.65, coils=1, color=ALERT))
        self.add(broke)
        self.play(b.animate.shift(RIGHT * 0.5 + DOWN * 0.15).rotate(-0.2), broke[1].animate.shift(RIGHT * 0.5 + DOWN * 0.15),
                  FadeOut(pull), run_time=0.8)
        gone = label("The run logs a permanent break.", ALERT, 0.38) \
            .next_to(VGroup(a, b), DOWN, buff=0.5).align_to(a, LEFT)
        self.play(FadeIn(gone))
        hold(self, 1.0)
        self.play(*[FadeOut(m) for m in (a, b, mid, broke, brk, brk_k, meter, lim, lim_l, fill, meter_l, weight_l, wtick,
                                         gone, cap)])

        # 6. After the snap: one controller for the whole structure
        sq = grid3(SLOT).move_to([-2.6, 0.2, 0])
        com = Dot(sq.get_center(), color=AIR, radius=0.09)
        com_l = label("centre: the mean of the module positions", AIR, 0.34).next_to(sq, DOWN, buff=0.3)
        cap = swap_caption(self, None, "After the snap, one controller flies the whole structure as if it were a single drone.")
        self.play(FadeIn(sq))
        self.play(FadeIn(com, scale=2), FadeIn(com_l))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "It steers the centre, then shares the needed force and turning among all 36 rotors.")
        rs = [r for m in sq for r in m[1]]
        rng = np.random.default_rng(1)
        ups = VGroup(*[Line(r.get_center(), r.get_center() + UP * (0.18 + 0.12 * rng.random()), color=THRUST,
                            stroke_width=4) for r in rs])
        self.play(LaggedStart(*[Create(u) for u in ups], lag_ratio=0.03), run_time=1.5)
        loops = VGroup(
            MathTex(r"\text{position: } \omega_n = 2.5\ \text{rad/s},\ \zeta = 0.9,\ \text{plus an integral}", color=INK),
            MathTex(r"\text{roll and pitch: } \omega_n = 20\ \text{rad/s}\qquad \text{yaw: } 8\ \text{rad/s}", color=INK),
        ).scale(0.55).arrange(DOWN, aligned_edge=LEFT, buff=0.25).move_to([3.3, 1.0, 0])
        if loops.width > 6.5:
            loops.scale_to_fit_width(6.5)
        self.play(FadeIn(loops[0], shift=LEFT * 0.2))
        self.play(FadeIn(loops[1], shift=LEFT * 0.2))
        hold(self, 0.4)
        integ = VGroup(label("The integral learnt during the approach is kept,", INK, 0.36),
                       label("so the structure does not sag at the snap.", INK, 0.36)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.1).next_to(loops, DOWN, buff=0.5, aligned_edge=LEFT)
        cap = swap_caption(self, cap, "The integral term cancels a steady push, such as the downwash pressing modules down.")
        self.play(FadeIn(integ))
        hold(self)
        self.play(*[FadeOut(m) for m in (sq, com, com_l, ups, loops, integ, cap)])

        # 8. Recap
        lines = [
            "Modules approach their slots and snap when every pair is close.",
            "Each compliant weld resists motion and can break under load.",
            "The docked structure flies as one assembly.",
        ]
        rec = VGroup(*[label(t, INK, 0.43) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.26).shift(UP * 0.2)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = note([("Details: ", 0), ("docs/dev/dock.md", 1), (" and ", 0), ("docs/dev/realism/realism_actuators.md", 1),
                    (", section 5. Settings: ", 0), ("snap_gap, structure, bushing_*", 1), (".", 0)])
        self.play(FadeIn(src))
        self.wait(2.5)
