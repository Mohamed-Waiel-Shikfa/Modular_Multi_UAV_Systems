"""How the simulator models downwash (realism: full, aero: analytic).

High level only. Source of every number: docs/dev/realism/realism_aero.md, section 4 (rotor jets),
and modular_uav/physics/jet.py. Side view: z points down the screen, 1 scene unit = 5 cm.
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, mlabel, pace,
                   source_note, swap_caption, time_left, title)

A = np.sqrt(2) - 1  # profile constant a in u = u_c / (1 + a xi^2)^2


def profile(xi):
    return 1.0 / (1.0 + A * xi ** 2) ** 2


def rotor(width=1.0, color=THRUST):
    """A rotor seen from the side: a flat ellipse with a hub."""
    disk = Ellipse(width=width, height=0.12, color=color, stroke_width=3)
    hub = Dot(radius=0.04, color=color)
    return VGroup(disk, hub)


def module(n_rotors=2, span=2.4, color=MODULE):
    """A caged module from the side: a bar with rotors on top."""
    bar = Line(LEFT * span / 2, RIGHT * span / 2, color=color, stroke_width=5)
    xs = np.linspace(-span / 2 + 0.45, span / 2 - 0.45, n_rotors)
    rotors = VGroup(*[rotor(0.8).move_to([x, 0.12, 0]) for x in xs])
    return VGroup(bar, rotors)


SCENE = "Downwash"
# simulator clips shown after the animation: (file in clips/, caption, crop); see explainers/README.md
CLIPS = [
    ("downwash_tetradeca.mp4",
     "Simulator replay (realism: full): ten stacked modules. Smoke shows the air leaving each rotor.", VIEW_CROP),
    ("downwash_tetradeca.mp4",
     "The upper modules' jets hit the lower ones, which lose thrust. This case fails today (open item).", VIEW_CROP),
]


class Downwash(Scene):
    def construct(self):
        # 1. The question
        head = title("Downwash", "How the air from one module pushes on the module below it")
        pace(self, "Downwash: how the air from one module pushes on the module below it.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        top = module().shift(UP * 2.3)
        low = module().shift(DOWN * 1.6)
        self.play(Create(top), Create(low))
        cap = swap_caption(self, None, "A rotor lifts the drone by pushing air downward, and that air keeps moving.")
        stream = StreamLines(
            lambda p: np.array([0.08 * p[0], -1.6 * profile((p[0] / (0.45 + 0.12 * (2.3 - p[1])))), 0]),
            x_range=[-1.2, 1.2, 0.15], y_range=[-2.6, 2.1, 0.3], stroke_width=1.5, color=AIR,
            virtual_time=2.5, max_anchors_per_line=40, padding=0.5)
        self.add(stream)
        stream.start_animation(warm_up=True, flow_speed=1.4)
        hold(self)
        cap = swap_caption(self, cap, "A module flying below sits in that moving air, so the simulator has to model it.")
        hold(self)
        stream.end_animation()
        self.play(FadeOut(stream), FadeOut(low), FadeOut(top), FadeOut(cap))

        # 2. One rotor: the actuator disk
        r = rotor(2.0).shift(UP * 2.4)
        self.play(Create(r))
        cap = swap_caption(self, None, "The simulator treats each rotor as a flat disk that speeds up the air passing through it.")
        eq1 = MathTex(r"U_i = \sqrt{\frac{T}{2\rho A}}", color=INK).scale(0.8).to_edge(RIGHT, buff=1.8).shift(UP * 1.6)
        key = VGroup(MathTex(r"T\;\text{thrust of the rotor}", color=MUTED).scale(0.55), MathTex(r"\rho\;\text{air density}", color=MUTED).scale(0.55), MathTex(r"A\;\text{disk area}", color=MUTED).scale(0.55)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.12).next_to(eq1, DOWN, buff=0.35, aligned_edge=LEFT)
        # slipstream: contracts from the disk to half its area, speed doubles
        left = ParametricFunction(lambda t: [-1.0 * (1 / np.sqrt(2) + (1 - 1 / np.sqrt(2)) * np.exp(-3 * t)), 2.4 - 3.2 * t, 0],
                                  t_range=[0, 1], color=AIR)
        right = left.copy().flip(UP, about_point=ORIGIN)
        self.play(Write(eq1), FadeIn(key), Create(left), Create(right))
        self.wait(2)
        a1 = Arrow(UP * 2.1, UP * 1.3, color=AIR, buff=0, max_tip_length_to_length_ratio=0.25).shift(LEFT * 2.6)
        a1l = mlabel("at the disk", r"U_i", AIR).next_to(a1, LEFT, buff=0.15)
        a2 = Arrow(UP * 0.0, DOWN * 1.6, color=AIR, buff=0, max_tip_length_to_length_ratio=0.15).shift(LEFT * 2.6)
        a2l = mlabel("just below it", r"2U_i", AIR).next_to(a2, LEFT, buff=0.15)
        cap = swap_caption(self, cap, "Just below the disk, the stream narrows and the air reaches twice the speed it had at the disk.")
        self.play(GrowArrow(a1), FadeIn(a1l))
        self.play(GrowArrow(a2), FadeIn(a2l))
        hold(self)
        self.play(*[FadeOut(m) for m in (r, eq1, key, left, right, a1, a1l, a2, a2l, cap)])

        # 3. The jet spreads: same momentum, wider and slower
        cap = swap_caption(self, None, "Further down, the jet mixes with the still air around it. It gets wider and slower but keeps the same push.")
        ax = Axes(x_range=[-3, 3, 1], y_range=[0, 1.1, 0.5], x_length=6.5, y_length=1.6,
                  axis_config={"color": MUTED, "include_ticks": False}).shift(DOWN * 0.2)
        eq2 = MathTex(r"u = \frac{u_c}{(1 + a\,\xi^2)^2}", r"\qquad \xi = \frac{r}{r_{1/2}}", color=INK) \
            .scale(0.7).to_edge(UP, buff=0.5)
        self.play(Create(ax), Write(eq2))
        z = ValueTracker(0.0)

        def curve():
            half = 0.45 + 0.9 * z.get_value()          # half-width grows linearly with distance
            uc = 0.45 / half                           # centre speed falls as 1/width: momentum kept
            return ax.plot(lambda x: uc * profile(x / half), x_range=[-3, 3], color=AIR, stroke_width=4)

        bell = always_redraw(curve)
        dist = always_redraw(lambda: label(f"Distance below the rotor: {5 + 45 * z.get_value():.0f} cm", MUTED)
                             .next_to(ax, UP, buff=0.15))
        self.add(bell, dist)
        self.play(z.animate.set_value(1.0), run_time=5, rate_func=smooth)
        self.wait(1)
        note = label("The width grows in step with the distance, and the centre speed falls as the jet widens.", INK, 0.4).next_to(ax, DOWN, buff=0.35)
        self.play(FadeIn(note))
        hold(self, 1.5)
        self.play(*[FadeOut(m) for m in (ax, eq2, bell, dist, note, cap)])

        # 4. Four rotor jets merge into one module jet
        cap = swap_caption(self, None, "A module has four rotors, so it makes four jets.")
        xs = [-1.5, -0.5, 0.5, 1.5]
        rotors = VGroup(*[rotor(0.7).move_to([x, 2.6, 0]) for x in xs])
        self.play(Create(rotors))
        def cone(x0, w0, x1, w1, y0, y1, op):
            return Polygon([x0 - w0, y0, 0], [x0 + w0, y0, 0], [x1 + w1, y1, 0], [x1 - w1, y1, 0],
                           stroke_width=0, fill_color=AIR, fill_opacity=op)
        # each rotor jet: a cone that widens linearly; overlapping cones read as one merged jet below
        lines = VGroup(*[cone(x, 0.3, x, 0.8, 2.5, -0.2, 0.22) for x in xs])  # straight down, widening
        lines.add(cone(0, 2.3, 0, 2.9, -0.2, -2.2, 0.3))
        merge = DashedLine([-3.4, -0.2, 0], [5.0, -0.2, 0], color=MUTED, dash_length=0.12)
        merge_l = VGroup(label("Merged into one jet", MUTED), label("about 6.5 arm lengths down", MUTED), label("(Kiran et al., 2025)", MUTED)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.08).next_to([3.3, -0.2, 0], UP, buff=0.15).align_to([3.3, 0, 0], LEFT)
        self.play(Create(lines), run_time=2)
        self.play(Create(merge), FadeIn(merge_l))
        self.wait(1)
        cap = swap_caption(self, cap, "Close to the rotors the four jets are separate. Further down they blend into one.")
        hold(self)
        self.play(*[FadeOut(m) for m in (rotors, lines, merge, merge_l, cap)])

        # 5. The air takes time to arrive
        cap = swap_caption(self, None, "The air takes time to travel down, so a change at the top reaches the module below later.")
        top = module().shift(UP * 2.5)
        ruler = NumberLine(x_range=[0, 50, 10], length=4.6, rotation=-PI / 2, color=MUTED,
                           include_numbers=False).shift(RIGHT * 3.2 + UP * 0.0)
        marks = VGroup()
        for cm, ms in ((10, 16), (30, 71), (50, 163)):
            p = ruler.n2p(cm)
            marks.add(VGroup(Dot(p, color=AIR, radius=0.05),
                             label(f"{cm} cm below: {ms} ms", INK, 0.36).next_to(p, RIGHT, buff=0.15)))
        self.play(Create(top), Create(ruler))
        pulse = Rectangle(width=2.0, height=0.22, color=AIR, fill_opacity=0.5, stroke_width=0).move_to(UP * 2.2)
        self.play(FadeIn(pulse))
        for i, m in enumerate(marks):
            target = [0, m[0].get_center()[1], 0]
            self.play(pulse.animate.move_to(target).stretch_to_fit_width(2.0 + 0.9 * (i + 1)),
                      FadeIn(m), run_time=[0.6, 1.0, 1.4][i], rate_func=rate_functions.ease_out_quad)
        self.wait(1)
        meas = label("Delays measured in the simulator after a 10% thrust step", MUTED).next_to(ruler, DOWN, buff=0.25) \
            .shift(LEFT * 1.6)
        self.play(FadeIn(meas))
        cap = swap_caption(self, cap, "When the upper module tilts or dips, its jet moves, and the module below feels it late.")
        hold(self)
        self.play(*[FadeOut(m) for m in (top, ruler, marks, pulse, meas, cap)])

        # 6. Gusts
        cap = swap_caption(self, None, "The jet is turbulent. Its speed varies at random by about 20 to 25% of the local speed.")
        grid = VGroup()
        rng = np.random.default_rng(0)
        pts = [np.array([x, y, 0]) for x in np.linspace(-2.5, 2.5, 9) for y in np.linspace(-1.5, 1.8, 6)]
        t = ValueTracker(0)

        def gusts():
            g = VGroup()
            k = int(t.get_value() * 6)
            r2 = np.random.default_rng(k)
            for p in pts:
                mean = 0.75 * profile(p[0] / 1.6)
                d = np.array([0.22 * mean * r2.standard_normal(), -mean * (1 + 0.25 * r2.standard_normal()), 0])
                g.add(Arrow(p, p + 0.8 * d, buff=0, color=AIR, stroke_width=2.5, max_tip_length_to_length_ratio=0.3,
                            stroke_opacity=0.4 + 0.6 * mean))
            return g

        field = always_redraw(gusts)
        self.add(field)
        self.play(t.animate.set_value(4), run_time=max(4, time_left(self)), rate_func=linear)
        cap = swap_caption(self, cap, "These values come from measurements of real jets. They are not noise added to make flight look rough.")
        self.play(t.animate.set_value(7), run_time=max(3, time_left(self) + 0.4), rate_func=linear)
        self.remove(field)
        self.play(FadeOut(cap))

        # 7. What the lower module feels
        cap = swap_caption(self, None, "The module below feels the jet in two ways.")
        top = module().shift(UP * 1.5)   # below the two-line list at the top
        low = module().shift(DOWN * 1.7)
        jet = VGroup(*[Line([x, 1.3, 0], [x * 1.4, -1.5, 0], color=AIR, stroke_width=2, stroke_opacity=0.6)
                       for x in np.linspace(-0.9, 0.9, 7)])
        self.play(Create(top), Create(low), Create(jet))
        one = label("1. Air flowing down through its rotors lowers the thrust each one makes.", INK, 0.4).to_edge(UP, buff=0.8)
        two = label("2. Air hitting its frame drags it downward.", INK, 0.4).next_to(one, DOWN, buff=0.15, aligned_edge=LEFT)
        lost = VGroup(*[Arrow(r.get_center(), r.get_center() + UP * 1.1, buff=0, color=THRUST, stroke_width=6)
                        for r in low[1]])
        push = Arrow(low.get_center() + DOWN * 0.1, low.get_center() + DOWN * 0.9, buff=0, color=ALERT)
        self.play(FadeIn(one, shift=DOWN * 0.1), GrowArrow(lost[0]), GrowArrow(lost[1]))
        self.play(lost.animate.scale(0.6, about_edge=DOWN))
        self.play(FadeIn(two, shift=DOWN * 0.1), GrowArrow(push))
        hold(self)
        cap = swap_caption(self, cap, "To hold its height, the controller spins the rotors faster. Next, the same thing in the simulator.")
        hold(self)
        self.play(*[FadeOut(m) for m in (top, low, jet, one, two, lost, push, cap)])

        # 8. Recap
        lines = [
            "Each rotor is a disk that doubles the air speed just below it.",
            "The jet widens and slows as it goes down, and keeps its momentum.",
            "A module's four rotor jets blend into one jet.",
            "The air reaches the module below after a delay, and it gusts.",
            "The module below loses rotor thrust and is dragged down.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/dev/realism/realism_aero.md, section 4. Setting: aero.")
        self.play(FadeIn(src))
        self.wait(2.5)
