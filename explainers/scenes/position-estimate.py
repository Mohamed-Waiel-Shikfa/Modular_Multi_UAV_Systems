"""How each module knows where it is under realism: full: IMU, positioning, the onboard EKF, and the lag.


High level only. Sources of every number:
- docs/dev/realism/realism_sensing.md (pipeline: IMU sample, EKF predict every substep, positioning updates;
  BMI088 as on the Crazyflie 2.1; raw = M true + b + n; firmware low-pass filters 80 Hz gyro, 30 Hz
  accelerometer; mocap 100 Hz, 17 ms, 0.1 mm jitter; Lighthouse 30 Hz, 0.3 mm jitter, 2 cm bias;
  UWB 100 Hz, 10 cm; error-state EKF after the Crazyflie firmware, batched; each pose fused as if current,
  so the estimate lags by about v x latency)
- docs/realism.md (controllers fly on the estimate; checks and logs judge the truth)
- modular_uav/sensing/ (imu.py, positioning.py, estimator.py), modular_uav/config/fields.py (defaults:
  positioning mocap, mocap_hz 100, mocap_latency 0.017, mocap_jitter 1e-4, lighthouse_hz 30, lighthouse_jitter
  3e-4, lighthouse_bias 0.02, uwb_hz 100, uwb_std 0.1, estimator ekf, imu_gyro_lpf_hz 80, imu_acc_lpf_hz 30,
  physics_hz 960; positioning none drifts)
- docs/dev/realism/realism_viz.md (the replay's dashed estimate cage, offset drawn x10; the dotted
  estimate-to-truth line in the position error plot)
- snap_gap 3 cm: summary.json checks of the gallery docking runs.
The 8.5 mm lag at 0.5 m/s is derived here (0.5 m/s x 17 ms). The EKF drawing in section 5 is a sketch, not data.
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, caption, hold, label, mlabel, pace,
                   source_note, swap_caption, time_left, title)


def module(span=2.0, color=MODULE):
    """A module from the side: a bar with two rotors on top."""
    bar = Line(LEFT * span / 2, RIGHT * span / 2, color=color, stroke_width=5)
    rotors = VGroup(*[VGroup(Ellipse(width=0.7, height=0.1, color=THRUST, stroke_width=3),
                             Dot(radius=0.035, color=THRUST)).move_to([x, 0.12, 0])
                      for x in (-span / 2 + 0.4, span / 2 - 0.4)])
    return VGroup(bar, rotors)


def ghost(span=2.0):
    """The estimate: the same module, dashed, in the data colour."""
    m = module(span)
    return VGroup(DashedVMobject(m[0], num_dashes=12), *[DashedVMobject(r[0], num_dashes=10) for r in m[1]]) \
        .set_color(AIR)


# EKF sketch (section 5): truth, estimate drifting on the IMU between fixes, pulled back at each fix
FIX_DT = 0.25
DRIFT = [0.35, -0.45, 0.5, 0.3, -0.4, 0.45, -0.35, 0.4, -0.3]


def truth(t):
    return 0.6 * np.sin(1.5 * t)


def est_err(t):
    """Estimate minus truth: grows on the IMU alone, shrinks to 30 % at each fix."""
    e0 = 0.05
    k = 0
    while (k + 1) * FIX_DT <= t and k < len(DRIFT) - 1:
        e0 = 0.3 * (e0 + DRIFT[k] * FIX_DT)
        k += 1
    return e0 + DRIFT[k] * (t - k * FIX_DT)


def band(t):
    """Uncertainty half-width: grows between fixes, shrinks at each fix."""
    return 0.05 + 0.5 * (t % FIX_DT)


SCENE = "PositionEstimate"
# simulator clips shown after the animation: (file in clips/, caption, crop); see explainers/README.md
CLIPS = [
    ("position-estimate_hover.mp4",
     "Simulator replay: one module takes off and hovers on Lighthouse. The dashed cage is its estimate.",
     "iw:ih:0:0"),
    ("position-estimate_hover.mp4",
     "The estimate is drawn ten times further from the truth than it is, so millimetres become visible.",
     "iw:ih:0:0"),
    ("position-estimate_tetra.mp4",
     "Four modules dock on motion capture. The dotted line in the error plot is the estimate's error.",
     "iw:ih:0:0"),
]


class PositionEstimate(Scene):
    def construct(self):
        # 1. The question
        head = title("Position estimate", "How each module knows where it is")
        pace(self, "Position estimate: how each module knows where it is.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 2. Truth and estimate
        true_m = module().move_to([-0.3, 0.6, 0])
        est_m = ghost().move_to([0.25, 0.8, 0])
        t_l = label("True module", MODULE).next_to(true_m, DOWN, buff=0.45).shift(LEFT * 0.5)
        e_l = label("Its estimate", AIR).next_to(est_m, UP, buff=0.45).shift(RIGHT * 0.5)
        self.play(Create(true_m), FadeIn(t_l))
        cap = swap_caption(self, None, "The simulator knows exactly where each module is. We call that the true state.")
        hold(self)
        cap = swap_caption(self, cap, "A real drone does not. It works out its position from its sensors, and that guess is the estimate.")
        self.play(Create(est_m), FadeIn(e_l))
        hold(self)
        cap = swap_caption(self, cap, "Under realism: full, the controller flies on the estimate. The checks and logs judge the true state.")
        hold(self)
        self.play(*[FadeOut(m) for m in (true_m, est_m, t_l, e_l, cap)])

        # 3. The IMU
        cap = swap_caption(self, None, "Each module carries a BMI088 motion sensor, the same chip as on the Crazyflie 2.1.")
        chip = VGroup(Square(side_length=1.3, color=AIR, stroke_width=3), label("BMI088", AIR, 0.38)).move_to([-4.6, 1.1, 0])
        what = VGroup(label("Measures how fast it turns", INK), label("and how it accelerates", INK)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.08).next_to(chip, DOWN, buff=0.3)
        self.play(FadeIn(chip), FadeIn(what))
        ax = Axes(x_range=[0, 1, 0.25], y_range=[-1, 1, 0.5], x_length=6.4, y_length=2.4,
                  axis_config={"color": MUTED, "include_ticks": False}).move_to([2.4, 1.1, 0])
        xl = label("time", MUTED).next_to(ax.x_axis, DOWN, buff=0.12).align_to(ax, RIGHT)
        rng = np.random.default_rng(1)
        xs = np.linspace(0, 1, 160)
        clean = 0.45 * np.sin(2 * np.pi * 1.3 * xs)
        raw = clean + 0.06 + 0.28 * rng.standard_normal(xs.size)          # bias plus white noise
        filt = np.copy(raw)
        for i in range(1, xs.size):                                        # a low-pass filter, for the drawing
            filt[i] = filt[i - 1] + 0.18 * (raw[i] - filt[i - 1])
        raw_g = VMobject(color=MUTED, stroke_width=1.5).set_points_as_corners([ax.c2p(x, y) for x, y in zip(xs, raw)])
        filt_g = VMobject(color=AIR, stroke_width=3.5).set_points_smoothly([ax.c2p(x, y) for x, y in zip(xs, filt)])
        key = VGroup(label("Raw samples, 960 per second", MUTED), label("After the firmware filter", AIR)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.1).next_to(ax, DOWN, buff=0.4).align_to(ax, LEFT)
        self.play(Create(ax), FadeIn(xl))
        self.play(Create(raw_g), FadeIn(key[0]), run_time=1.5)
        eq = MathTex(r"\text{raw} = M\,x_{\text{true}} + b + n", color=INK).scale(0.7).move_to([2.4, -1.7, 0])
        eq_key = VGroup(mlabel("small scale and axis errors", r"M"), mlabel("bias that drifts slowly", r"b"),
                        mlabel("random noise", r"n")).arrange(RIGHT, buff=0.5).next_to(eq, DOWN, buff=0.2)
        cap = swap_caption(self, cap, "Its readings carry the chip's measured noise, a slowly drifting bias and small scale errors.")
        self.play(Write(eq), FadeIn(eq_key))
        hold(self)
        cap = swap_caption(self, cap, "The firmware smooths them with low-pass filters: 80 Hz for turning, 30 Hz for acceleration.")
        self.play(Create(filt_g), FadeIn(key[1]))
        hold(self)
        cap = swap_caption(self, cap, "The IMU alone is not enough. Its small errors add up, and the position drifts away.")
        hold(self)
        self.play(*[FadeOut(m) for m in (chip, what, ax, xl, raw_g, filt_g, key, eq, eq_key, cap)])

        # 4. Positioning systems: rate, delay, noise
        cap = swap_caption(self, None, "So a positioning system also measures each module from outside, a number of times per second.")
        rows = [("System", "Rate", "Delay", "Noise"),
                ("Motion capture (default)", "100 Hz", "17 ms", "0.1 mm"),
                ("Lighthouse", "30 Hz", "none", "0.3 mm, and 2 cm bias"),
                ("UWB radio", "100 Hz", "none", "10 cm")]
        xs_col = [-5.6, -0.6, 1.3, 3.0]
        table = VGroup()
        for r, row in enumerate(rows):
            g = VGroup()
            for c, (x, s) in enumerate(zip(xs_col, row)):
                col = MUTED if r == 0 else (INK if c == 0 else AIR)
                g.add(label(s, col, 0.4).move_to([x, 2.0 - 0.55 * r, 0], aligned_edge=LEFT))
            table.add(g)
        rule = Line([-5.6, 1.72, 0], [6.4, 1.72, 0], color=MUTED, stroke_width=1.5)
        self.play(FadeIn(table[0]), Create(rule))
        for g in table[1:]:
            self.play(FadeIn(g, shift=RIGHT * 0.1), run_time=0.5)
        hold(self)
        # a 50 ms timeline: IMU samples, motion-capture frames, and one frame's 17 ms delay
        tl = NumberLine(x_range=[0, 50, 10], length=9.0, color=MUTED, include_numbers=False).move_to([0.3, -1.6, 0])
        tl_l = label("50 ms of flight", MUTED).next_to(tl, DOWN, buff=0.15).align_to(tl, RIGHT)
        imu_ticks = VGroup(*[Line(tl.n2p(t) + DOWN * 0.08, tl.n2p(t) + UP * 0.08, color=MUTED, stroke_width=1.5)
                             for t in np.arange(0, 50.01, 1000 / 960)])
        imu_l = label("IMU", MUTED).next_to(tl, LEFT, buff=0.3)
        frames = VGroup(*[Dot(tl.n2p(t) + UP * 0.55, color=AIR, radius=0.07) for t in (0, 10, 20, 30, 40, 50)])
        fr_l = label("Motion capture", AIR).next_to(frames[0], LEFT, buff=0.3)
        cap = swap_caption(self, cap, "Motion capture sees every module 100 times a second, but each picture reaches the drone 17 ms later.")
        self.play(Create(tl), FadeIn(tl_l), Create(imu_ticks), FadeIn(imu_l), run_time=1.2)
        self.play(FadeIn(frames), FadeIn(fr_l))
        delay = CurvedArrow(tl.n2p(10) + UP * 0.68, tl.n2p(27) + UP * 0.68, angle=-PI / 3, color=AIR)
        used = Dot(tl.n2p(27) + UP * 0.55, color=AIR, radius=0.07).set_fill(opacity=0).set_stroke(AIR, 3)
        d_l = label("used 17 ms later", AIR).next_to(delay, UP, buff=0.1)
        self.play(Create(delay), FadeIn(used), FadeIn(d_l))
        hold(self)
        self.play(*[FadeOut(m) for m in (table, rule, tl, tl_l, imu_ticks, imu_l, frames, fr_l, delay, used, d_l, cap)])

        # 5. The EKF: predict with the IMU, correct with positioning
        cap = swap_caption(self, None, "A Kalman filter, as in the Crazyflie firmware, combines the two for every module at once.")
        ax = Axes(x_range=[0, 2, 0.25], y_range=[-1, 1, 0.5], x_length=9.0, y_length=3.6,
                  axis_config={"color": MUTED, "include_ticks": False}).move_to([0.2, 0.6, 0])
        xl = label("time", MUTED).next_to(ax.x_axis, DOWN, buff=0.12).align_to(ax, RIGHT)
        yl = label("position", MUTED).next_to(ax.y_axis, UP, buff=0.12)
        tru = ax.plot(truth, x_range=[0, 2], color=MODULE, stroke_width=4)
        ts = np.linspace(0, 2 - 1e-6, 801)
        est_pts = [ax.c2p(t, truth(t) + est_err(t)) for t in ts]
        est = VMobject(color=AIR, stroke_width=3).set_points_as_corners(est_pts)
        up = [ax.c2p(t, truth(t) + est_err(t) + band(t)) for t in ts]
        dn = [ax.c2p(t, truth(t) + est_err(t) - band(t)) for t in ts]
        unc = Polygon(*up, *dn[::-1], stroke_width=0, fill_color=AIR, fill_opacity=0.18)
        fixes = VGroup(*[Dot(ax.c2p(k * FIX_DT, truth(k * FIX_DT)), color=INK, radius=0.06)
                         for k in range(1, 8)])
        key = VGroup(label("True position", MODULE), label("Estimate, with its uncertainty", AIR),
                     label("Position fix", INK)).arrange(RIGHT, buff=0.6).next_to(ax, DOWN, buff=0.45)
        self.play(Create(ax), FadeIn(xl), FadeIn(yl))
        self.play(Create(tru), FadeIn(key[0]))
        hold(self)
        cap = swap_caption(self, cap, "Between fixes, it predicts the motion from the IMU alone, and its uncertainty grows.")
        self.play(Create(est), FadeIn(unc), FadeIn(key[1]), run_time=3, rate_func=linear)
        hold(self)
        cap = swap_caption(self, cap, "When a position fix arrives, it pulls the estimate back toward it, and the uncertainty shrinks.")
        self.play(LaggedStart(*[FadeIn(f, scale=1.5) for f in fixes], lag_ratio=0.2), FadeIn(key[2]))
        hold(self)
        self.play(*[FadeOut(m) for m in (ax, xl, yl, tru, est, unc, fixes, key, cap)])

        # 6. The lag
        cap = swap_caption(self, None, "The firmware uses each fix as if it were new. But it is 17 ms old, so a moving module's estimate trails behind it.")
        x0 = -4.0
        tr = ValueTracker(0.0)
        lag = 0.55
        mov = always_redraw(lambda: module().move_to([x0 + tr.get_value(), 0.8, 0]))
        gh = always_redraw(lambda: ghost().move_to([x0 + max(0.0, tr.get_value() - lag), 0.8, 0]))
        vel = always_redraw(lambda: Arrow(mov.get_right() + RIGHT * 0.1, mov.get_right() + RIGHT * 1.0, buff=0,
                                          color=INK, stroke_width=4))
        v_l = always_redraw(lambda: MathTex("v", color=INK).scale(0.7).next_to(vel, UP, buff=0.1))
        self.add(mov, gh)
        self.play(tr.animate.set_value(5.0), run_time=3, rate_func=smooth)
        self.add(vel, v_l)
        gap = Brace(Line([x0 + 5.0 - lag, 0, 0], [x0 + 5.0, 0, 0]), DOWN, color=AIR).shift(DOWN * 0.05 + UP * 0.35)
        gap_l = MathTex(r"\text{lag} \approx v \times 17\ \text{ms}", color=INK).scale(0.7).next_to(gap, DOWN, buff=0.2)
        ex = label("At 0.5 m/s, that is about 8.5 mm.", MUTED).next_to(gap_l, DOWN, buff=0.2)
        self.play(FadeIn(gap), Write(gap_l))
        self.play(FadeIn(ex))
        hold(self)
        self.play(*[FadeOut(m) for m in (mov, gh, vel, v_l, gap, gap_l, ex, cap)])

        # 7. Why it matters
        cap = swap_caption(self, None, "The controller can only fix the errors it sees. A noisy or late estimate gives noisy or late rotor commands.")
        slot = DashedVMobject(Square(side_length=1.2, color=MUTED), num_dashes=24).move_to([1.2, 0.8, 0])
        a = module(span=1.2).move_to([-2.2, 0.8, 0])
        b = module(span=1.2).move_to([0.0, 0.8, 0])
        g_b = ghost(span=1.2).move_to([0.12, 0.88, 0])
        snap = Brace(Line([0.6, 0, 0], [0.6 + 1.2, 0, 0]), UP, color=MUTED).next_to(slot, UP, buff=0.15)
        snap_l = label("Within 3 cm of its slot, a module snaps on", MUTED).next_to(snap, UP, buff=0.12)
        self.play(Create(a), Create(b), Create(g_b), Create(slot))
        self.play(FadeIn(snap), FadeIn(snap_l))
        hold(self)
        cap = swap_caption(self, cap, "Docking needs modules to meet within 3 cm, so a few millimetres of estimate error matter.")
        self.play(b.animate.shift(RIGHT * 1.2), g_b.animate.shift(RIGHT * 1.12), run_time=2)
        hold(self)
        self.play(*[FadeOut(m) for m in (slot, a, b, g_b, snap, snap_l, cap)])

        # 8. Recap
        lines = [
            "The controller flies on an estimate, and the checks judge the truth.",
            "The BMI088 IMU is fast but noisy, and alone it drifts.",
            "Motion capture, Lighthouse or UWB fix the position, a bit late.",
            "A Kalman filter predicts with the IMU and corrects with each fix.",
            "A late fix makes the estimate trail a moving module.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/dev/realism/realism_sensing.md. Settings: positioning, estimator.")
        self.play(FadeIn(src))
        self.wait(2.5)
