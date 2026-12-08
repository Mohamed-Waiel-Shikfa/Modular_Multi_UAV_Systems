"""What realism: full adds compared with realism: ideal, as one signal path (controller to rotor to body to sensors).

High level only. Sources of every number:
- docs/realism.md (user guide: what full adds, 72 ms spin-up, 8-bit PWM, control 480 Hz, physics 960 Hz)
- docs/dev/realism/README.md (the advisors' "too smooth" finding, scorecard 10 of 13, ablation ranking:
  motor lag first)
- docs/dev/realism/realism_actuators.md, sections 1-3 (spin-up tau_rise 0.072 s, drag-limited spin-down
  d omega/dt = -c (omega^2 - omega_ss^2) with c = 5.0e-3, about 63 ms near hover; PWM duty d = V_need / v_bat,
  8 bits; 1-RC Thevenin battery with r0 0.11 ohm, r1 0.053 ohm, tau1 1.0 s; bench 3.69 V at hover and
  3.31 V at full thrust; thrust-to-weight 2.22 full and 1.85 at 20 % charge; spread kf 5 %, tilt 1 deg,
  mass 2 %, CoM 1 mm; imbalance is IMU input only)
- modular_uav/config/fields.py (defaults: motor_tau_rise 0.072, motor_fall_coeff 5.0e-3, pwm_bits 8,
  battery_r0 0.11, battery_r1 0.053, battery_tau1 1.0, spread_kf 0.05, spread_tilt_deg 1.0, spread_mass 0.02,
  spread_com_mm 1.0, physics_hz 960, freq 480 under full)
- modular_uav/physics/actuators.py (the spin-up and closed-form spin-down used to draw the rotor-speed curve)
The rotor-speed curve is the scorecard's motor step (0.04 N to 0.10 N and back) with the upstream CF2X
KF = 3.16e-10 N/rpm^2.
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, caption, hold, label, mlabel, pace,
                   source_note, swap_caption, time_left, title)

KF = 3.16e-10 * (60 / (2 * np.pi)) ** 2   # N/(rad/s)^2, upstream CF2X thrust coefficient
TAU = 0.072                                # s, motor_tau_rise
FALL_C = 5.0e-3                            # 1/(rad/s)/s, motor_fall_coeff
W_LO, W_HI = np.sqrt(0.04 / KF), np.sqrt(0.10 / KF)   # rad/s, the scorecard motor step
T_UP, T_DOWN = 0.05, 0.33                  # s, when the command steps up and down in the drawing


def rotor_speed(t):
    """Rotor speed (rad/s) of the modelled motor: first-order spin-up, drag-limited spin-down (actuators.py)."""
    if t < T_UP:
        return W_LO
    w_top = W_HI + (W_LO - W_HI) * np.exp(-(T_DOWN - T_UP) / TAU)
    if t < T_DOWN:
        return W_HI + (W_LO - W_HI) * np.exp(-(t - T_UP) / TAU)
    g = (w_top - W_LO) / (w_top + W_LO) * np.exp(-2 * FALL_C * W_LO * (t - T_DOWN))
    return W_LO * (1 + g) / (1 - g)


def block(lines, color, w=2.6, h=0.95):
    rect = RoundedRectangle(corner_radius=0.12, width=w, height=h, stroke_color=color, stroke_width=3)
    text = VGroup(*[label(s, INK, 0.36) for s in lines]).arrange(DOWN, buff=0.08).move_to(rect)
    return VGroup(rect, text)


def module(span=2.0, color=MODULE, tilt=0.0):
    """A module from the side: a bar with two rotors on top."""
    bar = Line(LEFT * span / 2, RIGHT * span / 2, color=color, stroke_width=5)
    rotors = VGroup(*[VGroup(Ellipse(width=0.7, height=0.1, color=THRUST, stroke_width=3),
                             Dot(radius=0.035, color=THRUST)).move_to([x, 0.12, 0])
                      for x in (-span / 2 + 0.4, span / 2 - 0.4)])
    return VGroup(bar, rotors).rotate(tilt)


def resistor(a, b, n=6, amp=0.13):
    a, b = np.array(a, float), np.array(b, float)
    d = b - a
    nrm = np.array([-d[1], d[0], 0]) / np.linalg.norm(d)
    pts = [a + d * 0.15]
    for k in range(n):
        pts.append(a + d * (0.15 + 0.7 * (k + 0.5) / n) + nrm * amp * (1 if k % 2 == 0 else -1))
    pts.append(a + d * 0.85)
    return VGroup(Line(a, pts[0]), VMobject().set_points_as_corners(pts), Line(pts[-1], b)).set_color(INK) \
        .set_stroke(width=3)


SCENE = "RealismPipeline"
# simulator clips shown after the animation: (file in clips/, caption, crop); see explainers/README.md
CLIPS = [
    ("realism-pipeline_ideal.mp4",
     "Simulator replay, realism: ideal. Four modules dock. The rotor command plot stays smooth.",
     "iw:ih:0:0"),
    ("realism-pipeline_full.mp4",
     "The same run under realism: full. The rotor commands jitter, as they do on a real drone.",
     "iw:ih:0:0"),
]


class RealismPipeline(Scene):
    def construct(self):
        # 1. The question
        head = title("Realism: full", "What the simulator adds so a flight looks like a real Crazyflie")
        pace(self, "Realism full: what the simulator adds so a flight looks like a real Crazyflie.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 2. Ideal versus full, as one signal path
        ctrl = block(["Controller"], AIR).move_to([-5.0, 1.6, 0])
        pwm = block(["PWM duty"], AIR).move_to([-1.7, 1.6, 0])
        motor = block(["Motor"], THRUST).move_to([1.6, 1.6, 0])
        thrust = block(["Thrust and air"], THRUST).move_to([4.9, 1.6, 0])
        body = block(["Module body"], MODULE).move_to([4.9, -1.2, 0])
        sens = block(["IMU and", "positioning"], AIR).move_to([0.0, -1.2, 0])
        est = block(["Estimator"], AIR).move_to([-5.0, -1.2, 0])
        batt = block(["Battery"], THRUST, w=2.0, h=0.75).move_to([1.6, 0.2, 0])

        ideal_top = VGroup(DashedLine(ctrl.get_right(), [4.9, 1.6, 0], color=MUTED, dash_length=0.12),
                           Arrow([4.9, 1.6, 0], body.get_top(), buff=0, color=MUTED, stroke_width=3))
        ideal_bot = Arrow(body.get_left(), [ctrl.get_x(), -1.2, 0], buff=0, color=MUTED, stroke_width=3)
        ideal_up = Arrow([ctrl.get_x(), -1.2, 0], ctrl.get_bottom(), buff=0, color=MUTED, stroke_width=3)
        t_lab = label("The rotors give exactly the asked thrust, at once.", MUTED).next_to(ideal_top[0], UP, buff=0.55)
        s_lab = label("The controller reads the true state.", MUTED).next_to(ideal_bot, DOWN, buff=0.2)
        self.play(FadeIn(ctrl), FadeIn(body))
        cap = swap_caption(self, None, "The physics and sensors both affect how a simulated flight looks.")
        self.play(Create(ideal_top), FadeIn(t_lab))
        self.play(GrowArrow(ideal_bot), GrowArrow(ideal_up), FadeIn(s_lab))
        hold(self)
        cap = swap_caption(self, cap, "Under realism: ideal, a command turns into thrust at once, and the controller knows the exact state.")
        hold(self)

        def arrow(a, b, color=MUTED):
            return Arrow(a, b, buff=0.08, color=color, stroke_width=3, max_tip_length_to_length_ratio=0.2)

        path = VGroup(arrow(ctrl.get_right(), pwm.get_left()), arrow(pwm.get_right(), motor.get_left()),
                      arrow(motor.get_right(), thrust.get_left()), arrow(thrust.get_bottom(), body.get_top()),
                      arrow(body.get_left(), sens.get_right()), arrow(sens.get_left(), est.get_right()),
                      arrow(est.get_top(), ctrl.get_bottom()), arrow(batt.get_top(), motor.get_bottom(), THRUST))
        cap = swap_caption(self, cap, "Realism: full puts the parts of a real Crazyflie 2.1 between the command and the state.")
        self.play(FadeOut(ideal_top), FadeOut(ideal_bot), FadeOut(ideal_up), FadeOut(t_lab), FadeOut(s_lab))
        for blk, arr in ((pwm, path[0]), (motor, path[1]), (thrust, path[2]), (None, path[3]), (sens, path[4]),
                         (est, path[5]), (None, path[6])):
            anims = [GrowArrow(arr)] + ([FadeIn(blk)] if blk is not None else [])
            self.play(*anims, run_time=0.45)
        self.play(FadeIn(batt), GrowArrow(path[7]))
        hold(self)
        cap = swap_caption(self, cap, "We follow one command around this loop, one part at a time.")
        hold(self)
        self.play(*[FadeOut(m) for m in (ctrl, pwm, motor, thrust, body, sens, est, batt, path, cap)])

        # 3. Command to PWM duty
        cap = swap_caption(self, None, "The controller asks each rotor for a thrust. The firmware turns it into a duty cycle: the share of time the motor is on.")
        ax = Axes(x_range=[0, 1, 0.25], y_range=[0, 1, 0.25], x_length=6.0, y_length=3.0,
                  axis_config={"color": MUTED, "include_ticks": False}).shift(LEFT * 2.2 + UP * 0.6)
        xl = label("time", MUTED).next_to(ax.x_axis, DOWN, buff=0.15)
        yl = label("duty", MUTED).next_to(ax.y_axis, UP, buff=0.12)
        smooth_f = lambda x: 0.5 + 0.3 * np.sin(2 * np.pi * 1.2 * x)
        asked = ax.plot(smooth_f, x_range=[0, 1], color=AIR, stroke_width=3)
        steps = 10   # drawn coarser than the real 256 levels so the steps can be seen
        quant = ax.plot(lambda x: np.floor(smooth_f(x) * steps) / steps, x_range=[0, 1, 0.002], color=THRUST,
                        stroke_width=3, use_smoothing=False, discontinuities=None)
        key = VGroup(label("Asked by the controller", AIR), label("What the motor gets (steps drawn larger)", THRUST)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.1).next_to(ax, DOWN, buff=0.5).align_to(ax, LEFT)
        eq = MathTex(r"d = \frac{V_{\text{need}}}{v_{\text{bat}}}", color=INK).scale(0.85).move_to([4.6, 1.6, 0])
        eq_key = VGroup(mlabel("duty cycle", r"d"), mlabel("voltage the thrust needs", r"V_{\text{need}}"),
                        mlabel("battery voltage now", r"v_{\text{bat}}")) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.12).next_to(eq, DOWN, buff=0.35)
        self.play(Create(ax), FadeIn(xl), FadeIn(yl))
        self.play(Create(asked), FadeIn(key[0]))
        hold(self)
        cap = swap_caption(self, cap, "The motor timer has 8 bits, so the duty can take only 256 values.")
        self.play(Create(quant), FadeIn(key[1]))
        hold(self)
        cap = swap_caption(self, cap, "The firmware divides by the battery voltage, so the thrust stays the same as the battery drains.")
        self.play(Write(eq), FadeIn(eq_key))
        hold(self)
        self.play(*[FadeOut(m) for m in (ax, xl, yl, asked, quant, key, eq, eq_key, cap)])

        # 4. Motor lag
        cap = swap_caption(self, None, "A real rotor cannot change speed at once. It takes about 72 milliseconds to spin up.")
        ax = Axes(x_range=[0, 0.6, 0.1], y_range=[0, 20, 5], x_length=8.0, y_length=3.4,
                  axis_config={"color": MUTED, "include_ticks": False}).shift(LEFT * 1.4 + UP * 0.5)
        xl = label("time, 0.6 s in all", MUTED).next_to(ax.x_axis, DOWN, buff=0.15)
        yl = label("rotor speed", MUTED).next_to(ax.y_axis, UP, buff=0.12)
        krpm = 60 / (2 * np.pi) / 1000
        cmd = ax.plot(lambda t: (W_HI if T_UP <= t < T_DOWN else W_LO) * krpm, x_range=[0, 0.6, 0.001],
                      color=MUTED, stroke_width=3, use_smoothing=False)
        cmd = DashedVMobject(cmd, num_dashes=60)
        real = ax.plot(lambda t: rotor_speed(t) * krpm, x_range=[0, 0.6, 0.002], color=THRUST, stroke_width=4)
        key = VGroup(label("Ideal rotor command", MUTED), label("Modelled rotor", THRUST)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.1).next_to(ax, RIGHT, buff=0.3).shift(UP * 1.0)
        self.play(Create(ax), FadeIn(xl), FadeIn(yl))
        self.play(Create(cmd), FadeIn(key[0]))
        self.play(Create(real), FadeIn(key[1]), run_time=2.5)
        p63 = ax.c2p(T_UP + TAU, rotor_speed(T_UP + TAU) * krpm)
        mark = VGroup(DashedLine(ax.c2p(T_UP + TAU, 0), p63, color=INK, dash_length=0.08), Dot(p63, color=INK, radius=0.05))
        rise = MathTex(r"\tau_{\text{rise}} = 72\ \text{ms}", color=INK).scale(0.65).next_to(p63, RIGHT, buff=0.25).shift(DOWN * 0.3)
        self.play(Create(mark), Write(rise))
        hold(self)
        fall = MathTex(r"\dot\omega = -c\,(\omega^2 - \omega_{\text{ss}}^2)", color=INK).scale(0.65) \
            .move_to([4.4, -0.15, 0])
        fall_key = mlabel("new steady speed", r"\omega_{\text{ss}}").next_to(fall, DOWN, buff=0.15).align_to(fall, LEFT)
        cap = swap_caption(self, cap, "It has no brake either. Only air drag slows it down, which takes about 63 milliseconds near hover.")
        self.play(Write(fall), FadeIn(fall_key))
        hold(self)
        cap = swap_caption(self, cap, "Tests found this lag is the biggest single difference from the old simulator.")
        hold(self)
        self.play(*[FadeOut(m) for m in (ax, xl, yl, cmd, real, key, mark, rise, fall, fall_key, cap)])

        # 5. Battery sag
        cap = swap_caption(self, None, "The battery is modelled as a simple circuit. Its voltage drops while the motors draw current.")
        top, bot, xs, xt = 1.4, -0.9, -4.6, 2.2
        src = VGroup(Circle(radius=0.42, color=INK, stroke_width=3), MathTex(r"\text{OCV}", color=INK).scale(0.5)) \
            .move_to([xs, (top + bot) / 2, 0])
        r0 = resistor([xs + 1.0, top, 0], [xs + 2.6, top, 0])
        px0, px1 = xs + 3.4, xs + 5.4
        r1 = resistor([px0 + 0.3, top + 0.55, 0], [px1 - 0.3, top + 0.55, 0])
        cx = (px0 + px1) / 2
        c1 = VGroup(Line([px0 + 0.3, top - 0.55, 0], [cx - 0.08, top - 0.55, 0]),
                    Line([cx - 0.08, top - 0.8, 0], [cx - 0.08, top - 0.3, 0]),
                    Line([cx + 0.08, top - 0.8, 0], [cx + 0.08, top - 0.3, 0]),
                    Line([cx + 0.08, top - 0.55, 0], [px1 - 0.3, top - 0.55, 0])).set_color(INK).set_stroke(width=3)
        wires = VGroup(Line(src.get_top(), [xs, top, 0]), Line([xs, top, 0], [xs + 1.0, top, 0]),
                       Line([xs + 2.6, top, 0], [px0, top, 0]),
                       Line([px0, top + 0.55, 0], [px0, top - 0.55, 0]), Line([px1, top + 0.55, 0], [px1, top - 0.55, 0]),
                       Line([px0, top + 0.55, 0], [px0 + 0.3, top + 0.55, 0]), Line([px1 - 0.3, top + 0.55, 0], [px1, top + 0.55, 0]),
                       Line([px0, top - 0.55, 0], [px0 + 0.3, top - 0.55, 0]), Line([px1 - 0.3, top - 0.55, 0], [px1, top - 0.55, 0]),
                       Line([px1, top, 0], [xt, top, 0]), Line(src.get_bottom(), [xs, bot, 0]), Line([xs, bot, 0], [xt, bot, 0])) \
            .set_color(INK).set_stroke(width=3)
        term = VGroup(Dot([xt, top, 0], color=INK), Dot([xt, bot, 0], color=INK))
        vb = MathTex(r"v_{\text{bat}}", color=INK).scale(0.7).move_to([xt + 0.5, (top + bot) / 2, 0])
        vb_ar = DoubleArrow([xt + 0.05, top - 0.15, 0], [xt + 0.05, bot + 0.15, 0], buff=0, color=MUTED, stroke_width=2,
                            tip_length=0.15).shift(RIGHT * 0.05)
        cur = Arrow([xs + 0.15, top + 0.35, 0], [xs + 0.95, top + 0.35, 0], buff=0, color=THRUST, stroke_width=3)
        cur_l = MathTex(r"I", color=THRUST).scale(0.6).next_to(cur, UP, buff=0.08)
        r0_l = MathTex(r"r_0 = 0.11\ \Omega", color=MUTED).scale(0.5).next_to(r0, DOWN, buff=0.2)
        r1_l = MathTex(r"r_1 = 0.053\ \Omega", color=MUTED).scale(0.5).next_to(r1, UP, buff=0.15)
        c1_l = MathTex(r"\tau_1 = 1.0\ \text{s}", color=MUTED).scale(0.5).next_to(c1, DOWN, buff=0.15)
        circuit = VGroup(src, r0, r1, c1, wires, term, vb, vb_ar, cur, cur_l, r0_l, r1_l, c1_l)
        self.play(Create(circuit), run_time=2.5)
        eq = MathTex(r"v_{\text{bat}} = \text{OCV}(\text{charge}) - r_0 I - v_1", color=INK).scale(0.7) \
            .move_to([-1.2, -1.75, 0])
        eq_key = mlabel("voltage across the slow branch, which builds up over about a second", r"v_1").next_to(eq, DOWN, buff=0.2)
        self.play(Write(eq), FadeIn(eq_key))
        hold(self)
        bench = VGroup(label("Battery bench", MUTED),
                       label("Hover: 3.69 V", INK),
                       label("Full thrust: 3.31 V", INK),
                       label("Lift drops as the battery drains.", INK, 0.32)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.12).move_to([4.9, 0.4, 0])
        cap = swap_caption(self, cap, "Compensation holds the thrust, but the most a rotor can give falls as the battery drains.")
        self.play(FadeIn(bench, shift=LEFT * 0.1))
        hold(self)
        self.play(*[FadeOut(m) for m in (circuit, eq, eq_key, bench, cap)])

        # 6. No two modules alike; rotor inertia and imbalance
        cap = swap_caption(self, None, "No two drones are identical. Each module draws its own small errors when the run starts.")
        mods = VGroup(*[module(tilt=t) for t in (0.0, 0.035, 0.0, 0.0)]).arrange(RIGHT, buff=0.9).move_to(UP * 1.2)
        # thrust arrows of slightly different length (kf), a tilted module (rotor tilt), mass, centre of mass
        arrs = VGroup()
        for j, m in enumerate(mods):
            for i, r in enumerate(m[1]):
                ln = 0.8 * (1 + (0.12 if (j == 0 and i == 1) else 0))
                d = np.array([-np.sin(0.035), np.cos(0.035), 0]) if j == 1 else UP
                arrs.add(Arrow(r.get_center(), r.get_center() + d * ln, buff=0, color=THRUST, stroke_width=4,
                               max_tip_length_to_length_ratio=0.25))
        heavy = Dot(mods[2][0].get_center(), color=ALERT, radius=0.11)
        com = VGroup(Dot(mods[3][0].get_center(), color=MUTED, radius=0.05),
                     Dot(mods[3][0].get_center() + RIGHT * 0.2, color=ALERT, radius=0.07))
        notes = VGroup(label("Thrust per rotor", INK), label("Rotor tilt", INK), label("Mass", INK), label("Centre of mass", INK))
        vals = VGroup(label("about 5% apart", MUTED), label("about 1 degree", MUTED), label("about 2% apart", MUTED),
                      label("about 1 mm off", MUTED))
        for n, v, m in zip(notes, vals, mods):
            n.next_to(m, DOWN, buff=0.45)
            v.next_to(n, DOWN, buff=0.08)
        self.play(Create(mods), GrowArrow(arrs[0]), *[GrowArrow(a) for a in arrs[1:]])
        self.play(FadeIn(heavy), FadeIn(com), FadeIn(notes), FadeIn(vals))
        hold(self)
        cap = swap_caption(self, cap, "The controller only knows the nominal values, as on hardware, so it has to correct for these errors.")
        hold(self)
        self.play(*[FadeOut(m) for m in (mods, arrs, heavy, com, notes, vals)])

        cap = swap_caption(self, cap, "Each spinning rotor also acts like a small gyroscope, and a slightly unbalanced propeller shakes the frame on every turn.")
        disk = Circle(radius=1.0, color=THRUST, stroke_width=3).move_to([-3.0, 0.6, 0])
        hub = Dot(disk.get_center(), color=THRUST, radius=0.05)
        blade = Line(disk.get_center() + LEFT * 0.95, disk.get_center() + RIGHT * 0.95, color=THRUST, stroke_width=5)
        lump = Dot(disk.get_center() + RIGHT * 0.75, color=ALERT, radius=0.09)
        spin = VGroup(blade, lump)
        imu = VGroup(Square(side_length=0.9, color=AIR, stroke_width=3), label("IMU", AIR, 0.4)).move_to([2.6, 0.6, 0])
        rot_l = label("Rotor seen from above", MUTED).next_to(disk, DOWN, buff=0.3)
        imu_l = label("Felt by the IMU only", MUTED).next_to(imu, DOWN, buff=0.3)
        self.play(Create(disk), FadeIn(hub), Create(blade), FadeIn(lump), FadeIn(imu), FadeIn(rot_l), FadeIn(imu_l))
        phase = ValueTracker(0)
        spin.add_updater(lambda m, dt: m.rotate(dt * 9, about_point=disk.get_center()))
        shake = always_redraw(lambda: FunctionGraph(lambda x: 0.16 * np.sin(9 * x - 9 * phase.get_value()),
                                                    x_range=[-1.3, 1.3], color=AIR, stroke_width=2).move_to([-0.2, 0.6, 0]))
        self.add(shake)
        self.play(phase.animate.set_value(6), run_time=max(4, time_left(self)), rate_func=linear)
        cap = swap_caption(self, cap, "The shaking is too small to move the drone, so the simulator feeds it only to the IMU.")
        self.play(phase.animate.set_value(11), run_time=max(3, time_left(self) + 0.4), rate_func=linear)
        spin.clear_updaters()
        self.remove(shake)
        self.play(*[FadeOut(m) for m in (disk, hub, spin, imu, rot_l, imu_l, cap)])

        # 7. Air, and sensing (each has its own video)
        cap = swap_caption(self, None, "The air pushes on the modules too: rotor inflow, drag, wind, the ground, and the jets between modules.")
        ground = VGroup(Line([-4.5, -1.6, 0], [4.5, -1.6, 0], color=MUTED, stroke_width=3),
                        *[Line([x, -1.6, 0], [x - 0.25, -1.85, 0], color=MUTED, stroke_width=2)
                          for x in np.arange(-4.3, 4.6, 0.4)])
        top_m = module().move_to([0.6, 2.2, 0])
        low_m = module().move_to([0.6, -0.5, 0])
        jet = VGroup(*[Line([x, 2.0, 0], [x * 1.3 + 0.6 * (1 - 1.3), -0.3, 0], color=AIR, stroke_width=2, stroke_opacity=0.6)
                       for x in np.linspace(-0.2, 1.4, 5)])
        wind = VGroup(*[Arrow([-4.4, y, 0], [-2.6, y, 0], buff=0, color=AIR, stroke_width=3) for y in (1.6, 0.6, -0.4)])
        wind_l = label("Wind", AIR).next_to(wind, UP, buff=0.15)
        jet_l = label("Jet from the module above", AIR).next_to(jet, RIGHT, buff=0.5)
        self.play(Create(ground), Create(top_m), Create(low_m))
        self.play(Create(jet), FadeIn(jet_l), *[GrowArrow(w) for w in wind], FadeIn(wind_l))
        hold(self)
        cap = swap_caption(self, cap, "The downwash video explains the jets between modules.")
        hold(self)
        self.play(*[FadeOut(m) for m in (ground, top_m, low_m, jet, wind, wind_l, jet_l, cap)])

        cap = swap_caption(self, None, "Last, the controller flies on each module's own estimate of where it is, not on the true state.")
        true_m = module().move_to([-0.4, 0.6, 0])
        ghost = DashedVMobject(module().move_to([0.1, 0.75, 0])[0], num_dashes=12).set_color(AIR)
        ghost_r = VGroup(*[DashedVMobject(e[0], num_dashes=10).set_color(AIR) for e in module().move_to([0.1, 0.75, 0])[1]])
        t_l = label("True module", MODULE).next_to(true_m, DOWN, buff=0.4).shift(LEFT * 0.6)
        g_l = label("Its estimate", AIR).next_to(ghost, UP, buff=0.4).shift(RIGHT * 0.6)
        self.play(Create(true_m), FadeIn(t_l))
        self.play(Create(ghost), Create(ghost_r), FadeIn(g_l))
        hold(self)
        cap = swap_caption(self, cap, "The position-estimate video explains how. Control runs at 480 Hz and physics at 960 Hz.")
        hold(self)
        self.play(*[FadeOut(m) for m in (true_m, ghost, ghost_r, t_l, g_l, cap)])

        # 8. Why: measured, not decoration
        cap = swap_caption(self, None, "Each size comes from a published measurement or a datasheet. Noise is never added just to look rough.")
        rows = [("Motor spin-up time", "0.072 s", "0.070 to 0.074 s"),
                ("Battery voltage in hover", "3.69 V", "3.62 to 3.72 V"),
                ("Extra thrust near the ground", "21.4%", "16 to 24%")]
        head = VGroup(label("Check", MUTED), label("Simulator", MUTED), label("Published range", MUTED))
        table = VGroup(head, *[VGroup(label(a, INK), label(b, THRUST), label(c, INK)) for a, b, c in rows])
        for row in table:
            row[0].move_to([-3.4, 0, 0], aligned_edge=LEFT)
            row[1].move_to([0.9, 0, 0])
            row[2].move_to([3.6, 0, 0], aligned_edge=LEFT)
        table.arrange(DOWN, buff=0.35, aligned_edge=LEFT).move_to(UP * 0.8)
        rule = Line(LEFT * table.width / 2, RIGHT * table.width / 2, color=MUTED, stroke_width=1.5) \
            .next_to(head, DOWN, buff=0.15).set_x(table.get_x())
        score = label("10 of the 13 scorecard checks pass. The three that fail are listed in the docs.", MUTED) \
            .next_to(table, DOWN, buff=0.45)
        self.play(FadeIn(head), Create(rule))
        for row in table[1:]:
            self.play(FadeIn(row, shift=RIGHT * 0.1), run_time=0.5)
        self.play(FadeIn(score))
        hold(self)
        cap = swap_caption(self, cap, "Next, the same docking run twice: first ideal, then full. Watch the rotor command plot.")
        hold(self)
        self.play(*[FadeOut(m) for m in (table, rule, score, cap)])

        # 9. Recap
        lines = [
            "A rotor takes about 72 ms to spin up, and only drag slows it down.",
            "The motor gets 8-bit PWM, and the battery sags under load.",
            "No two modules are identical, and the propellers shake the IMU.",
            "Wind, the ground and the jets of other modules push on the frames.",
            "The controller flies on an estimate, not on the true state.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/realism.md and docs/dev/realism/. Setting: realism (full or ideal).")
        self.play(FadeIn(src))
        self.wait(2.5)
