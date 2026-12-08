"""Modules of different sizes: Froude-scaled drones in mixed polygon tilings, the two downwash corrections for
mixed sizes, and the physical limit.

High level only. Sources of every number and name:
- docs/dev/dock.md, "Layouts and module numbers" (Tiling; Module types and drone scale: lengths x k, mass x k^3,
  inertia x k^5, kf x k^4, km x k^5, drag x k^3, thrust-to-weight 2.25; drone_scale: fit; 3.4.6.4 gives triangles
  k 1.03 (33 g), squares 1.97 (212 g), hexagons 3.54 (1.2 kg)) and "Mixed module sizes and downwash" (triangles
  slammed down at t 6.6 s; docks with physics: base; ramp x k_upper; F x min(1, (k_lower/k_upper)^2); 3.12.12:
  33 g triangles beside 10 kg 12-gons, k 7.2, about 2 N on a 0.32 N module).
- modular_uav/models/module.py (Froude exponents, time x sqrt(k)); modular_uav/physics/downwash.py lines 21-52
  (the two corrections); docs/dev/realism/realism_actuators.md section 4 (times x sqrt(k), forces x k^3).
- modular_uav/config/fields.py defaults: dw_dz_ramp 0.05 m, drone_scale, cage_clearance 0.005 m.
- results/gallery/full/gate.md (realism: full): tiling snub and elongated pass; rhombitri, kagome, octagons and
  dodecagons fail (docs/dev/realism: they fail on the jets between modules, an open item).
Top view for tilings (1 scene unit = one tile edge); side view for the downwash (z up the screen).
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, mlabel, pace,
                   source_note, swap_caption, time_left, title)

K_TRI, K_SQ, K_HEX = 1.03, 1.97, 3.54   # drone_scale: fit in the 3.4.6.4 tiling (docs/dev/dock.md)
TILE_COL = {3: "#E5A04D", 4: "#4FB0B8", 6: "#D86A93"}   # the replay's per-type cage colours: amber, teal, pink


def drone(k, unit=0.17, color=THRUST):
    """A CF2X seen from above, scaled by k: two crossed arms and four rotor disks."""
    arm = unit * k
    d = arm / np.sqrt(2)
    arms = VGroup(Line([-d, -d, 0], [d, d, 0]), Line([-d, d, 0], [d, -d, 0])).set_stroke(MODULE, 2)
    disks = VGroup(*[Circle(radius=0.06 * k, color=color, stroke_width=2).move_to([sx * d, sy * d, 0])
                     for sx in (-1, 1) for sy in (-1, 1)])
    return VGroup(arms, disks)


def rosette(e=1.0):
    """3.4.6.4 patch: a hexagon, a square on each of its edges, a triangle in each gap. -> (tiles, sides)."""
    v = [e * np.array([np.cos(i * PI / 3), np.sin(i * PI / 3), 0]) for i in range(6)]
    tiles, sides = [Polygon(*v)], [6]
    for i in range(6):
        a, b = v[i], v[(i + 1) % 6]
        n = e * np.array([np.cos(i * PI / 3 + PI / 6), np.sin(i * PI / 3 + PI / 6), 0])
        tiles.append(Polygon(a, b, b + n, a + n))
        sides.append(4)
        n2 = e * np.array([np.cos((i + 1) * PI / 3 + PI / 6), np.sin((i + 1) * PI / 3 + PI / 6), 0])
        tiles.append(Polygon(b, b + n, b + n2))
        sides.append(3)
    for t, s in zip(tiles, sides):
        t.set_stroke(TILE_COL[s], 3).set_fill(TILE_COL[s], 0.12)
    return VGroup(*tiles), sides


def side_module(k, unit=0.32):
    """A module from the side: a bar with two rotor disks, both scaled by k."""
    span = 1.2 * unit * k * 2
    bar = Line(LEFT * span / 2, RIGHT * span / 2, color=MODULE, stroke_width=4)
    rotors = VGroup(*[Ellipse(width=0.5 * unit * k * 2 * 0.6, height=0.08, color=THRUST, stroke_width=3)
                      .move_to([x, 0.08, 0]) for x in (-span / 2 + 0.25 * unit * k * 2, span / 2 - 0.25 * unit * k * 2)])
    return VGroup(bar, rotors)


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


SCENE = "MixedSizes"
CLIPS = [
    ("mixed_snub.mp4",
     "Simulator replay (realism: full): the 3.3.4.3.4 tiling, with 33 g triangles and 212 g squares.", VIEW_CROP),
    ("mixed_snub.mp4",
     "It docks, hovers and lands. Smoke shows the air from the rotors: the bigger drones blow harder.", VIEW_CROP),
    ("mixed_kagome_fail.mp4",
     "The 3.6.3.6 tiling puts 33 g triangles beside 1.2 kg hexagons.", VIEW_CROP),
    ("mixed_kagome_fail.mp4",
     "The last gap is about a metre off its target, so these neighbours never snap together.",
     VIEW_CROP),
]


class MixedSizes(Scene):
    def construct(self):
        # 0. Title
        head = title("Mixed module sizes", "Small and large drones in one structure, and the air between them")
        pace(self, "Mixed module sizes: small and large drones in one structure, and the air between them.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 1. Tilings of regular polygons
        tiles, sides = rosette(1.0)
        tiles.move_to(UP * 0.35)
        cap = swap_caption(self, None, "Some layouts cover the floor with several regular polygons: triangles, squares and hexagons.")
        self.play(LaggedStart(*[Create(t) for t in tiles], lag_ratio=0.08), run_time=2.5)
        name = MathTex(r"3.4.6.4", color=INK).scale(0.8).next_to(tiles, RIGHT, buff=0.8).shift(UP * 0.6)
        name_k = VGroup(label("Going round any corner you meet", MUTED, 0.34),
                        label("a triangle, a square, a hexagon", MUTED, 0.34),
                        label("and a square. That list names it.", MUTED, 0.34)) \
            .arrange(DOWN, aligned_edge=LEFT, buff=0.08).next_to(name, DOWN, buff=0.2, aligned_edge=LEFT)
        self.play(Write(name), FadeIn(name_k))
        hold(self, 0.3)
        cap = swap_caption(self, cap, "Every tile is a module: a cage shaped like the tile, with one drone inside.")
        ks = {3: K_TRI, 4: K_SQ, 6: K_HEX}
        drones = VGroup(*[drone(1.0).move_to(t.get_center_of_mass()) for t in tiles])
        self.play(LaggedStart(*[FadeIn(d) for d in drones], lag_ratio=0.05), run_time=1.5)
        hold(self, 0.2)
        cap = swap_caption(self, cap, "A big tile has room for a big drone. So the simulator grows each drone to fit its tile.")
        self.play(*[d.animate.scale(ks[s]) for d, s in zip(drones, sides)], run_time=2)
        hold(self)
        self.play(*[FadeOut(m) for m in (tiles, drones, name, name_k, cap)])

        # 2. Froude scaling
        cap = swap_caption(self, None, "To grow a drone, the simulator scales the Crazyflie by a size factor k.")
        small = drone(1.0, unit=0.35).move_to([-4.6, 0.6, 0])
        big = drone(2.0, unit=0.35).move_to([-2.0, 0.6, 0])
        sl = MathTex(r"k = 1", color=INK).scale(0.6).next_to(small, DOWN, buff=0.35)
        bl = MathTex(r"k = 2", color=INK).scale(0.6).next_to(big, DOWN, buff=0.35).align_to(sl, DOWN)
        self.play(FadeIn(small), FadeIn(sl))
        self.play(TransformFromCopy(small, big), FadeIn(bl))
        laws = VGroup(
            MathTex(r"\text{lengths} \times k", color=INK),
            MathTex(r"\text{mass} \times k^3", color=INK),
            MathTex(r"\text{rotational inertia} \times k^5", color=INK),
            MathTex(r"\text{thrust per rotor speed squared} \times k^4", color=INK),
            MathTex(r"\text{times} \times \sqrt{k}", color=INK),
            MathTex(r"\text{thrust and weight} \times k^3", color=THRUST),
        ).scale(0.6).arrange(DOWN, aligned_edge=LEFT, buff=0.22).move_to([2.7, 0.7, 0])
        for row in laws[:4]:
            self.play(FadeIn(row, shift=LEFT * 0.2), run_time=0.5)
        hold(self, 0.3)
        cap = swap_caption(self, cap, "This is Froude scaling. The big drone moves like the small one in slow motion.")
        self.play(FadeIn(laws[4], shift=LEFT * 0.2), run_time=0.5)
        hold(self, 0.3)
        cap = swap_caption(self, cap, "Thrust and weight grow alike, so every drone can still lift 2.25 times its own weight.")
        self.play(FadeIn(laws[5], shift=LEFT * 0.2), run_time=0.5)
        hold(self, 0.5)
        self.play(*[FadeOut(m) for m in (small, big, sl, bl, laws, cap)])

        # 3. drone scale fit: the three sizes of 3.4.6.4
        cap = swap_caption(self, None, "With the setting below, each tile gets the largest drone that fits inside its cage.")
        setting = VGroup(code("drone_scale: fit", INK, 0.42), Text("with 5 mm to spare", font=FONT, color=MUTED).scale(0.36)) \
            .arrange(RIGHT, buff=0.25, aligned_edge=DOWN).to_edge(UP, buff=0.9)
        self.play(FadeIn(setting))
        row = VGroup()
        for n, k, words in ((3, K_TRI, "triangle, 33 g"), (4, K_SQ, "square, 212 g"), (6, K_HEX, "hexagon, 1.2 kg")):
            poly = RegularPolygon(n, color=TILE_COL[n], stroke_width=3).set_fill(TILE_COL[n], 0.12)
            poly.scale(1.0 / (2 * np.sin(PI / n)) / poly.width * poly.width)   # unit edge: circumradius 1/(2 sin(pi/n))
            if n == 4:
                poly.rotate(PI / 4)
            d = drone(k).move_to(poly.get_center_of_mass())
            lab = mlabel(words, rf"k = {k:.2f}", INK, 0.36)
            row.add(VGroup(VGroup(poly, d), lab))
        for g in row:
            g[1].next_to(g[0], DOWN, buff=0.3)
        row.arrange(RIGHT, buff=1.2, aligned_edge=DOWN).move_to(DOWN * 0.3)
        self.play(LaggedStart(*[FadeIn(g, shift=UP * 0.2) for g in row], lag_ratio=0.3), run_time=2)
        hold(self, 0.3)
        cap = swap_caption(self, cap, "In this tiling the heaviest module weighs about 37 times as much as the lightest one.")
        hold(self, 0.5)
        self.play(*[FadeOut(m) for m in (setting, row, cap)])

        # 4. The problem: the big drone's jet
        cap = swap_caption(self, None, "A big drone pushes a wide, strong jet of air down, and its small neighbour sits right beside it.")
        bigm = side_module(K_HEX).move_to([-1.6, 1.6, 0])
        smallm = side_module(K_TRI).move_to([0.9, 0.5, 0])
        jet = Polygon([-3.0, 1.55, 0], [-0.2, 1.55, 0], [3.2, -2.2, 0], [-6.4, -2.2, 0],
                      stroke_width=0, fill_color=AIR, fill_opacity=0.18)
        flow = VGroup(*[Arrow([x, 1.3, 0], [-1.6 + (x + 1.6) * 2.0, -1.8, 0], buff=0, color=AIR, stroke_width=3,
                              max_tip_length_to_length_ratio=0.08) for x in np.linspace(-2.8, -0.4, 6)])
        self.play(FadeIn(bigm), FadeIn(smallm))
        self.play(FadeIn(jet), LaggedStart(*[GrowArrow(f) for f in flow], lag_ratio=0.1), run_time=1.5)
        bl = label("hexagon, 1.2 kg", MUTED, 0.32).next_to(bigm, UP, buff=0.2)
        sl = label("triangle, 33 g", MUTED, 0.32).next_to(smallm, UP, buff=0.2)
        self.play(FadeIn(bl), FadeIn(sl))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "In the first test the 33 g triangles were slammed into the ground as they closed in.")
        push = Arrow(smallm.get_center() + UP * 0.05, smallm.get_center() + DOWN * 1.4, buff=0, color=ALERT)
        self.play(GrowArrow(push), smallm.animate.shift(DOWN * 0.3).rotate(-0.25), run_time=1)
        hold(self, 0.2)
        cap = swap_caption(self, cap, "Removing downwash let this layout dock in the early tests.")
        hold(self)
        self.play(*[FadeOut(m) for m in (bigm, smallm, jet, flow, bl, sl, push, cap)])

        # 5. Correction 1: the ramp grows with the upper drone
        cap = swap_caption(self, None, "The simpler regularised downwash model uses two size corrections.")
        hold(self, 0.2)
        one = label("1. The jet's push fades in over a short height below the upper rotors.", INK, 0.4).to_edge(UP, buff=0.9)
        cap = swap_caption(self, cap, "That height is a length, so it grows with the size of the upper drone.")
        self.play(FadeIn(one, shift=DOWN * 0.1))
        def ramp_demo(k, x):
            m = side_module(k, unit=0.28).move_to([x, 1.2, 0])
            h = 0.6 * k
            zone = Rectangle(width=m.width, height=h, stroke_width=0, fill_color=AIR, fill_opacity=0.0).next_to(m, DOWN, buff=0.05)
            grad = VGroup(*[Rectangle(width=m.width, height=h / 8, stroke_width=0, fill_color=AIR,
                                      fill_opacity=0.08 + 0.5 * i / 7).move_to(zone.get_top() + DOWN * h / 8 * (i + 0.5))
                            for i in range(8)])
            br = Brace(zone, LEFT, color=MUTED, buff=0.1)
            return VGroup(m, grad, br)
        r1 = ramp_demo(1.0, -3.4)
        r2 = ramp_demo(2.5, 0.4)
        r1.add(MathTex(r"k = 1", color=INK).scale(0.55).next_to(r1[1], DOWN, buff=0.25))
        r2.add(MathTex(r"k = 2.5", color=INK).scale(0.55).next_to(r2[1], DOWN, buff=0.25))
        eq1 = MathTex(r"h_{\text{ramp}} = 5\ \text{cm} \times k_{\text{up}}", color=INK).scale(0.7).move_to([4.6, 0.6, 0])
        eq1k = key_rows([r"k_{\text{up}}\;\;\text{size factor of the upper drone}"]).next_to(eq1, DOWN, buff=0.25)
        self.play(FadeIn(r1), FadeIn(r2))
        self.play(Write(eq1), FadeIn(eq1k))
        hold(self, 0.5)
        self.play(*[FadeOut(m) for m in (r1, r2, eq1, eq1k, one)])

        # 6. Correction 2: a smaller lower module catches only part of the jet
        two = label("2. A smaller module catches only part of a bigger drone's jet.", INK, 0.4).to_edge(UP, buff=0.9)
        cap = swap_caption(self, cap, "The part it catches is the ratio of the two rotor disk areas.")
        self.play(FadeIn(two, shift=DOWN * 0.1))
        bd = Circle(radius=1.6, color=AIR, stroke_width=3).set_fill(AIR, 0.15).move_to([-3.6, -0.2, 0])
        sd = Circle(radius=1.6 * K_TRI / K_HEX, color=THRUST, stroke_width=3).set_fill(THRUST, 0.4).move_to(bd.get_center())
        bdl = label("hexagon drone's disk", AIR, 0.32).next_to(bd, UP, buff=0.15)
        sdl = label("triangle drone's disk", THRUST, 0.32).next_to(bd, DOWN, buff=0.15)
        self.play(DrawBorderThenFill(bd), FadeIn(bdl))
        self.play(DrawBorderThenFill(sd), FadeIn(sdl))
        eq2 = MathTex(r"F_{\text{low}} = F \cdot \min\!\left(1,\ \left(\frac{k_{\text{low}}}{k_{\text{up}}}\right)^{2}\right)",
                      color=INK).scale(0.75).move_to([2.6, 0.7, 0])
        eq2k = key_rows([r"F\;\;\text{push of the jet on a module of the same size}",
                         r"k_{\text{low}},\ k_{\text{up}}\;\;\text{size factors of the lower and upper drone}"]) \
            .next_to(eq2, DOWN, buff=0.3)
        num = MathTex(r"\left(\frac{1.03}{3.54}\right)^{2} \approx 0.085", color=THRUST).scale(0.7).next_to(eq2k, DOWN, buff=0.4)
        self.play(Write(eq2), FadeIn(eq2k))
        hold(self, 0.3)
        cap = swap_caption(self, cap, "In this model a triangle below a hexagon receives about 8.5 percent of the same-size force.")
        self.play(Write(num))
        hold(self, 0.5)
        self.play(*[FadeOut(m) for m in (two, bd, sd, bdl, sdl, eq2, eq2k, num, cap)])

        # 7. The physical limit: 3.12.12
        cap = swap_caption(self, None, "The 3.12.12 tiling illustrates how much a size mismatch can matter.")
        tri = RegularPolygon(3, color=TILE_COL[3], stroke_width=3).set_fill(TILE_COL[3], 0.12).scale(0.35)
        dod = RegularPolygon(12, color=TILE_COL[6], stroke_width=3).set_fill(TILE_COL[6], 0.12)
        dod.scale(0.35 * np.sqrt(3) / (2 * np.sin(PI / 12)))   # same edge as the triangle
        pair = VGroup(dod, tri).arrange(RIGHT, buff=0.05).move_to([-3.2, 0.3, 0])
        tl = mlabel("triangle, 33 g", r"k = 1.03", INK, 0.32).next_to(tri, UP, buff=0.3).shift(RIGHT * 0.3)
        dl = mlabel("12-gon, 10 kg", r"k = 7.2", INK, 0.32).next_to(dod, DOWN, buff=0.25)
        self.play(FadeIn(pair), FadeIn(tl), FadeIn(dl))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "An example in the regularised model gives 2 N on a triangle that weighs about 0.32 N.")
        ax_y = -1.6
        b1 = Rectangle(width=0.7, height=3.6 * 2.0 / 2.0, stroke_width=0, fill_color=AIR, fill_opacity=0.7)
        b2 = Rectangle(width=0.7, height=3.6 * 0.32 / 2.0, stroke_width=0, fill_color=THRUST, fill_opacity=0.7)
        b1.move_to([1.6, ax_y, 0], aligned_edge=DOWN)
        b2.move_to([3.6, ax_y, 0], aligned_edge=DOWN)
        base = Line([0.9, ax_y, 0], [4.3, ax_y, 0], color=MUTED)
        b1l = VGroup(label("jet on the triangle", AIR, 0.32), MathTex(r"\approx 2\ \text{N}", color=AIR).scale(0.55)) \
            .arrange(DOWN, buff=0.08).next_to(b1, UP, buff=0.15)
        b2l = VGroup(label("its weight", THRUST, 0.32), MathTex(r"0.32\ \text{N}", color=THRUST).scale(0.55)) \
            .arrange(DOWN, buff=0.08).next_to(b2, UP, buff=0.15)
        self.play(Create(base), GrowFromEdge(b1, DOWN), GrowFromEdge(b2, DOWN), FadeIn(b1l), FadeIn(b2l))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "That force can overwhelm the small module during approach.")
        self.play(tri.animate.shift(DOWN * 0.8 + RIGHT * 0.3).rotate(0.6).set_stroke(ALERT), tl.animate.set_opacity(0.4),
                  run_time=1)
        hold(self, 0.5)
        self.play(*[FadeOut(m) for m in (pair, tl, dl, b1, b2, base, b1l, b2l, cap)])

        # 8. Where it stands under realism: full
        cap = swap_caption(self, None, "Under realism: full, the default, a separate jet model computes airflow at each receiver.")
        okl = label("Pass today", INK, 0.42)
        ok = VGroup(okl, MathTex(r"3.3.4.3.4", color=INK).scale(0.6), MathTex(r"3.3.3.4.4", color=INK).scale(0.6),
                    label("triangles and squares", MUTED, 0.32)).arrange(DOWN, buff=0.18)
        bad = VGroup(label("Fail today (open item)", ALERT, 0.42),
                     MathTex(r"3.4.6.4 \quad 3.6.3.6", color=INK).scale(0.6), MathTex(r"4.8.8 \quad 4.6.12", color=INK).scale(0.6),
                     label("with hexagons, octagons or 12-gons", MUTED, 0.32)).arrange(DOWN, buff=0.18)
        VGroup(ok, bad).arrange(RIGHT, buff=2.2, aligned_edge=UP).move_to(UP * 0.5)
        self.play(FadeIn(ok, shift=UP * 0.1))
        self.play(FadeIn(bad, shift=UP * 0.1))
        hold(self, 0.2)
        cap = swap_caption(self, cap, "The tilings with big hexagons, octagons or 12-gons still fail: their jets knock the small modules away.")
        hold(self)
        self.play(*[FadeOut(m) for m in (ok, bad, cap)])

        # 9. Recap
        lines = [
            "Mixed tilings put several polygon modules in one structure.",
            "Each drone is the Crazyflie scaled by k, so it moves like it, only slower.",
            "Each tile gets the largest drone that fits, from 33 g up to 10 kg.",
            "The regularised downwash ramp grows with the upper drone.",
            "The regularised model scales the force on a smaller receiver.",
            "Tiny modules beside very large ones are still blown away.",
        ]
        rec = VGroup(*[label(t, INK, 0.43) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.26).shift(UP * 0.2)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = note([("Details: ", 0), ("docs/dev/dock.md", 1), (", Layouts and Mixed module sizes; ", 0),
                    ("docs/dev/realism/realism_actuators.md", 1), (", section 4. Settings: ", 0),
                    ("drone_scale, dw_dz_ramp", 1), (".", 0)])
        self.play(FadeIn(src))
        self.wait(2.5)


def key_rows(rows, scale=0.48):
    return VGroup(*[MathTex(r, color=MUTED).scale(scale) for r in rows]).arrange(DOWN, aligned_edge=LEFT, buff=0.12)
