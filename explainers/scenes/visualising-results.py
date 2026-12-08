"""How to see what happened in a run: the replay, the viewer, the gallery, two runs side by side, layers,
cameras and video export.

Sources: docs/results.md ("Where outputs go", "The replay viewer", "The gallery", "Export a video") and
docs/dev/realism/realism_viz.md ("Record and view a replay", "Layer panel", "What each element means",
"Keyboard", "Video and screenshots"); modular_uav/config/fields.py (replay_dir, replay_port, replay_video,
replay_video_scale, replay_video_panel, replay_show); modular_uav/viz/replay/app.js (view names).
Gallery cards: pass or fail and module counts of results/gallery/full/runs/mujoco/* (summary.json).
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, BG, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, pace,
                   source_note, swap_caption, time_left, title)

MONO = "DejaVu Sans Mono"


def code(text, scale=0.34, max_width=12.4):
    """A shell command in a dark box."""
    t = Text(text, font=MONO, color=INK).scale(scale)
    if t.width > max_width:
        t.scale_to_fit_width(max_width)
    box = SurroundingRectangle(t, buff=0.18, color=MUTED, stroke_width=1.5, fill_color="#1A1D23", fill_opacity=1,
                               corner_radius=0.08)
    return VGroup(box, t)


def name(text, color=AIR, scale=0.34):
    return Text(text, font=MONO, color=color).scale(scale)


def rotor(width=0.8, color=THRUST):
    return VGroup(Ellipse(width=width, height=0.1, color=color, stroke_width=3), Dot(radius=0.035, color=color))


def module(span=2.2, color=MODULE, dashed=False):
    """A module from the side: a bar with two rotors on top."""
    bar = Line(LEFT * span / 2, RIGHT * span / 2, color=color, stroke_width=5)
    if dashed:
        bar = DashedLine(LEFT * span / 2, RIGHT * span / 2, color=color, stroke_width=3, dash_length=0.12)
    rs = VGroup(*[rotor(0.7, color if dashed else THRUST).move_to([x, 0.1, 0]) for x in (-span / 2 + 0.4, span / 2 - 0.4)])
    if dashed:
        for r in rs:
            r[0].set_stroke(opacity=0.6)
    return VGroup(bar, rs)


def viewer(w=9.0, h=4.6, sides=1):
    """A wireframe of the viewer page: address bar, 3-D view(s), plot column, layer panel, timeline."""
    page = RoundedRectangle(width=w, height=h, corner_radius=0.12, color=MUTED, stroke_width=2)
    bar = Line(page.get_corner(UL) + DOWN * 0.42, page.get_corner(UR) + DOWN * 0.42, color=MUTED, stroke_width=1.5)
    url = Text("127.0.0.1:8765", font=MONO, color=MUTED).scale(0.26).move_to(page.get_corner(UL) + RIGHT * 1.3 + DOWN * 0.21)
    col_w = w * 0.26
    col_x = page.get_right()[0] - col_w / 2 - 0.12
    top, bottom = page.get_top()[1] - 0.55, page.get_bottom()[1] + 0.55
    panels = VGroup()
    ph = (top - bottom - 0.3) / 4
    rng = np.random.default_rng(3)
    for i in range(4):
        y = top - ph / 2 - i * (ph + 0.1)
        box = Rectangle(width=col_w, height=ph, color=MUTED, stroke_width=1).move_to([col_x, y, 0])
        xs = np.linspace(-col_w / 2 + 0.1, col_w / 2 - 0.1, 24)
        ys = np.cumsum(rng.normal(0, 0.05, 24))
        ys = 0.6 * (ys - ys.mean()) / (np.ptp(ys) + 1e-6) * ph
        line = VMobject(color=AIR, stroke_width=2).set_points_smoothly([[col_x + x, y + yy, 0] for x, yy in zip(xs, ys)])
        panels.add(VGroup(box, line))
    view_l = page.get_left()[0] + 0.12
    view_r = col_x - col_w / 2 - 0.15
    views = VGroup()
    vw = (view_r - view_l - 0.1 * (sides - 1)) / sides
    for k in range(sides):
        cx = view_l + vw / 2 + k * (vw + 0.1)
        r = Rectangle(width=vw, height=top - bottom, color=MUTED, stroke_width=1).move_to([cx, (top + bottom) / 2, 0])
        m = module(span=min(1.8, vw * 0.55)).scale(0.8).move_to([cx, (top + bottom) / 2 + 0.3, 0])
        ground = Line([cx - vw * 0.4, bottom + 0.4, 0], [cx + vw * 0.4, bottom + 0.4, 0], color=MUTED, stroke_width=1)
        views.add(VGroup(r, m, ground))
    layer = Rectangle(width=1.5, height=0.85, color=MUTED, stroke_width=1, fill_color=BG, fill_opacity=1) \
        .move_to([view_l + 0.85, bottom + 0.52, 0])
    rows = VGroup(*[Line(ORIGIN, RIGHT * w_, color=MUTED, stroke_width=3) for w_ in (0.9, 0.7, 1.0)]) \
        .arrange(DOWN, aligned_edge=LEFT, buff=0.16).move_to(layer)
    tl = Line([view_l, page.get_bottom()[1] + 0.28, 0], [page.get_right()[0] - 0.12, page.get_bottom()[1] + 0.28, 0],
              color=MUTED, stroke_width=2)
    head = Dot(tl.point_from_proportion(0.35), color=INK, radius=0.06)
    g = VGroup(page, bar, url, views, panels, VGroup(layer, rows) if sides == 1 else VGroup(), tl, head)
    g.parts = dict(page=page, url=url, views=views, panels=panels, layer=VGroup(layer, rows), timeline=VGroup(tl, head),
                   head=head, tl=tl)
    return g


def card(scen, n, ok):
    """A gallery card: run name, module count, a dot layout and the result."""
    box = RoundedRectangle(width=3.3, height=1.45, corner_radius=0.08, color=MUTED, stroke_width=1.5)
    nm = Text(scen, font=MONO, color=INK).scale(0.24).next_to(box.get_corner(UL), DR, buff=0.14)
    sub = Text(f"MuJoCo, realism full, {n} modules", font=FONT, color=MUTED).scale(0.22).next_to(nm, DOWN, buff=0.08,
                                                                                                   aligned_edge=LEFT)
    k = int(np.ceil(np.sqrt(n)))
    dots = VGroup(*[Square(0.13, color=MODULE, stroke_width=1.2) for _ in range(n)]).arrange_in_grid(cols=k, buff=0.04) \
        .next_to(box.get_corner(DL), UR, buff=0.16)
    res = Text("PASS" if ok else "FAIL", font=FONT, color=INK if ok else ALERT, weight="SEMIBOLD").scale(0.3) \
        .next_to(box.get_corner(DR), UL, buff=0.16)
    return VGroup(box, nm, sub, dots, res)


SCENE = "VisualisingResults"
# simulator clips: two runs side by side with the viewer's own plot column and legend (full frame), then a
# clean 3-D render; see the module docstring of this file's sibling README for the render commands
CLIPS = [
    ("visualising-results_sbs.mp4",
     "The real viewer with two runs on one clock: realism ideal on the left and realism full on the right.", "iw:ih:0:0"),
    ("visualising-results_sbs.mp4",
     "The plots share the timeline. Only the full run has an air model, so only it shows smoke.", "iw:ih:0:0"),
    ("visualising-results_smoke.mp4",
     "A clean 3-D render with only the bodies, the smoke and the rotor thrust, and no plot column.", VIEW_CROP),
]


class VisualisingResults(Scene):
    def construct(self):
        # 1. Title
        head = title("Visualising results", "How to see what happened in a run")
        pace(self, "Visualising results: how to see what happened in a run.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 2. Every run records a replay
        cap = swap_caption(self, None, "Every dock and hover run records a replay of itself into its output folder.")
        m = module().scale(0.8).move_to([-4.2, 0.6, 0])
        self.play(Create(m))
        self.play(m.animate.shift(UP * 0.6), rate_func=there_and_back, run_time=1.5)
        folder = VGroup(
            Text("results/", font=MONO, color=INK).scale(0.4),
            VGroup(name("replay.json"), label("Says what was run and holds the plot data.", MUTED, 0.32))
            .arrange(RIGHT, buff=0.3),
            VGroup(name("replay.bin"), label("Holds every frame, 30 for each second of flight.", MUTED, 0.32))
            .arrange(RIGHT, buff=0.3),
        )
        folder[1:].arrange(DOWN, aligned_edge=LEFT, buff=0.25)
        folder[1:].next_to(folder[0], DOWN, aligned_edge=LEFT, buff=0.3).shift(RIGHT * 0.5)
        folder.move_to([1.6, 0.6, 0])
        link = Arrow(m.get_right() + RIGHT * 0.2, folder.get_left() + LEFT * 0.2, color=MUTED, buff=0, stroke_width=3)
        self.play(GrowArrow(link), FadeIn(folder[0]))
        self.play(FadeIn(folder[1], shift=RIGHT * 0.1))
        self.play(FadeIn(folder[2], shift=RIGHT * 0.1))
        hold(self)
        cmd = code("python simulate.py --scenario scenarios/box/3x3.yaml --failure true --output_folder results/box3x3-fail") \
            .move_to([0, -1.6, 0])
        cap = swap_caption(self, cap, "The next run into the same folder replaces it, so give each run you want to keep its own folder.")
        self.play(FadeIn(cmd, shift=UP * 0.1))
        hold(self)
        self.play(*[FadeOut(x) for x in (m, link, folder, cmd, cap)])

        # 3. The viewer
        cmd = code("python simulate.py --task replay --replay_dir results/box3x3-fail").move_to([0, 2.7, 0])
        cap = swap_caption(self, None, "To watch a run, start the replay viewer on its folder.")
        self.play(FadeIn(cmd, shift=DOWN * 0.1))
        hold(self)
        v = viewer().move_to([0, -0.45, 0])
        p = v.parts
        cap = swap_caption(self, cap, "This starts a small web server on your own computer. Open the address it prints in a browser.")
        self.play(Create(p["page"]), FadeIn(v[1]), FadeIn(p["url"]))
        self.play(p["url"].animate.set_color(AIR), rate_func=there_and_back, run_time=1.2)
        hold(self)
        self.play(FadeIn(p["views"]), FadeIn(p["panels"]), FadeIn(p["layer"]), FadeIn(p["timeline"]))
        tags = VGroup(
            label("3-D view", INK, 0.32).next_to(p["views"][0][0].get_corner(UL), DR, buff=0.12),
            label("plots", INK, 0.32).next_to(p["panels"], RIGHT, buff=0.15),
            label("layer panel", INK, 0.32).next_to(p["layer"], UP, buff=0.08).align_to(p["layer"], LEFT),
            label("timeline", INK, 0.32).next_to(p["tl"], DOWN, buff=0.06).align_to(p["tl"], LEFT),
        )
        cap = swap_caption(self, cap, "The 3-D view is on the left, the plots are on the right, and a timeline runs along the bottom.")
        self.play(LaggedStart(*[FadeIn(t) for t in tags], lag_ratio=0.3))
        self.play(p["head"].animate.move_to(p["tl"].point_from_proportion(0.9)), run_time=2, rate_func=linear)
        hold(self)
        cap = swap_caption(self, cap, "It needs no internet connection. Press Ctrl-C in the terminal to stop it.")
        hold(self)
        self.play(*[FadeOut(x) for x in (v, tags, cmd, cap)])

        # 4. The gallery
        cmd = code("python simulate.py --task replay --replay_dir results").move_to([0, 2.7, 0])
        cap = swap_caption(self, None, "Point it at a folder that holds many runs and you get the gallery instead.")
        self.play(FadeIn(cmd, shift=DOWN * 0.1))
        runs = [("box_3x3_base", 9, True), ("tetra_4_base", 4, True), ("hex_7_base", 7, True),
                ("box_rows_base", 10, True), ("dodeca_tetradeca_base", 10, False), ("tiling_kagome_base", 13, False)]
        cards = VGroup(*[card(*r) for r in runs]).arrange_in_grid(rows=2, cols=3, buff=(0.3, 0.3)).move_to([0, 0.05, 0])
        self.play(LaggedStart(*[FadeIn(c, shift=UP * 0.1) for c in cards], lag_ratio=0.15))
        hold(self)
        cap = swap_caption(self, cap, "Each card shows the simulator, the realism setting, the module count and a top view of the layout.")
        hold(self)
        cap = swap_caption(self, cap, "PASS or FAIL appears when the run saved a summary file. Click a card to open that run.")
        self.play(*[Indicate(c[4], color=c[4].get_color(), scale_factor=1.25) for c in cards])
        hold(self)
        self.play(*[FadeOut(x) for x in (cards, cmd, cap)])

        # 5. Two runs side by side
        cmd = code("python simulate.py --task replay --replay_dir results/ideal results/full").move_to([0, 2.7, 0])
        cap = swap_caption(self, None, "Give it two run folders and it shows them side by side, on one clock.")
        self.play(FadeIn(cmd, shift=DOWN * 0.1))
        v = viewer(sides=2).move_to([0, -0.45, 0])
        p = v.parts
        names = VGroup(label("realism ideal", INK, 0.32).next_to(p["views"][0][0].get_corner(UL), DR, buff=0.12),
                       label("realism full", INK, 0.32).next_to(p["views"][1][0].get_corner(UL), DR, buff=0.12))
        self.play(FadeIn(v), FadeIn(names))
        m0, m1 = p["views"][0][1], p["views"][1][1]
        self.play(p["head"].animate.move_to(p["tl"].point_from_proportion(0.8)),
                  m0.animate.shift(UP * 0.2), m1.animate.shift(UP * 0.2).rotate(0.08), run_time=2, rate_func=linear)
        hold(self)
        cap = swap_caption(self, cap, "Each half is named by the setting that differs between the two runs, so you compare the same moment.")
        hold(self)
        cap = swap_caption(self, cap, "In the gallery, tick two runs and open them side by side in the same way.")
        hold(self)
        self.play(*[FadeOut(x) for x in (v, names, cmd, cap)])

        # 6. Layers
        cap = swap_caption(self, None, "Layers are the things the viewer can draw. Each one turns on or off in the layer panel.")
        m = module(span=2.6).move_to([-4.7, 1.2, 0])

        def row(key, text):
            g = VGroup(name(key), label(text, INK, 0.33)).arrange(RIGHT, buff=0.25)
            return g

        say = [
            "Draws every module where it really is.",
            "Draws one arrow per rotor. The tick marks the push needed to hover.",
            "Draws the air's push on the module: 10 cm of arrow for 10% of its weight.",
            "Draws where the module thinks it is, with the error ten times larger.",
            "Draws tracers that leave the rotors and ride on the air.",
            "Colours a vertical plane by how fast the air moves.",
        ]
        lines = [
            row("bodies", say[0]),
            row("thrust", say[1]),
            row("air", say[2]),
            row("est", say[3]),
            row("smoke", say[4]),
            row("slice", say[5]),
        ]
        col = VGroup(*lines).arrange(DOWN, aligned_edge=LEFT, buff=0.26)
        width = max(g[0].width for g in lines)
        for g in lines:
            g[1].next_to(g[0], RIGHT, buff=0.25).align_to(g[0].get_left() + RIGHT * (width + 0.25), LEFT)
        col.align_to([-2.7, 0, 0], LEFT).set_y(0.6)
        if col.get_right()[0] > 6.8:
            col.scale_to_fit_width(6.8 + 2.7).align_to([-2.7, 0, 0], LEFT)
        rotors_c = [r.get_center() for r in m[1]]
        # bodies
        pace(self, say[0])
        self.play(Create(m), FadeIn(lines[0], shift=RIGHT * 0.1))
        hold(self, 0.1)
        # thrust: arrows with a hover tick
        th = VGroup()
        for c in rotors_c:
            a = Arrow(c, c + UP * 1.0, buff=0, color=THRUST, stroke_width=4, max_tip_length_to_length_ratio=0.18)
            tick = Line(c + UP * 0.8 + LEFT * 0.12, c + UP * 0.8 + RIGHT * 0.12, color=THRUST, stroke_width=3)
            th.add(VGroup(a, tick))
        pace(self, say[1])
        self.play(*[GrowArrow(t[0]) for t in th], *[Create(t[1]) for t in th], FadeIn(lines[1], shift=RIGHT * 0.1))
        hold(self, 0.1)
        # air: one arrow from the centre
        air = Arrow(m[0].get_center(), m[0].get_center() + DOWN * 0.9, buff=0, color=AIR, stroke_width=5)
        pace(self, say[2])
        self.play(GrowArrow(air), FadeIn(lines[2], shift=RIGHT * 0.1))
        hold(self, 0.1)
        # est: dashed copy, slightly off
        ghost = module(span=2.6, dashed=True).move_to(m).shift(RIGHT * 0.25 + DOWN * 0.12)
        pace(self, say[3])
        self.play(FadeIn(ghost), FadeIn(lines[3], shift=RIGHT * 0.1))
        hold(self, 0.1)
        # smoke: streaks below the rotors
        rng = np.random.default_rng(1)
        smoke = VGroup()
        for c in rotors_c:
            for _ in range(14):
                x0 = c[0] + rng.uniform(-0.3, 0.3)
                y0 = c[1] - rng.uniform(0.3, 2.4)
                ln = rng.uniform(0.12, 0.3)
                smoke.add(Line([x0, y0, 0], [x0 + rng.normal(0, 0.02), y0 - ln, 0], color=AIR, stroke_width=2.5,
                               stroke_opacity=rng.uniform(0.35, 0.9)))
        pace(self, say[4])
        self.play(LaggedStart(*[FadeIn(s) for s in smoke], lag_ratio=0.03), FadeIn(lines[4], shift=RIGHT * 0.1))
        hold(self, 0.1)
        # slice: a vertical plane coloured by air speed
        plane = VGroup()
        for i, x in enumerate(np.linspace(-1.55, 1.55, 24)):
            for j, y in enumerate(np.linspace(-1.6, 0.6, 10)):
                sp = max(np.exp(-((x - (rotors_c[0][0] - m.get_center()[0])) / 0.45) ** 2),
                         np.exp(-((x - (rotors_c[1][0] - m.get_center()[0])) / 0.45) ** 2)) * (0.4 + 0.6 * (y + 1.6) / 2.2)
                plane.add(Rectangle(width=3.1 / 24, height=2.2 / 10, stroke_width=0, fill_color=AIR,
                                    fill_opacity=0.05 + 0.4 * sp).move_to([x, y, 0]))
        plane.move_to(m.get_center() + DOWN * 1.05)
        pace(self, say[5])
        self.play(FadeIn(plane), FadeIn(lines[5], shift=RIGHT * 0.1))
        self.bring_to_front(m, th, air, ghost)
        hold(self, 0.1)
        more = label("There are more: speed, rforce, total, weld, strain, ground, arrows, sensors and power.", MUTED, 0.32) \
            .next_to(col, DOWN, buff=0.35, aligned_edge=LEFT)
        cap = swap_caption(self, cap, "There are more layers than these. Press L in the viewer to show or hide the layer panel.")
        self.play(FadeIn(more))
        hold(self)
        self.play(*[FadeOut(x) for x in (m, th, air, ghost, smoke, plane, col, more, cap)])

        # 7. Cameras and keys
        cap = swap_caption(self, None, "Press 1, 2, 3 or 4 to switch the camera: follow, orbit, side or top.")
        cams = VGroup()
        for key, nm in (("1", "follow"), ("2", "orbit"), ("3", "side"), ("4", "top")):
            frame = RoundedRectangle(width=2.6, height=1.8, corner_radius=0.08, color=MUTED, stroke_width=1.5)
            if nm == "top":
                body = VGroup(*[Square(0.35, color=MODULE, stroke_width=2) for _ in range(4)]).arrange_in_grid(2, 2, buff=0.05)
            else:
                body = module(span=1.4).scale(0.8)
            body.move_to(frame)
            extra = VGroup()
            if nm == "orbit":
                extra = Arc(radius=0.75, start_angle=PI * 1.15, angle=PI * 0.7, color=AIR, stroke_width=3).add_tip(
                    tip_length=0.15).move_to(frame.get_center() + DOWN * 0.45)
            if nm == "follow":
                extra = DashedVMobject(Rectangle(width=1.7, height=1.0, color=AIR, stroke_width=2), num_dashes=24).move_to(body)
            k = VGroup(RoundedRectangle(width=0.42, height=0.42, corner_radius=0.06, color=INK, stroke_width=1.5),
                       Text(key, font=FONT, color=INK).scale(0.32))
            k[1].move_to(k[0])
            tag = VGroup(k, label(nm, INK, 0.36)).arrange(RIGHT, buff=0.15).next_to(frame, DOWN, buff=0.2)
            cams.add(VGroup(frame, body, extra, tag))
        cams.arrange(RIGHT, buff=0.35).move_to([0, 0.9, 0])
        self.play(LaggedStart(*[FadeIn(c, shift=UP * 0.1) for c in cams], lag_ratio=0.2))
        self.play(Rotate(cams[1][1], angle=0.5, axis=UP), rate_func=there_and_back, run_time=1.5)
        hold(self)
        keys = VGroup(
            label("Space plays and pauses. The arrow keys step one frame, or one second with Shift.", INK, 0.36),
            label("Click a module to focus the plots on it. Esc goes back to all modules.", INK, 0.36),
        ).arrange(DOWN, aligned_edge=LEFT, buff=0.2).move_to([0, -1.75, 0])
        cap = swap_caption(self, cap, "The keyboard drives the timeline, and a click on a module focuses the plots on that module.")
        self.play(FadeIn(keys[0], shift=UP * 0.1))
        self.play(FadeIn(keys[1], shift=UP * 0.1))
        hold(self, 1.0)
        self.play(*[FadeOut(x) for x in (cams, keys, cap)])

        # 8. Render a video
        cmd = code("python simulate.py --task replay --replay_dir results/full --replay_video results/full.mp4 "
                   "--replay_show bodies,smoke,thrust", max_width=12.8).move_to([0, 2.7, 0])
        cap = swap_caption(self, None, "Add a file name for the video and the viewer saves the replay as an MP4 instead of serving it.")
        self.play(FadeIn(cmd, shift=DOWN * 0.1))
        hold(self)
        a = viewer(w=5.4, h=2.9).move_to([-3.2, 0.15, 0])
        b_page = RoundedRectangle(width=5.4, height=2.9, corner_radius=0.12, color=MUTED, stroke_width=2).move_to([3.2, 0.15, 0])
        b_mod = module(span=2.2).move_to(b_page.get_center() + UP * 0.2)
        b_gnd = Line(b_page.get_center() + DOWN * 0.9 + LEFT * 2, b_page.get_center() + DOWN * 0.9 + RIGHT * 2,
                     color=MUTED, stroke_width=1)
        b = VGroup(b_page, b_mod, b_gnd)
        la = VGroup(name("--replay_video_panel true"), label("Keeps the plots and the layer legend.", MUTED, 0.32)) \
            .arrange(DOWN, buff=0.1).next_to(a, DOWN, buff=0.25)
        lb = VGroup(name("--replay_video_panel false"), label("Shows only the 3-D view.", MUTED, 0.32)) \
            .arrange(DOWN, buff=0.1).next_to(b, DOWN, buff=0.25)
        cap = swap_caption(self, cap, "The panel setting keeps the plots and the legend in the video, or leaves only the 3-D view.")
        self.play(FadeIn(a), FadeIn(la))
        self.play(FadeIn(b), FadeIn(lb))
        hold(self)
        self.play(*[FadeOut(x) for x in (a, b, la, lb)])
        # scale: 1920 x 1080 page, 3840 x 2160 pixels
        small = Rectangle(width=3.2, height=1.8, color=MUTED, stroke_width=2).move_to([-3.0, 0.2, 0])
        big = Rectangle(width=6.4, height=3.6, color=AIR, stroke_width=2).move_to([2.4, 0.2, 0])
        grid_s = VGroup(*[Line([x, -0.9, 0], [x, 0.9, 0], color=MUTED, stroke_width=1) for x in np.linspace(-1.6, 1.6, 9)]).move_to(small)
        grid_b = VGroup(*[Line([x, -1.8, 0], [x, 1.8, 0], color=AIR, stroke_width=1, stroke_opacity=0.5)
                          for x in np.linspace(-3.2, 3.2, 17)]).move_to(big)
        ls = VGroup(name("--replay_video_scale 1", MUTED), label("1920 by 1080 pixels", INK, 0.32)).arrange(DOWN, buff=0.1) \
            .next_to(small, DOWN, buff=0.25)
        lbig = VGroup(name("--replay_video_scale 2"), label("3840 by 2160 pixels", INK, 0.32)) \
            .arrange(DOWN, buff=0.1).next_to(big, DOWN, buff=0.2)
        cap = swap_caption(self, cap, "The scale setting draws every frame at twice the size, so lines and text stay sharp, but it takes about four times longer.")
        self.play(Create(small), Create(grid_s), FadeIn(ls))
        self.play(TransformFromCopy(small, big), Create(grid_b), FadeIn(lbig))
        hold(self)
        cap = swap_caption(self, cap, "Video export runs a hidden Chromium browser and ffmpeg, at 30 frames per second.")
        hold(self)
        self.play(*[FadeOut(x) for x in (small, big, grid_s, grid_b, ls, lbig, cmd, cap)])

        # 9. Recap
        lines = [
            "Every dock and hover run records a replay into its output folder.",
            "Open a run folder with the replay task to watch it in 3-D in your browser.",
            "A folder of runs opens the gallery. Two run folders open side by side.",
            "Layers choose what is drawn: bodies, thrust, air, smoke and more.",
            "Add a video file name to save the replay as an MP4.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28).move_to([0, 0.3, 0])
        for mob, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(mob, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/results.md and docs/dev/realism/realism_viz.md. Next: the real viewer.")
        self.play(FadeIn(src))
        self.wait(2.5)
