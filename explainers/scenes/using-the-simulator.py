"""How a user runs the simulator: one script, a scenario file plus flags, and what a run prints and saves.

Sources (every command, name and number on screen):
- docs/start.md (first run, what the terminal prints, exit code), docs/scenarios.md (families, "Change a setting",
  the --size and --sim examples), docs/results.md (output_folder, replay files, the replay viewer at port 8765).
- docs/dev/dock.md, "Phases" (approach, snap within 3 cm, hover, circle, land at 1 m/s then 0.3 m/s below 1 m).
- modular_uav/config/loader.py load(): defaults, then the scenario file, then the flags (the order of precedence).
- modular_uav/config/fields.py: 366 fields; sim choices pybullet | mujoco | both (default pybullet).
- modular_uav/dock/checks.py: exit code 0 if every check passed, else 1.
- scenarios/box/3x3.yaml (the file shown) and `python simulate.py --scenario scenarios/box/3x3.yaml
  --size 4 --sim mujoco --print_config` (the merged values shown).
- The terminal output and the phase times are those of the gallery run
  results/gallery/full/runs/mujoco/box_3x3_circle (stdout.log, summary.json, exit_code 0), trimmed.
"""
import sys
from pathlib import Path

import numpy as np
from manim import *

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import (AIR, ALERT, FONT, INK, MODULE, MUTED, THRUST, VIEW_CROP, caption, hold, label, pace,
                   source_note, swap_caption, time_left, title)

MONO = "JetBrainsMono Nerd Font Mono"
PANEL = "#161A21"
EDGE = "#2A2F38"


def mono(s, color=INK, scale=0.3, t2c=None):
    """One line of code. A hidden full-height block leads every line so all lines share one height and baseline."""
    t = Text("█" + s, font=MONO, color=color, t2c=t2c or {}).scale(scale)
    t[0].set_opacity(0)
    return t


def recolor(t, color):
    t.set_color(color)
    t[0].set_opacity(0)
    return t


def part(t, s, sub):
    """The glyphs of sub inside mono line t made from string s (spaces have no glyph)."""
    i = s.index(sub)
    a = 1 + len(s[:i].replace(" ", ""))
    return t[a:a + len(sub.replace(" ", ""))]


def block(lines, scale=0.3, pitch=0.34, colors=None, t2c=None):
    """Lines of code, left aligned, one every pitch units, top-left at the origin."""
    colors = colors or {}
    g = VGroup()
    for k, s in enumerate(lines):
        m = mono(s, colors.get(k, INK), scale, t2c)
        m.move_to(ORIGIN, aligned_edge=UL).shift(DOWN * pitch * k)
        g.add(m)
    return g


def panel(mob, pad=0.25):
    return RoundedRectangle(corner_radius=0.12, width=mob.width + 2 * pad, height=mob.height + 2 * pad,
                            fill_color=PANEL, fill_opacity=1, stroke_color=EDGE, stroke_width=1.5).move_to(mob)


def box_module(side=0.42):
    """A box-caged module seen from above: the cage and four rotors."""
    cage = Square(side, color=MODULE, stroke_width=2.5)
    rot = VGroup(*[Circle(radius=side * 0.14, color=THRUST, stroke_width=1.8).move_to([dx * side * 0.25, dy * side * 0.25, 0])
                   for dx in (-1, 1) for dy in (-1, 1)])
    return VGroup(cage, rot)


SCENE = "UsingTheSimulator"
CLIPS = [
    ("sim_box3x3_circle.mp4",
     "Simulator replay (MuJoCo, realism: full, 1.5x speed): nine box modules fly in, snap together and hover.", VIEW_CROP),
    ("sim_box3x3_circle.mp4",
     "The docked 3 x 3 assembly flies two laps of a circle 1 m in radius.", VIEW_CROP),
    ("sim_box3x3_circle.mp4",
     "It finishes the circle and lands upright. All four self-checks pass, so the run exits with code 0.", VIEW_CROP),
]


class UsingTheSimulator(Scene):
    def construct(self):
        # 0. Title
        head = title("Using the simulator", "How to run a scenario, and what a run prints and saves")
        pace(self, "Using the simulator: how to run a scenario, and what a run prints and saves.")
        self.play(FadeIn(head, shift=UP * 0.2))
        hold(self)
        self.play(FadeOut(head))

        # 1. One script, a scenario file and flags
        s = "$ python simulate.py --scenario scenarios/box/3x3.yaml --size 4"
        cmd = mono(s, scale=0.36, t2c={"$": MUTED}).move_to(UP * 1.2)
        bg = panel(cmd)
        cap = swap_caption(self, None, "Everything runs through one script, simulate.py. You run it from the repo root.")
        self.play(FadeIn(bg), AddTextLetterByLetter(cmd, run_time=1.6))
        script = part(cmd, s, "simulate.py")
        scen = part(cmd, s, "--scenario scenarios/box/3x3.yaml")
        flag = part(cmd, s, "--size 4")
        b0 = Brace(script, DOWN, color=INK, buff=0.25)
        l0 = label("one master script", INK, 0.34).next_to(b0, DOWN, buff=0.12)
        self.play(script.animate.set_color(INK), GrowFromCenter(b0), FadeIn(l0))
        hold(self)
        cap = swap_caption(self, cap, "A run is a scenario file, plus any flags you add after it to change single settings.")
        b1 = Brace(scen, DOWN, color=AIR, buff=0.25)
        l1 = label("a scenario file", AIR, 0.34).next_to(b1, DOWN, buff=0.12)
        b2 = Brace(flag, DOWN, color=THRUST, buff=0.25)
        l2 = label("optional flags", THRUST, 0.34).next_to(b2, DOWN, buff=0.12)
        self.play(scen.animate.set_color(AIR), GrowFromCenter(b1), FadeIn(l1))
        self.play(flag.animate.set_color(THRUST), GrowFromCenter(b2), FadeIn(l2))
        hold(self)
        self.play(*[FadeOut(m) for m in (cmd, bg, b0, l0, b1, l1, b2, l2, cap)])

        # 2. The scenario file
        yaml_lines = ["# box/3x3/circle: Nine box-caged modules in a 3 x 3 square, docked face to face.",
                      "# Mission: dock, hover, fly `laps` laps of a horizontal circle of `radius`, land.",
                      "",
                      "task: dock", "cage: box", "layout: square", "size: 3", "circle: true", "radius: 1.0", "laps: 2"]
        yb = block(yaml_lines, 0.3, 0.36, colors={0: MUTED, 1: MUTED}).move_to(UP * 0.6)
        ybg = panel(yb)
        fname = mono("scenarios/box/3x3.yaml", AIR, 0.32).next_to(ybg, UP, buff=0.15).align_to(ybg, LEFT)
        cap = swap_caption(self, None, "A scenario is a short YAML file. Each line sets one field, such as the cage, the layout or the size.")
        self.play(FadeIn(ybg), FadeIn(fname), LaggedStart(*[FadeIn(m, shift=RIGHT * 0.1) for m in yb], lag_ratio=0.12))
        hold(self)
        cap = swap_caption(self, cap, "The comment at the top says what the scenario does. Any field the file leaves out keeps its default.")
        hold(self)

        cap = swap_caption(self, cap, "The file sets the flight. A command-line flag overrides a setting for one run.")
        hold(self)
        self.play(FadeOut(ybg), FadeOut(fname), FadeOut(yb), FadeOut(cap))

        # 4. Pick a simulator
        cap = swap_caption(self, None, "The same scenario runs in either of two physics simulators, PyBullet or MuJoCo.")
        eng = VGroup()
        for name, sub in (("PyBullet", "gym-pybullet-drones"), ("MuJoCo", "MuJoCo-drones-gym")):
            t = label(name, INK, 0.5)
            st = mono(sub, MUTED, 0.26)
            g = VGroup(t, st).arrange(DOWN, buff=0.15)
            r = RoundedRectangle(corner_radius=0.15, width=4.0, height=1.5, color=MODULE, stroke_width=2).move_to(g)
            eng.add(VGroup(r, g))
        eng.arrange(RIGHT, buff=1.4).shift(UP * 1.3)
        self.play(LaggedStart(*[FadeIn(e, shift=UP * 0.1) for e in eng], lag_ratio=0.3))
        opts = VGroup(mono("--sim pybullet", THRUST, 0.34), mono("--sim mujoco", THRUST, 0.34), mono("--sim both", THRUST, 0.34))
        notes = VGroup(label("the default", MUTED, 0.32), label("MuJoCo instead", MUTED, 0.32),
                       label("each one, then a plot of how far apart they drift", MUTED, 0.32))
        rows = VGroup(*[VGroup(o, n).arrange(RIGHT, buff=0.4) for o, n in zip(opts, notes)])
        rows.arrange(DOWN, aligned_edge=LEFT, buff=0.3).move_to(DOWN * 1.2)
        for r in rows:
            r[1].align_to(rows[0][0], LEFT).shift(RIGHT * 3.0)
        hold(self)
        cap = swap_caption(self, cap, "Pick one with the sim field. PyBullet is the default.")
        sel = SurroundingRectangle(eng[0][0], color=THRUST, buff=0.08, corner_radius=0.18)
        self.play(FadeIn(rows[0]), Create(sel))
        hold(self)
        self.play(FadeIn(rows[1]), sel.animate.move_to(eng[1][0]))
        self.wait(0.8)
        cap = swap_caption(self, cap, "With sim set to both, it runs the scenario in each and plots how far apart the two runs drift.")
        sel2 = sel.copy().move_to(eng[0][0])
        self.play(FadeIn(rows[2]), FadeIn(sel2))
        hold(self)
        self.play(*[FadeOut(m) for m in (eng, rows, sel, sel2, cap)])

        # 6. What it prints, and the exit code
        out = ["Saved MuJoCo gate run: box / 3x3 / circle (excerpt)",
               "square of box cages on mujoco: 9 modules, 12 docked neighbour pairs (index map, +y up, +x right)",
               "     0     1     2",
               "     3     4     5",
               "     6     7     8",
               "physics gnd_drag_dw, downwash regularised, module collisions undocked",
               "t= 6.00s SNAP: all 12 neighbour offsets within 3.0 cm at CoM z=0.993 m",
               "t= 6.00s HOVER    pos=[0.002 0.002 0.993] tilt=  1.6 deg",
               "...",
               "t= 9.00s HOVER done: error 1.9 cm, worst slot error 0.02 cm",
               "t= 9.00s CIRCLE: 2 laps, radius 1.0 m, about 20 s",
               "...",
               "t=32.45s LANDED at [-0.003  0.001  0.027]; motors off",
               "replay saved in results/gallery/full/runs/mujoco/box_3x3_circle/",
               "",
               "  [PASS] all 9 modules snapped within snap_gap (3 cm)",
               "  [PASS] assembly hovers (< 5 cm) and stays rigid (< 0.5 cm slot error)",
               "  [PASS] circle flown (worst tracking error < 10 cm)",
               "  [PASS] landed upright and at rest"]
        ob = block(out, 0.25, 0.285, colors={0: MUTED, 8: MUTED, 11: MUTED}, t2c={"[PASS]": AIR})
        ob.move_to(UP * 0.35)
        obg = panel(ob, 0.22)
        cap = swap_caption(self, None, "While it runs, the terminal prints the module map and the physics in use.")
        self.play(FadeIn(obg), FadeIn(ob[0]))
        self.play(LaggedStart(*[FadeIn(m) for m in ob[1:6]], lag_ratio=0.2))
        hold(self)
        cap = swap_caption(self, cap, "Then a timeline of the flight. Events such as SNAP, the moment the modules dock, get their own line.")
        self.play(LaggedStart(*[FadeIn(m) for m in ob[6:14]], lag_ratio=0.25), run_time=2.4)
        snap_box = SurroundingRectangle(part(ob[6], out[6], "SNAP"), color=THRUST, buff=0.05, stroke_width=1.5)
        self.play(Create(snap_box))
        hold(self)
        cap = swap_caption(self, cap, "At the end come the self-checks. Each one prints PASS or FAIL.")
        self.play(FadeOut(snap_box), LaggedStart(*[FadeIn(m, shift=RIGHT * 0.1) for m in ob[15:]], lag_ratio=0.3))
        hold(self)
        badge_t = label("exit code 0", INK, 0.36)
        badge = VGroup(RoundedRectangle(corner_radius=0.1, width=badge_t.width + 0.4, height=0.45, color=AIR,
                                        fill_color=AIR, fill_opacity=0.15, stroke_width=1.5).move_to(badge_t), badge_t)
        badge.next_to(obg, DOWN, buff=0.18).align_to(obg, RIGHT)
        cap = swap_caption(self, cap, "The command exits with code 0 only if every check passes, and 1 if any fails. A script can rely on that.")
        self.play(FadeIn(badge, shift=UP * 0.1))
        hold(self)
        self.play(*[FadeOut(m) for m in (ob, obg, badge, cap)])

        # 7. Where the output goes
        cap = swap_caption(self, None, "Every run saves a replay in its output folder, which is results by default.")
        tree = block(["results/", "  replay.json", "  replay.bin"], 0.32, 0.4).move_to(LEFT * 4.2 + UP * 1.3)
        tree[0].set_color(AIR)
        tree[0][0].set_opacity(0)
        tbg = panel(tree)
        self.play(FadeIn(tbg), FadeIn(tree[0]))
        self.play(LaggedStart(FadeIn(tree[1], shift=RIGHT * 0.1), FadeIn(tree[2], shift=RIGHT * 0.1), lag_ratio=0.4))
        hold(self)
        cap = swap_caption(self, cap, "The next run into the same folder overwrites it. Give each run you want to keep a folder of its own.")
        self.play(Indicate(tree[1:], color=ALERT, scale_factor=1.04), run_time=1.2)
        c1s = "$ python simulate.py --scenario scenarios/box/3x3.yaml --failure true --output_folder results/box3x3-fail"
        c1 = mono(c1s, INK, 0.26, t2c={"$": MUTED}).move_to(UP * 0.05)
        c1.align_to(tbg, LEFT).shift(RIGHT * 0.25)
        c1bg = panel(c1, 0.18)
        of = part(c1, c1s, "--output_folder results/box3x3-fail")
        self.play(FadeIn(c1bg), FadeIn(c1))
        self.play(of.animate.set_color(THRUST))
        tree2 = block(["results/", "  box3x3-fail/", "    replay.json", "    replay.bin"], 0.32, 0.4)
        tree2.move_to(tree, aligned_edge=UL)
        tree2[0].set_color(AIR)
        tree2[0][0].set_opacity(0)
        tree2[1].set_color(THRUST)
        tree2[1][0].set_opacity(0)
        tbg2 = panel(tree2)
        self.play(Transform(tbg, tbg2), Transform(tree, tree2))
        hold(self)
        cap = swap_caption(self, cap, "The replay task then shows the saved run in your browser, with a 3-D view and plots.")
        c2s = "$ python simulate.py --task replay --replay_dir results/box3x3-fail"
        c2 = mono(c2s, INK, 0.26, t2c={"$": MUTED}).next_to(c1bg, DOWN, buff=0.35).align_to(c1, LEFT)
        c2bg = panel(c2, 0.18)
        self.play(FadeIn(c2bg), FadeIn(c2))
        # a small browser window
        win = RoundedRectangle(corner_radius=0.12, width=4.6, height=2.7, color=MODULE, stroke_width=2)
        bar = Line(win.get_corner(UL) + DOWN * 0.42, win.get_corner(UR) + DOWN * 0.42, color=MODULE, stroke_width=1.5)
        url = mono("http://127.0.0.1:8765/", AIR, 0.26).next_to(bar, UP, buff=0.1).align_to(win, LEFT).shift(RIGHT * 0.25)
        mini = VGroup(*[Square(0.22, color=MODULE, stroke_width=1.5).move_to([(c - 1) * 0.22, (1 - r) * 0.22, 0])
                        for r in range(3) for c in range(3)])
        mini.move_to(win.get_center() + LEFT * 1.0 + DOWN * 0.25)
        ax = Axes(x_range=[0, 1], y_range=[0, 1], x_length=1.6, y_length=1.0, axis_config={"color": MUTED, "include_ticks": False,
                  "stroke_width": 1.5}).move_to(win.get_center() + RIGHT * 1.1 + DOWN * 0.25)
        curve = ax.plot(lambda x: 0.15 + 0.6 * (1 - np.exp(-6 * x)) + 0.05 * np.sin(18 * x) * np.exp(-3 * x), color=AIR, stroke_width=2)
        browser = VGroup(win, bar, url, mini, ax, curve).next_to(c2bg, DOWN, buff=0.3).align_to(c2bg, LEFT).shift(RIGHT * 6.0)
        self.play(Create(win), Create(bar), FadeIn(url))
        self.play(FadeIn(mini), Create(ax), Create(curve))
        hold(self, 0.8)
        self.play(*[FadeOut(m) for m in (tree, tbg, c1, c1bg, c2, c2bg, browser, cap)])

        # 8. Recap
        lines = [
            "Choose a scenario and a simulator.",
            "Read the checks to see how the flight went.",
            "Open the saved replay to watch the flight.",
        ]
        rec = VGroup(*[label(t, INK, 0.45) for t in lines]).arrange(DOWN, aligned_edge=LEFT, buff=0.28)
        for m, line in zip(rec, lines):
            pace(self, line)
            self.play(FadeIn(m, shift=RIGHT * 0.2), run_time=0.6)
            hold(self, 0.1)
        src = source_note("Details: docs/start.md, docs/scenarios.md, docs/results.md, docs/dev/dock.md (Phases).")
        self.play(FadeIn(src))
        self.wait(2.5)
