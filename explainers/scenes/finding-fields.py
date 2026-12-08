"""Find and verify a setting without reading the entire reference.

Sources: docs/scenarios.md, docs/fields.html, scenarios/box/3x3.yaml,
modular_uav/config/fields.py, and the CLI output of --help circle and --print_config.
"""
import sys
from pathlib import Path

from manim import DOWN, LEFT, UP, FadeIn, FadeOut, RoundedRectangle, Scene, Text, VGroup

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style import AIR, BG, INK, MUTED, THRUST, hold, label, pace, source_note, swap_caption, title

SCENE = "FindingFields"
CLIPS = []


def panel(lines):
    code = VGroup(*[
        Text(line, font="DejaVu Sans Mono", color=color).scale(0.38)
        for line, color in lines
    ]).arrange(DOWN, aligned_edge=LEFT, buff=0.25)
    if code.width > 11:
        code.scale_to_fit_width(11)
    back = RoundedRectangle(
        width=code.width + 0.8, height=code.height + 0.7, corner_radius=0.16,
        stroke_color=MUTED, stroke_opacity=0.55, fill_color="#191D25", fill_opacity=1,
    )
    return VGroup(back, code)


class FindingFields(Scene):
    def construct(self):
        self.camera.background_color = BG
        heading = title("Finding settings", "Find a field, set it, then check what the simulator will use.")
        self.play(FadeIn(heading))
        pace(self, "Finding settings. Find a field, set it, then check what the simulator will use.")
        hold(self)
        self.play(FadeOut(heading))

        self.section("Search by what you want to change", [
            ("docs/fields.html", THRUST),
            ("circle   Add a circle after hover.", INK),
            ("radius   Set the circle radius in metres.", AIR),
        ], [
            "A field is a named setting. Open the field reference and search for what you want to change.",
            "For a larger circle, look in the Circle group. The radius field controls its size in metres.",
        ])
        self.section("Ask the command line", [
            ("python simulate.py --help circle", THRUST),
            ("--radius FLOAT  default 1.0", AIR),
            ("    m, circle radius", INK),
            ("--laps FLOAT    default 2.0", INK),
        ], [
            "Give help a group name to see its settings. This output shows the type, units and default for radius.",
            "Use help on a field name for just that field, or use help with all to see the full list.",
        ])
        self.section("Put the value in a file or a flag", [
            ("circle: true", INK),
            ("radius: 1.5", AIR),
            ("", INK),
            ("python simulate.py --scenario", THRUST),
            ("  scenarios/box/3x3.yaml --radius 1.5", THRUST),
        ], [
            "Edit the YAML when you want to keep the change. Use a flag when you want to try it for one run.",
            "A flag takes precedence over YAML, and YAML takes precedence over defaults. Both use the same field name.",
        ], detail="The command is wrapped for display.")
        self.section("Check the settings before flying", [
            ("python simulate.py --scenario", THRUST),
            ("  scenarios/box/3x3.yaml --radius 1.5 --print_config", THRUST),
            ("", INK),
            ("circle: true", INK),
            ("radius: 1.5", AIR),
            ("laps: 2.0", INK),
        ], [
            "Add the print config flag to see the final settings. The simulator prints them and exits before flying.",
            "Here the circle is enabled, the radius is one and a half metres, and the number of laps is still two.",
        ], detail="The command and output are excerpted.")

        recap_texts = [
            "Find the field in the reference or with help.",
            "Set it in YAML or with a flag.",
            "Check the final value with print config.",
        ]
        recap = VGroup(
            *[label(text, INK, 0.48) for text in recap_texts]
        ).arrange(DOWN, aligned_edge=LEFT, buff=0.32)
        heading = title("Find, set, check").to_edge(UP, buff=1)
        note = source_note("Sources: docs/scenarios.md, docs/fields.html and simulate.py help.")
        self.play(FadeIn(heading), FadeIn(note))
        for row, text in zip(recap, recap_texts):
            self.play(FadeIn(row))
            pace(self, text)
            hold(self)

    def section(self, name, lines, captions, detail=None):
        heading = title(name).to_edge(UP, buff=0.95)
        code = panel([line for line in lines if line[0]]).shift(UP * 0.15)
        graphic = VGroup(heading, code)
        if detail:
            graphic.add(label(detail, MUTED).next_to(code, DOWN, buff=0.25))
        cap = swap_caption(self, None, captions[0])
        self.play(FadeIn(graphic))
        for text in captions[1:]:
            cap = swap_caption(self, cap, text)
        hold(self)
        self.play(FadeOut(graphic), FadeOut(cap))
