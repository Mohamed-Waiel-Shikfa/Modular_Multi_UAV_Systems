"""Shared look for every explainer: dark slate background, cyan air, amber thrust, Fira Sans."""
import json
from pathlib import Path

from manim import (DOWN, UP, LEFT, FadeIn, FadeOut, Text, VGroup, config)

BG = "#0F1115"
INK = "#E8E6E1"      # main text
MUTED = "#8A8F98"    # captions, axes
AIR = "#5CC8E0"      # air, jets, wind
THRUST = "#F2A541"   # rotors, thrust, forces
MODULE = "#C9CDD4"   # module frames
ALERT = "#E5604D"    # failure, error
FONT = "Fira Sans"

config.background_color = BG


def title(text, sub=None):
    t = Text(text, font=FONT, color=INK, weight="SEMIBOLD").scale(0.8)
    if sub is None:
        return t
    s = Text(sub, font=FONT, color=MUTED).scale(0.45).next_to(t, DOWN, buff=0.3)
    return VGroup(t, s)


def caption(text, scale=0.42, max_width=12.6):
    """One line of narration pinned to the bottom of the frame; shrinks to fit the frame width."""
    t = Text(text, font=FONT, color=INK).scale(scale)
    if t.width > max_width:
        t.scale_to_fit_width(max_width)
    return t.to_edge(DOWN, buff=0.45)


def mlabel(text, tex, color=MUTED, scale=0.36):
    """A label that mixes words and maths: words in Fira Sans, the symbol typeset by LaTeX (never raw U_i)."""
    from manim import MathTex, RIGHT
    parts = VGroup(MathTex(tex, color=color).scale(scale * 1.6), Text(text, font=FONT, color=color).scale(scale))
    return parts.arrange(RIGHT, buff=0.12, aligned_edge=DOWN)


def label(text, color=MUTED, scale=0.36):
    return Text(text, font=FONT, color=color).scale(scale)


GAP = 0.35  # s of silence between two narrated lines

# The videos are silent, but paced for a voice-over: each line stays up as long as it takes to say.
# pace.json holds the spoken length of every line (measured from a local text-to-speech read, 3.1 words/s);
# a line not in it gets the same speaker's fitted length, SPEAK_A + SPEAK_B * words.
PACE = json.loads((Path(__file__).resolve().parent / "pace.json").read_text())
SPEAK_A, SPEAK_B = 1.42, 0.324   # s, s per word (least-squares fit over pace.json, residual 0.9 s)


def line_time(text):
    """Seconds a narrator needs to say one line."""
    return PACE.get(text) or SPEAK_A + SPEAK_B * len(text.split())


def voice_left(scene):
    """Seconds until the current narration line ends (0 if none is playing)."""
    remaining = getattr(scene, "_voice_end", 0.0) - scene.renderer.time
    return remaining if remaining >= 1 / config.frame_rate else 0.0


def time_left(scene):
    """Seconds until the current narration line ends (0 if none is playing)."""
    return voice_left(scene)


def hold(scene, extra=0.4):
    """Wait for the current narration line to finish, then a short beat."""
    scene.wait(voice_left(scene) + extra)


def speak_line(scene, text):
    """Start one narration line now (after the previous one ends) and log it as a cue for the voice-over."""
    if voice_left(scene) > 0:
        scene.wait(voice_left(scene))
    dur = line_time(text)
    scene._voice_end = scene.renderer.time + dur + GAP
    cues = scene.__dict__.setdefault("_cues", [])
    cues.append([round(scene.renderer.time, 3), round(dur, 3), text])
    out = Path(config.media_dir) / "cues" / f"{type(scene).__name__}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(cues, ensure_ascii=False))


def pace(scene, text):
    """Time a line shown now (a title or list line, not a caption) as if it were spoken."""
    if text:
        speak_line(scene, text)


def swap_caption(scene, old, new_text, **kw):
    """Show new_text as the caption, timed as spoken (the old one fades out); returns the new caption."""
    if voice_left(scene) > 0:
        scene.wait(voice_left(scene))
    new = caption(new_text, **kw)
    speak_line(scene, new_text)
    if old is None:
        scene.play(FadeIn(new, shift=UP * 0.1), run_time=0.5)
    else:
        scene.play(FadeOut(old, shift=UP * 0.1), FadeIn(new, shift=UP * 0.1), run_time=0.5)
    return new


def source_note(text):
    return Text(text, font=FONT, color=MUTED).scale(0.28).to_corner(DOWN + LEFT, buff=0.2)


# crop of a replay clip rendered with --replay_video_scale 2 --replay_video_panel false: a centred 16:9 window
VIEW_CROP = "iw*0.6:ih*0.6:iw*0.2:ih*0.25"
