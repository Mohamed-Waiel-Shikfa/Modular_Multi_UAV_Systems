"""Build the user-guide explainer videos.

    uv run python make.py                     # every 720p preview -> docs/videos/NN-<name>.mp4 (committed)
    uv run python make.py downwash            # one preview
    uv run python make.py downwash --hd       # 1440p60 -> explainers/hd/NN-<name>-1440p.mp4 (kept local;
                                              #   copied next to the preview when it is under 5 MB)
    uv run python make.py downwash --hd 1080  # any other height

Each video is scenes/<name>.py: a Manim scene (class named by SCENE) followed by the simulator replay clips
in its CLIPS list ((file in clips/, caption, crop); rendered from recorded runs with
`python simulate.py --task replay --replay_video ...`, see README.md).
The videos are silent but paced for a voice-over: each caption stays up as long as it takes to say (style.py,
pace.json), and every build writes a cue sheet, cues/NN-<name>.srt, with each line's start and end.
The 720p preview carries a burnt-in note that a 1440p version can be built; the 1440p one does not.
"""
import argparse
import ast
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
GUIDE = HERE.parent / "docs" / "videos"
HD = HERE / "hd"
FONT = "Fira Sans"
HD_DEFAULT = 1440            # `--hd` with no value builds 1440p60
HD_COMMIT_LIMIT = 5 * 1024 * 1024  # bytes: a high-resolution render under this size is committed too
CUES = HERE / "cues"
WATCH_ORDER = (
    "using-the-simulator", "finding-fields", "running-experiments", "visualising-results",
    "plots-explained", "self-checks", "realism-pipeline", "downwash", "position-estimate",
    "docking-and-welds", "mixed-sizes",
)
VOICE_LEAD = 0.3             # s of picture before a clip's caption is spoken
VIEW_CROP = "iw*0.6:ih*0.6:iw*0.2:ih*0.25"  # style.VIEW_CROP; CLIPS may name it instead of a literal


def videos():
    """name -> (scene class, clips), read from each scene file's SCENE and CLIPS without importing Manim."""
    out = {}
    for f in sorted((HERE / "scenes").glob("*.py")):
        consts = {}
        for node in ast.parse(f.read_text()).body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                consts[node.targets[0].id] = node.value
        if "SCENE" not in consts:
            continue
        clips = []
        for el in getattr(consts.get("CLIPS"), "elts", []):
            file, cap, crop = el.elts
            crop = ast.literal_eval(crop) if isinstance(crop, ast.Constant) else VIEW_CROP
            clips.append((ast.literal_eval(file), ast.literal_eval(cap), crop))
        out[f.stem] = (ast.literal_eval(consts["SCENE"]), clips)
    return out


def quality(height):
    """Preview at 720p30, or a high-resolution build at the requested height (default 1440p60)."""
    if height is None:
        return dict(w=1280, h=720, fps=30, flag="-qm")
    h = int(height) + int(height) % 2          # even height, as every H.264 profile wants
    w = int(round(h * 16 / 9 / 2) * 2)
    flag = "-qk" if h >= 2160 else "-qp" if h >= 1440 else "-qh"
    return dict(w=w, h=h, fps=60, flag=flag)


def run(cmd, **kw):
    print("+", " ".join(map(str, cmd)), flush=True)
    subprocess.run(cmd, check=True, **kw)


def duration(path):
    return float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration",
                                          "-of", "csv=p=0", str(path)], text=True))


def render_manim():
    """Join cached frames with FFmpeg, which can repair overlapping decode timestamps."""
    from manim.__main__ import main
    from manim.scene.scene_file_writer import SceneFileWriter

    def combine(writer, input_files, output_file, create_gif, includes_sound):
        with tempfile.NamedTemporaryFile(mode="w", suffix=".ffconcat", encoding="utf-8") as manifest:
            for partial in map(Path, input_files):
                if partial.stat().st_size > 48:
                    path = partial.resolve().as_posix().replace("'", "'\\''")
                    manifest.write(f"file '{path}'\n")
            manifest.flush()
            run(["ffmpeg", "-v", "error", "-y", "-f", "concat", "-safe", "0", "-i", manifest.name,
                 "-map", "0:v:0", "-c", "copy", str(output_file)])

    SceneFileWriter.combine_files = combine
    main()


def manim(name, scene, height):
    q = quality(height)
    run([sys.executable, "-c", "from make import render_manim; render_manim()",
         q["flag"], "-r", f"{q['w']},{q['h']}", "--fps", str(q["fps"]), "--media_dir", "media",
         f"scenes/{name}.py", scene], cwd=HERE)
    found = HERE / "media" / "videos" / name / f"{q['h']}p{q['fps']}" / f"{scene}.mp4"
    if not found.is_file():
        raise FileNotFoundError(f"Manim output for {name} not found at {found}")
    return found


def esc(text):
    """Escape text for ffmpeg drawtext."""
    return text.replace("\\", "\\\\").replace(":", "\\:").replace("'", "’").replace(",", "\\,")


def srt_time(t):
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def write_cues(numbered, cues):
    """Cue sheet for a voice-over: every caption with its start and end in the 1440p video (the 720p
    preview is the same plus the 3.5 s opening card)."""
    CUES.mkdir(exist_ok=True)
    lines = []
    for k, (start, dur, text) in enumerate(cues, start=1):
        lines += [str(k), f"{srt_time(start)} --> {srt_time(start + dur)}", text, ""]
    (CUES / f"{numbered}.srt").write_text("\n".join(lines))


def build(name, height=None):
    from style import line_time                   # the spoken length of a line (pace.json)

    scene, clips = videos()[name]
    hd = height is not None
    q = quality(height)
    w, h, fps = q["w"], q["h"], q["fps"]
    clip_paths = [HERE / "clips" / clip for clip, _, _ in clips]
    missing = sorted({path.name for path in clip_paths if not path.is_file()})
    if missing:
        raise FileNotFoundError(
            f"Missing footage: {', '.join(missing)}. From the repository root, run "
            f"'python explainers/capture.py {name}' in the simulator environment."
        )
    base = manim(name, scene, height)
    picture = duration(base)
    cue_file = HERE / "media" / "cues" / f"{scene}.json"
    cues = json.loads(cue_file.read_text()) if cue_file.is_file() else []
    if not cues:
        raise RuntimeError(f"{scene} logged no lines: the scene does not call pace() or swap_caption()")
    voice_end = max(start + dur for start, dur, _ in cues)
    # a final line may still be "spoken" after the last animation: keep the last frame until it ends
    base_len = max(picture, voice_end + 0.25)

    n = len(clips)
    inputs = ["-threads", "2", "-i", str(base)]
    for path in clip_paths:
        inputs += ["-threads", "2", "-i", str(path)]

    fs = max(14, h // 30)
    parts = [f"[0:v]scale={w}:{h},fps={fps},setsar=1,tpad=stop_mode=clone:stop_duration={base_len - picture:.3f}[v0]"]
    t = base_len
    for i, (clip, cap, crop) in enumerate(clips, start=1):
        # split one long replay across its captions: clip i of n shows the i-th share of the replay
        dur = duration(HERE / "clips" / clip)
        same = [c for c, _, _ in clips].count(clip)
        k = [j for j, (c, _, _) in enumerate(clips) if c == clip].index(i - 1)
        start, end = dur * k / same, dur * (k + 1) / same
        # hold the last frame if the caption takes longer to say than the clip share
        spoken = line_time(cap)
        length = max(end - start, spoken + VOICE_LEAD + 0.6)
        cues.append([round(t + VOICE_LEAD, 3), round(spoken, 3), cap])
        t += length
        parts.append(
            f"[{i}:v]trim={start:.3f}:{end:.3f},setpts=PTS-STARTPTS,tpad=stop_mode=clone:stop_duration={length - (end - start):.3f},"
            f"crop={crop},scale={w}:{h}:force_original_aspect_ratio=decrease,"
            f"pad={w}:{h}:(ow-iw)/2:(oh-ih)/2:color=0x0F1115,fps={fps},setsar=1,"
            f"drawbox=x=0:y=ih-{fs * 3}:w=iw:h={fs * 3}:color=0x0F1115@0.75:t=fill,"
            f"drawtext=font='{FONT}':text='{esc(cap)}':fontcolor=0xE8E6E1:fontsize={fs}:"
            f"x=(w-tw)/2:y=h-{fs * 2}[v{i}]"
        )
    chain = "".join(f"[v{i}]" for i in range(n + 1))
    parts.append(f"{chain}concat=n={n + 1}:v=1:a=0[cat]")

    if hd:
        parts.append("[cat]null[out]")
    else:
        # the preview says, big and early, and small for the rest, that a 1440p build exists
        big = esc("720p preview. Build the 1440p version:")
        cmd = esc(f"cd explainers && uv run python make.py {name} --hd")
        small = esc("720p preview  |  1440p: explainers/README.md")
        parts.append(
            # 3.5 s opaque card prepended, so the note never covers the video itself
            f"[cat]tpad=start_duration=3.5:color=0x0F1115,"
            f"drawtext=font='{FONT}':text='{big}':fontcolor=0xF2A541:fontsize={fs * 2}:x=(w-tw)/2:y=h/2-{fs * 2}:enable='lt(t,3.5)',"
            f"drawtext=font='DejaVu Sans Mono':text='{cmd}':fontcolor=0xE8E6E1:fontsize={int(fs * 1.2)}:x=(w-tw)/2:y=h/2+{fs}:enable='lt(t,3.5)',"
            f"drawbox=x=iw-{fs * 18}:y=0:w={fs * 18}:h={int(fs * 1.8)}:color=0x0F1115@0.8:t=fill:enable='gte(t,3.5)',"
            f"drawtext=font='{FONT}':text='{small}':fontcolor=0xF2A541:fontsize={fs}:x=w-tw-{fs // 2}:y={fs // 3}:enable='gte(t,3.5)'[out]"
        )

    numbered = f"{WATCH_ORDER.index(name) + 1:02d}-{name}" if name in WATCH_ORDER else name
    out = (HD / f"{numbered}-{h}p.mp4") if hd else (GUIDE / f"{numbered}.mp4")
    out.parent.mkdir(parents=True, exist_ok=True)
    crf = "23" if hd else "30"
    partial = out.with_suffix(".partial.mp4")
    try:
        run([
            "ffmpeg", "-v", "error", "-y", *inputs,
            "-filter_complex_threads", "2", "-filter_complex", ";".join(parts),
            "-map", "[out]", "-an", "-c:v", "libx264", "-threads", "4",
            "-preset", "slow", "-crf", crf, "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(partial),
        ])
        partial.replace(out)
    finally:
        partial.unlink(missing_ok=True)
    write_cues(numbered, cues)
    size = out.stat().st_size
    print(f"{out.relative_to(HERE.parent)}: {size / 1e6:.1f} MB")
    if hd and size < HD_COMMIT_LIMIT:
        shutil.copy2(out, GUIDE / out.name)
        print(f"under 5 MB: copied to {(GUIDE / out.name).relative_to(HERE.parent)} (commit it)")
    return out


def main():
    known = videos()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help=f"videos to build (default: all): {', '.join(known)}")
    ap.add_argument("--hd", nargs="?", type=int, const=HD_DEFAULT, default=None, metavar="HEIGHT",
                    help=f"build a high-resolution version instead (default {HD_DEFAULT}p60; "
                         f"pass a height in pixels, e.g. --hd 1080)")
    a = ap.parse_args()
    unknown = set(a.names) - set(known)
    if unknown:
        ap.error(f"unknown video(s): {', '.join(sorted(unknown))}; known: {', '.join(known)}")
    for name in a.names or known:
        build(name, a.hd)


if __name__ == "__main__":
    main()
