# Build the explainer videos

The [user guide](../docs/videos.md) has the videos in watch order as 720p previews. Build any
video at **1440p and 60 frames per second** (or another height) using Manim, FFmpeg and the
simulator's replay viewer.

## 1. Record the simulator clips

Use the simulator environment from the [setup guide](../docs/start.md). Run this
command from the repository root:

```bash
python explainers/capture.py downwash
```

This reads saved replays from `results/gallery/` and stores the 4K captures in
`explainers/clips/`. Pass `--gallery /path/to/gallery` for a gallery elsewhere.
The capture needs headless Chromium and FFmpeg. It reuses complete clips and
records each missing clip at 2× supersampling for a sharp crop.

For a fresh capture gallery, run the following from the repository root.
Use a new directory if you want to keep your existing results.

```bash
python simulate.py --scenario scenarios/realism/gate.yaml --realism full \
  --gate_backends mujoco --output_folder results/explainer-gallery/full
python simulate.py --scenario scenarios/realism/gate.yaml --realism ideal \
  --gate_backends mujoco --output_folder results/explainer-gallery/ideal
python simulate.py --scenario scenarios/realism/hover_jitter.yaml --sim mujoco \
  --output_folder results/explainer-gallery/realism_demos/full/hover_jitter-mujoco
python explainers/capture.py --gallery results/explainer-gallery downwash
```

The gate saves replays even when some flight checks fail. The
[realism evidence guide](../docs/dev/realism/realism-evidence.md) explains how
to read the gate results. The finding-fields video uses animation alone.

## 2. Build the video

Manim runs in its own environment. Install FFmpeg, LaTeX, Cairo, Pango and the
Fira Sans, DejaVu Sans Mono and JetBrainsMono Nerd Font Mono fonts, then run:

```bash
cd explainers
uv sync
uv run python make.py downwash             # 720p preview: docs/videos/08-downwash.mp4 (committed)
uv run python make.py downwash --hd        # 1440p60: explainers/hd/08-downwash-1440p.mp4 (local)
uv run python make.py downwash --hd 1080   # or any other height
```

The 720p previews in `docs/videos/` are committed and say on screen how to build the
sharp version. A high-resolution build stays in `explainers/hd/` (git-ignored); one
under 5 MB is also copied next to the preview so it can be committed.

Replace `downwash` with the video name from the [user guide](../docs/videos.md),
or omit the name to build the whole series.

## Recording a voice-over

The videos are silent, but each caption stays on screen as long as it takes to say
it, so a voice-over fits without re-timing. Every build writes a cue sheet,
`cues/NN-<name>.srt`: one entry per caption with its start and end in the 1440p video
(add 3.5 s for the 720p preview, which opens with a card). Record each line in its
window, then mux the audio onto the video. The spoken lengths come from `pace.json`
(measured from a text-to-speech read at about 3.1 words per second); a new or
reworded line gets 1.42 s + 0.324 s per word. A version with generated narration,
sound effects and music is parked on the git branch `archive/explainer-sound`.

## Edit a video

- `scenes/<name>.py` defines the animation and names the scene, replay clips and
  crops. Its opening docstring records the technical sources.
- `style.py` defines the palette, typography, captions and pacing helpers
  (`pace` and `swap_caption` hold a line for its spoken length and log its cue).
- `make.py` builds each scene, appends replay footage with captions, writes the
  cue sheet and adds the preview's on-screen rebuild instructions.
- `capture.py` records the simulator clips (step 1).
