"""Recreate the simulator footage used by the explainers, using the simulator environment."""
import argparse
import subprocess
import sys
from pathlib import Path

from make import HERE, duration, videos

# Paths are relative to the gallery directory. The recordings are MuJoCo runs
# unless explicitly noted. The panel flag retains the viewer UI where it is taught.
FULL = "full/runs/mujoco/"
IDEAL = "ideal/runs/mujoco/"
TETRA = FULL + "tetra_4_base"
BOX = FULL + "box_3x3_base"
STACKED = FULL + "dodeca_tetradeca_base"
FOOTAGE = {
    "downwash_tetradeca.mp4": ([STACKED], "bodies,smoke,thrust,rforce", False, 1),
    "sim_box3x3_circle.mp4": ([FULL + "box_3x3_circle"], "bodies,target,thrust,weld", False, 1.5),
    "docking_box3x3.mp4": ([BOX], "bodies,thrust,weld,strain", False, 1),
    "docking_fail.mp4": ([FULL + "box_3x3_fail"], "bodies,thrust,weld,strain", False, 1),
    "mixed_snub.mp4": ([FULL + "tiling_snub_base"], "bodies,thrust,smoke", False, 1.5),
    "mixed_kagome_fail.mp4": ([FULL + "tiling_kagome_base"], "bodies,thrust,smoke", False, 1.5),
    "realism-pipeline_ideal.mp4": ([IDEAL + "tetra_4_base"], "bodies,thrust,speed", True, 1),
    "realism-pipeline_full.mp4": ([TETRA], "bodies,thrust,speed", True, 1),
    "position-estimate_hover.mp4": (
        ["realism_demos/full/hover_jitter-mujoco"], "bodies,est,target,sensors", True, 1.5
    ),
    "position-estimate_tetra.mp4": ([TETRA], "bodies,est,target,sensors", True, 1.25),
    "exp_pass_fail.mp4": ([TETRA, STACKED], "bodies,thrust,smoke", False, 1),
    "exp_world_paper.mp4": ([FULL + "world_paper"], "bodies,thrust", False, 2),
    "checks_pass_tetra4.mp4": ([FULL + "tetra_4_fail"], "bodies,thrust", False, 1.5),
    "visualising-results_sbs.mp4": ([IDEAL + "tetra_4_base", TETRA], "bodies,thrust,smoke,air", True, 1),
    "visualising-results_smoke.mp4": ([TETRA], "bodies,smoke,thrust", False, 1),
    "plots-explained_pass.mp4": ([BOX], "bodies,thrust,air", True, 1.25),
    "plots-explained_fail.mp4": ([STACKED], "bodies,thrust,air", True, 1.25),
}
DOCKING_CUT = "docking_fail_cut.mp4"
CLIPS = HERE / "clips"


def capture(name, gallery, port):
    """Reuse a playable clip or atomically replace it after capture."""
    output = CLIPS / name
    if output.is_file():
        try:
            if duration(output) > 0:
                return output
        except (subprocess.CalledProcessError, ValueError):
            pass

    partial = output.with_suffix(".partial.mp4")
    if name == DOCKING_CUT:
        source = capture("docking_fail.mp4", gallery, port)
        command = [
            "ffmpeg", "-v", "error", "-y", "-ss", "9", "-i", str(source),
            "-t", "8", "-c:v", "libx264", "-crf", "18", str(partial),
        ]
    else:
        runs, layers, panel, speed = FOOTAGE[name]
        replay_dirs = [gallery / run for run in runs]
        for replay in replay_dirs:
            if not (replay / "replay.json").is_file():
                raise FileNotFoundError(f"Missing saved replay: {replay}")
        command = [
            sys.executable, "simulate.py", "--task", "replay", "--replay_port", str(port),
            "--replay_dir", *map(str, replay_dirs), "--replay_video", str(partial),
            "--replay_show", layers, "--replay_video_scale", "2",
            "--replay_video_speed", str(speed), "--replay_video_panel", str(panel).lower(),
        ]
    print(f"Recording {name}", flush=True)
    try:
        subprocess.run(command, check=True, cwd=HERE.parent)
        if duration(partial) <= 0:
            raise ValueError(f"No frames captured for {name}")
        partial.replace(output)
    finally:
        partial.unlink(missing_ok=True)
    return output


def main():
    scenes = videos()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("videos", nargs="*", help="Explainer names. Omit to capture all clips.")
    parser.add_argument("--gallery", type=Path, default=HERE.parent / "results/gallery")
    parser.add_argument("--port", type=int, default=8799)
    args = parser.parse_args()
    unknown = set(args.videos) - scenes.keys()
    if unknown:
        parser.error(f"Unknown explainer(s): {', '.join(sorted(unknown))}")
    CLIPS.mkdir(exist_ok=True)
    names = dict.fromkeys(clip for video in (args.videos or scenes) for clip, _, _ in scenes[video][1])
    for name in names:
        capture(name, args.gallery.resolve(), args.port)


if __name__ == "__main__":
    main()
