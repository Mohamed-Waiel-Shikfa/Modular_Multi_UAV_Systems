# Explainer videos

> **These are 720p previews.** Build the sharp 1440p60 version of any video yourself:
>
> ```bash
> cd explainers && uv sync && uv run python make.py <name> --hd
> ```
>
> The result is `explainers/hd/NN-<name>-1440p.mp4`. See [explainers/README.md](../explainers/README.md).

The videos are silent, with captions. Each caption stays up as long as it would take to say, so a voice-over can be added later (cue sheets in `explainers/cues/`).

| Video | What it shows | Length |
|---|---|---|
| [Downwash](videos/08-downwash.mp4) | How the air from one module's rotors is modelled and what it does to the module below. Ends with a simulator replay of ten stacked modules. | 2:38 |

Ten more are drafted in `explainers/scenes/` and not yet published: using the simulator, finding fields, running experiments, visualising results, the plots, the self-checks, the realism pipeline, the position estimate, docking and welds, and mixed module sizes. Their numbers (`NN`) give the watch order.
