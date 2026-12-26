"""A flight as one picture needs its poses at equal steps in time, not the whole recording: a few kB instead of tens of MB.

of(folder) -> what replay/exposures.js draws: {n, T, count, kinds: [rods], of: [kind of each module], scale, poses (base64 of
float32, count x n x (x y z, quaternion x y z w), m world), phases and events of the first mission, turns: [{t, ids}] when the
structures take off one after the other: from t on, the picture shows these modules}.
"""
import base64
import functools
import json
from pathlib import Path

import numpy as np

from modular_uav.config.fields import BY_NAME
from modular_uav.viz import many, packed

COUNT = 121                                  # poses per flight: enough for every step the widest picture shows


def turns(man):
    """[{t, ids}] of a flight whose structures take off one after the other, else None."""
    up = [next((p["t0"] for p in man.get("phases", []) if p["mission"] == i and p["phase"] == "APPROACH"), 0.0) for i in range(len(man.get("missions") or []))]
    return [dict(t=t, ids=m["ids"]) for t, m in zip(up, man["missions"])] if len(set(up)) > 1 else None


def of(folder, count=COUNT):
    folder = Path(folder)
    stamp = lambda name, numbers: tuple(p.stat().st_mtime_ns for p in (folder / name, packed.there(folder, numbers)))      # noqa: E731
    if (folder / many.FILES[0]).is_file():
        return _many(folder, stamp(*many.FILES), count)
    stamp = stamp("replay.json", "replay.bin")
    return _read(folder, stamp, count)


@functools.lru_cache(maxsize=32)
def _many(folder, stamp, count, beside=14):
    """Many flights as one picture (viz/many.py): the most typical one, like any flight, and `others`: some more, spread evenly
    over all, [{x: where it stands among them, 0 to 1, poses at half as many times}]."""
    man, poses, measures = many.read(folder)
    F, rate = len(man["flights"]), man["rate_hz"]
    middle = np.median(measures, axis=1, keepdims=True)
    odd = (np.abs(measures - middle) / (np.abs(middle).mean(axis=2, keepdims=True) + 1e-3)).clip(max=20).mean(axis=(0, 2))
    main, steps = int(np.argmin(np.nan_to_num(odd, nan=np.inf))), lambda f, n: np.linspace(0, min(man["flights"][f]["over"] * rate, man["frames"] - 1), n).round().astype(int)   # noqa: E731

    def packed(f, at):
        p = poses[at, f].astype("<f4")
        return base64.b64encode(np.concatenate([p[..., :3] * man["step_m"], p[..., 3:7] / 32767], axis=-1).astype("<f4").tobytes()).decode()
    typical = man["flights"][main]
    rest = [f for f in np.unique(np.linspace(0, F - 1, min(beside, F)).round().astype(int)).tolist() if f != main]
    ends = [t for _, t in typical["phases"][1:]] + [typical["over"]]
    phases = [dict(mission=0, phase=p, t0=t, t1=e) for (p, t), e in zip(typical["phases"], ends)]
    return dict(n=man["n"], T=typical["over"], count=count, kinds=man["kinds"], of=[m["kind"] for m in man["modules"]], scale=[m["scale"] for m in man["modules"]],
                poses=packed(main, steps(main, count)), phases=phases, events=[dict(t=p["t0"], label="SNAP", mission=0) for p in phases if p["phase"] == "HOVER"][:1], turns=None,
                others=[dict(x=f / max(F - 1, 1), T=man["flights"][f]["over"], poses=packed(f, steps(f, count // 2))) for f in rest])


@functools.lru_cache(maxsize=256)
def _read(folder, stamp, count):
    man = json.loads((folder / "replay.json").read_text())
    n, all_ = man["n"], packed.block(folder, man, "pose")
    frames = len(all_)
    picked = np.unique(np.linspace(0, frames - 1, min(count, frames)).round().astype(int))
    poses = np.asarray(all_[picked], "<f4")
    kinds, which = [], []
    for m in man["modules"]:
        rods = m.get("rods") or []
        if rods not in kinds:
            kinds.append(rods)
        which.append(kinds.index(rods))
    first = lambda items: [x for x in items if x.get("mission", 0) == 0]                              # noqa: E731
    return dict(n=n, T=(frames - 1) / man["rate_hz"], count=len(picked), kinds=kinds, of=which,
                scale=[m["arm"] / BY_NAME["drone_arm"].default if "arm" in m else m.get("scale", 1.0) for m in man["modules"]], poses=base64.b64encode(poses.tobytes()).decode(),
                phases=first(man.get("phases", [])), events=first(man.get("events", [])), turns=turns(man))
