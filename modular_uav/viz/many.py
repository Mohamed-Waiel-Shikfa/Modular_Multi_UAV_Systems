"""Many flights of one scenario, laid over each other: what task: batch records, and what the page many.html draws. Level: tooling.

  flights.json    what flew, how each flight ended, its phases and its numbers. `vary`: the setting that changes from flight to flight
                  (config/vary.py, told), and then every flight has its `value`. `errors`: how far off it was at worst, in cm, per phase,
                  and `limits` what each may be
  flights.bin     little-endian, at RATE pictures a second:
                  poses     int16, frames x flights x modules x 8: x y z in STEP, quaternion x y z w (body -> world) in 1/32767, and
                            the mean speed of its rotors in rpm, for the sound
                  measures  float32, MEASURES x flights x frames, of the whole structure
  scenario.yaml   the scenario of a single flight, without its seed: the page flies one of them again in full detail

World frame z up; m, s. A flight that is over lies where it landed until the last one is.
"""
import json
import os
import re
from pathlib import Path

import numpy as np

from modular_uav.config import vary
from modular_uav.utils import results
from modular_uav.viz import packed

FORMAT, RATE = "modular_uav.flights/1", 20           # pictures a second
STEP = 5e-4                                          # m, of a stored position: 16 m to each side
MEASURES = (("height", "m"), ("off", "cm"), ("tilt", "deg"), ("speed", "m/s"))
FILES = ("flights.json", "flights.bin")
ERRORS = {"hover": ("hover", "err_cm", "check_hover_cm"), "slot": ("hover", "slot_cm", "check_slot_cm"), "circle": ("circle", "err_cm", "check_circle_cm"),
          "path": ("path", "err_cm", "check_path_cm"), "final": ("final", "err_cm", "check_final_cm")}           # of the log of a flight, and the setting that limits it


class Recorder:
    """Watches the first `keep` flights of a Batch while it flies (Batch.fly)."""

    def __init__(self, keep):
        self.keep, self.times, self.poses, self.measures, self.phases = keep, [], [], [], []

    def __call__(self, batch):
        b, F, N = batch.bodies, min(self.keep, batch.F), batch.M // batch.F
        pos, vel, q, target, m = (x.numpy()[:F * N].reshape(F, N, -1) for x in (b.pos, b.vel, b.q, batch.seats.target, b.mass))
        share = m / m.sum(1, keepdims=True)
        whole = lambda x: (share * x).sum(1)                                                               # noqa: E731
        pose = np.zeros((F, N, 8), "<i2")
        with np.errstate(invalid="ignore"):                     # a flight that broke the simulation: it stays where it last was
            pose[..., :3] = np.nan_to_num(np.clip(np.round(pos / STEP), -32767, 32767))
            pose[..., 3:7] = np.nan_to_num(np.round(32767 * q))
            pose[..., 7] = np.nan_to_num(np.clip(batch.motors.omega.numpy()[:F * N].reshape(F, N, -1).mean(2) * 30 / np.pi, 0, 32767))
        gone = ~np.isfinite(pos).all((1, 2))
        if gone.any() and self.poses:
            pose[gone] = self.poses[-1][gone]
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[..., 0] ** 2 + q[..., 1] ** 2), -1, 1))).max(1)
        self.times.append(float(batch.clock.numpy()[0] * batch.dt))
        self.poses.append(pose)
        self.measures.append(np.array([whole(pos)[:, 2], 100 * np.linalg.norm(whole(pos - target), axis=1), tilt, np.linalg.norm(whole(vel), axis=1)], "<f4"))
        self.phases.append(np.where(batch.flights.over.numpy()[:F] == 1, -1, batch.flights.phase.numpy()[:F]))


def _phases(rows, times, names):
    """[[name, start]] of one flight, and when it was over, in s."""
    out, last = [], None
    for t, p in zip(times, rows):
        if p == -1:
            return out, t
        if p != last:
            out.append([names[p], round(t, 3)])
            last = p
    return out, times[-1]


def write(folder, cfg, mission, recorders, flown, device):
    """The recording of the first flights of a batch. flown: [{seed, checks, log}], as many as were recorded or more."""
    from modular_uav.batch.mission import PHASES
    from modular_uav.viz import export, gallery
    folder, frames = Path(folder), max(len(r.times) for r in recorders)
    longest = max(recorders, key=lambda r: len(r.times)).times
    stretch = lambda rows: np.stack([*rows, *[rows[-1]] * (frames - len(rows))])                             # noqa: E731
    poses = np.concatenate([stretch(r.poses) for r in recorders], 1)                                        # frames, flights, modules, 8
    measures = np.concatenate([stretch(r.measures) for r in recorders], 2).transpose(1, 2, 0)              # measures, flights, frames
    phases = np.concatenate([stretch(r.phases) for r in recorders], 1).T
    with open(folder / FILES[1], "wb") as f:
        f.write(poses.tobytes())
        f.write(np.ascontiguousarray(measures).tobytes())
    settings, n = vars(cfg), mission.N
    variant = gallery.variant_of(settings)
    flights = []
    for one, rows in zip(flown, phases):
        steps, over = _phases(rows, longest, PHASES)
        summary = dict(checks=one["checks"], exit_code=int(not all(one["checks"].values())), missions=[dict(log=one["log"])])
        flights.append(dict(seed=one["seed"], **({"value": next(iter(one["changed"].values()))} if one.get("changed") else {}), passed=all(one["checks"].values()), end=re.sub(r", (all|\d+ of \d+) home$", "", gallery.how_it_ended(summary, variant)), why=gallery.way_home(summary),
                            over=round(over, 3), phases=steps, failed=[k for k, ok in one["checks"].items() if not ok],
                            errors={k: round(float(one["log"][phase][key]), 3) for k, (phase, key, _) in ERRORS.items() if np.isfinite(one["log"].get(phase, {}).get(key, np.nan))}))
    kinds = list(mission.mtypes)
    manifest = dict(
        format=FORMAT, scenario=cfg.scenario, variant=variant, title=gallery.what_flew(settings, n), did=gallery.what_it_did(settings, n, variant), realism=cfg.realism,
        device=device, rate_hz=RATE, frames=frames, n=n, step_m=STEP, measures=[dict(name=k, unit=u) for k, u in MEASURES], flights=flights,
        flown=len(flown), passed=sum(all(f["checks"].values()) for f in flown), vary=vary.told(cfg),
        limits={k: float(settings[limit]) for k, (_, _, limit) in ERRORS.items()},
        kinds=[np.round(np.asarray(mission.mtypes[k].rods, float).reshape(-1, 2, 3), 6).tolist() for k in kinds],
        modules=[dict(kind=kinds.index(k), scale=float(mission.mtypes[k].mesh_scale)) for k in mission.kinds])
    (folder / FILES[0]).write_text(json.dumps(manifest, separators=(",", ":"), default=float) + "\n")
    alone = type(cfg)(**settings)
    alone.task, alone.seed, alone._source = "dock", 0, {k: v for k, v in cfg._source.items() if not k.startswith("batch_") and k not in ("task", "seed")}
    alone._source["task"] = "scenario"
    export.write_scenario(alone, folder)
    return (folder / FILES[1]).stat().st_size


def read(folder):
    """(manifest, poses (frames, flights, modules, 8), measures (4, flights, frames)) of a recording."""
    man = json.loads((Path(folder) / FILES[0]).read_text())
    return man, *packed.flights(folder, man)


# ------------------------------------------------------------------ for the pages
def find(root):
    """Folders under root that hold many flights."""
    out = []
    for path, folders, files in os.walk(root):
        folders[:] = sorted(d for d in folders if not d.startswith("."))
        if FILES[0] in files and packed.there(path, FILES[1]):
            out.append(Path(path))
    return out


def index(roots):
    """Every recording of many flights under the roots, newest first -> (entries, {id: folder})."""
    entries, where = [], {}
    for i, root in enumerate(roots):
        for folder in find(root):
            if e := entry(folder):
                rel = folder.relative_to(root).as_posix()
                rid = "/".join(([str(i)] if len(roots) > 1 else []) + ["@many" if rel == "." else rel])
                where[rid] = folder
                entries.append(dict(id=rid, **e))
    return sorted(entries, key=lambda e: -e["mtime"]), where


def changes(told):
    """What changes from flight to flight, in words: 'draft strength 0 to 0.5 m/s', 'controller centralised or distributed'."""
    label = told["label"][:1].lower() + told["label"][1:] if not told["label"][:2].isupper() else told["label"]
    return f"{label} {(' to ' if told['steps'] else ' or ').join(told['values'])} {told['unit']}".rstrip()


def entry(folder):
    """One recording of many flights in the words that the gallery uses for a run (gallery.entry); None if it cannot be read."""
    from modular_uav.viz import gallery
    file = Path(folder) / FILES[0]
    try:
        man = json.loads(file.read_text())
        flown, passed = man["flown"], man["passed"]
        notes = [changes(man["vary"])] if man.get("vary") else []
        out = dict({k: man[k] for k in ("did", "realism", "n", "flown", "passed")}, many=True, what=man["title"], notes=notes, label=", ".join([man["title"], f"{flown} times", *notes]),
                   end=f"{passed} of {flown} held", recorded=len(man["flights"]), duration_s=max(f["over"] for f in man["flights"]), mtime=file.stat().st_mtime)
    except (OSError, ValueError, KeyError):
        return None
    group, layout = gallery.place_of(man.get("scenario"))
    asked = {k: v for k, v in (((results.read_summary(folder) or {}).get("provenance") or {}).get("overrides") or {}).items() if k not in results.NAMED}
    state, why = results.status(folder)
    return dict(out, group=group, layout=layout, variant=man.get("variant", "base"), asked=asked, sim="", state=state, stale_because=why[:3])
