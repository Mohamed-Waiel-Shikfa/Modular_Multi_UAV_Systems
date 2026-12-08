"""Run summary JSON (field summary_json): what one task: dock / task: hover run did, for the evidence harness.

Written once at the end of the run, only when summary_json is set (null = nothing written, nothing changes).
Keys: task, scenario, sim, seed (the one actually drawn under realism: full), exit_code, wall_s (s, whole run),
checks {description: passed}, missions [{name, log (mission.py phase values: snap t/gap_cm, hover err_cm/slot_cm,
failure max_tilt/drop, recover time/z_min, final err_cm, circle err_cm, land z/tilt/speed), phases
{PHASE: [t_start, t_end] s, sim time}, checks}], realism_fields (every realism-group field but the
evidence-harness ones) and diagnostics (sim.realism.diagnostics at the last substep, {} under realism: ideal).
"""
import json
from pathlib import Path

import numpy as np


def plain(x):
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return plain(x.tolist())
    if isinstance(x, (np.bool_, bool)):
        return bool(x)
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, (np.floating, float)):
        return float(x) if np.isfinite(x) else None
    return x


def phases(trace):
    """{phase: [first t, last t]} from a mission trace [(t, phase, ...), ...] (sim time, s)."""
    out = {}
    for t, phase, *_ in trace:
        out.setdefault(phase, [t, t])[1] = t
    return out


def write_world(cfg, ms, wall_s, sim, code):
    """task: dock: every mission's log, phases and checks (descriptions prefixed by `[name] ` in worlds)."""
    from modular_uav.dock import checks as ck
    missions, merged = [], {}
    for m in ms:
        c = ck.evaluate(m.cfg, m.log, m.N, m.mask, m.rest_z)
        merged.update({m.tag + k: v for k, v in c.items()})
        missions.append(dict(name=m.name, n=m.N, log=m.log, phases=phases(m.trace), checks=c))
    write(cfg, merged, missions, wall_s, sim, code)


def write(cfg, checks, missions, wall_s, sim, code):
    """checks: {description: passed}; missions: [{name, log, phases, checks}]; sim: the (closed) Sim."""
    from modular_uav.config.fields import FIELDS
    realism = getattr(sim, "realism", None)
    out = dict(task=cfg.task, scenario=cfg.scenario, sim=cfg.sim,
               seed=realism.rng.seed if realism is not None else cfg.seed, exit_code=int(code),
               wall_s=wall_s, checks=checks, missions=missions,
               realism_fields={f.name: getattr(cfg, f.name) for f in FIELDS
                               if f.group == "realism" and not f.extra.get("evidence")},
               diagnostics=dict(getattr(realism, "diagnostics", {}) or {}),
               hover_duration=cfg.hover_duration if cfg.task == "hover" else None)
    path = Path(cfg.summary_json)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(plain(out), indent=1) + "\n")
