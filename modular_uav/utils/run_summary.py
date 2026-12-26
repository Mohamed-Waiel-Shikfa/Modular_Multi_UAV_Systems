"""Run summary JSON (field summary_json): what one task: dock / task: hover run did, for the evidence harness.

Written once at the end of the run, only when summary_json is set (null = nothing written, nothing changes).
Keys: task, scenario, sim, seed (the one actually drawn under realism: full), exit_code, wall_s (s, whole run),
checks {description: passed}, missions [{name, log (mission.py phase values: snap t/gap_cm, hover err_cm/slot_cm,
failure max_tilt/drop, recover time/z_min, final err_cm, circle err_cm, path err_cm, land z/tilt/speed, stopped t/phase/reason of a flight that
was given up, home t/landed/of/reason of its way back), phases
{PHASE: [t_start, t_end] s, sim time}, checks}], realism_fields (every field one simulation
shares, the evidence-harness ones aside), diagnostics (of the last substep) and
provenance (utils/results.py: the settings, code and versions that produced the run).
"""
import json
from pathlib import Path

import numpy as np

from modular_uav.utils import results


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
    out = dict(task=cfg.task, scenario=cfg.scenario, sim=cfg.sim,
               seed=sim.seed, exit_code=int(code),
               wall_s=wall_s, checks=checks, missions=missions,
               realism_fields={f.name: getattr(cfg, f.name) for f in FIELDS
                               if not f.per_mission and not f.extra.get("evidence")},
               diagnostics=sim.diagnostics,
               hover_duration=cfg.hover_duration if cfg.task == "hover" else None,
               provenance=results.stamp(cfg))
    path = Path(cfg.summary_json)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(plain(out), indent=1) + "\n")
