"""Scenario preview for the Fly page (POST /api/preview): the geometry and planned timeline, no physics.

The scenario is loaded with the real loader and built with the real mission code (dock/world.py missions(): layouts,
module types, staging, ground grid, failure selection, include placement), so the preview shows what the run will fly.
Nothing is stepped. The result is a list of keyframes, each the state of every module (world position, m;
quaternion x y z w, body -> world) at one planned moment, assuming every phase succeeds:

  ground -> staged (rise_t) -> docked (+ close_t, the snap) -> hover (one settling time)
  [failure: climb to fail_z, failing modules at `outage` thrust] -> [recovered: + outage_t, a typical recovery, and a
  hover of one settling time] -> [circle: laps x lap_t] -> [path: as planned, `path` holds its points and its line] ->
  landed (two-speed descent)

Times are what the plan leads to: the experiment judges its own timings (dock/mission.py, Judge), so a run goes on as soon
as a phase has held, and later when it needs longer.
task: hover shows its one module rising to hover_target. Results are cached by the YAML text (LRU).
"""
import hashlib
import threading
import time
from collections import OrderedDict

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from modular_uav.config import drones, experiments
from modular_uav.config.scenario_text import _clean, load_text
from modular_uav.dock import layouts, world
from modular_uav.dock.mission import cruise_height, hover_point, start_height
from modular_uav.models import module

RECOVERY = 3.0                   # s, a typical recovery: 1.6 s for tetra/recursive, 3.6 s for box/3x3
_cache, _lock, _build_lock = OrderedDict(), threading.Lock(), threading.Lock()
CACHE_SIZE = 48
LINE = 120                       # points of the drawn path
LABELS = dict(ground="On the ground", stage="Rise to staging", dock="Converge and dock", hover="Hover",
              fail="Failure", recover="Recover", circle="Circle", path="Path", land="Land", target="Rise to target", end="Hold")


def _r(a, d=4):
    return np.round(np.asarray(a, float), d).tolist()


def _types(mtypes):
    out = {}
    for kind, t in mtypes.items():
        out[str(kind)] = dict(name=t.name, rods=_r([[a, b] for a, b in t.rods], 5), color=_r(t.color[:3], 3),
                              scale=round(float(t.scale), 4), radius=round(float(t.radius), 4),
                              rod_radius=float(t.rod_radius), arm=round(t.drone.L * float(t.scale), 4), prop=round(t.drone.PROP_RADIUS * float(t.scale), 5),
                              mass_g=round(1000 * float(t.mass), 1))
    return out


def schedule(m):
    """Planned times (s) at which one dock mission reaches each keyframe's state."""
    c, rest_z, settles = m.cfg, m.rest_z, m.judge.patience
    t = dict(ground=0.0, stage=c.rise_t, dock=c.rise_t + c.close_t)
    t["hover"] = t["dock"] + settles
    now, z_h = t["hover"], cruise_height(c)
    if c.failure:
        now += abs(c.fail_z - c.meet_z) / c.climb_rate
        t["fail"] = now
        now += c.outage_t + RECOVERY + settles
        t["recover"] = now
    if c.circle:
        now += c.laps * c.lap_t
        t["circle"] = now
    end = z_h
    if m.path:
        now += len(m.path.pos) / c.freq
        t["path"], end = now, m.path.pos[-1, 2]
    fast = max(end - max(c.land_slow_below, rest_z), 0) / c.land_speed
    slow = max(min(end, c.land_slow_below) - rest_z, 0) / c.land_speed_low
    t["land"] = now + fast + slow + 1.0                   # DONE holds 1 s after touchdown
    return t, z_h


def _mission(m):
    """One dock mission: its modules and its state at each keyframe it has."""
    c, off = m.cfg, m.offset
    quat = lambda R: Rotation.from_matrix(R).as_quat()               # noqa: E731
    qa, qq = quat(m.A), quat(m.Q)
    t, z_h = schedule(m)

    def at(xy, z, q, **flags):
        return dict(pos=_r(np.column_stack([xy, z]), 4), quat=_r(q, 5), **flags)

    slot = m.p[:, :2] + off
    states = dict(
        ground=at(m.ground + off, m.z0, qa, rotors=False),
        stage=at(m.stage_scale * m.p[:, :2] + off, m.stage_z + m.stage_scale * m.p[:, 2], qa, rotors=True),
        dock=at(slot, c.meet_z + m.p[:, 2], qq, rotors=True, welded=True, snap=True),
        hover=at(slot, c.meet_z + m.p[:, 2], qq, rotors=True, welded=True))
    if c.failure:
        states["fail"] = at(slot, c.fail_z + m.p[:, 2], qq, rotors=True, welded=True, failing=True)
        states["recover"] = at(slot, z_h + m.p[:, 2], qq, rotors=True, welded=True)
    circle = None
    if c.circle:
        states["circle"] = at(slot, z_h + m.p[:, 2], qq, rotors=True, welded=True, path="circle")
        circle = dict(cx=round(float(off[0] - c.radius), 4), cy=round(float(off[1]), 4), r=float(c.radius),
                      z=round(float(z_h), 4), laps=float(c.laps))
    path = None
    if m.path:                                            # it lands below the last point, turned as it came there
        turned, home = Rotation.from_euler("z", m.path.yaw[-1]), np.array([*off, 0.0])
        slot, qq = (turned.apply(m.p) + m.path.pos[-1] + home)[:, :2], (turned * Rotation.from_matrix(m.Q)).as_quat()
        states["path"] = at(slot, m.path.pos[-1, 2] + m.p[:, 2], qq, rotors=True, welded=True, path="path")
        some = np.linspace(0, len(m.path.pos) - 1, min(LINE, len(m.path.pos))).astype(int)
        path = dict(points=_r(np.reshape(c.waypoints, (-1, 3)) + home), line=_r(m.path.pos[some] + home))
    states["land"] = at(slot, m.rest_z + m.p[:, 2], qq, rotors=False, welded=True)
    mask = m.mask.tolist() if m.mask is not None else None
    what = f"{c.tiling} tiling" if c.cage == "tiling" else f"{c.cage}"
    corners = np.concatenate([m.p[i] + m.mtypes[k].vertices @ m.Q[i].T for i, k in enumerate(m.kinds)])[:, :2]
    return dict(name=m.name or "assembly", cage=c.cage, layout=c.layout, what=what, N=int(m.N),
                types=_types(m.mtypes), kinds=[str(k) for k in m.kinds], pairs=[list(map(int, p)) for p in m.pairs],
                mask=mask, edge=np.flatnonzero(layouts.failure_selection("edge", m.p)).tolist(), offset=_r(off), circle=circle, path=path, times={k: round(v, 3) for k, v in t.items()},
                states=states, failing=int(m.mask.sum()) if m.mask is not None else 0, outage=c.outage,
                meet_z=c.meet_z, fail_z=c.fail_z if c.failure else None, planned_s=round(t["land"], 2),
                mass_kg=round(float(sum(m.mtypes[k].mass for k in m.kinds)), 4), wide_m=round(float(np.ptp(corners, axis=0).max()), 3))


def _dock(cfg):
    ms = [_mission(m) for m in world.missions(cfg)]
    order = ["ground", "stage", "dock", "hover", "fail", "recover", "circle", "path", "land"]
    keys = [k for k in order if any(k in m["states"] for m in ms)]
    detail = dict(stage="staging points", dock="snap: welds close", hover=f"meet_z {cfg.meet_z:g} m",
                  fail=f"outage {cfg.outage:g} x thrust for {cfg.outage_t:g} s",
                  recover="recovered, and still again", circle=f"{cfg.laps:g} laps, r {cfg.radius:g} m",
                  path=f"{len(cfg.waypoints) // 3} points, {cfg.path_speed:g} m/s" if cfg.waypoints else "")
    frames = [dict(id=k, label=LABELS[k], detail=detail.get(k, ""),
                   t=max(m["times"][k] for m in ms if k in m["times"])) for k in keys]
    # a mission without this keyframe (failure, circle off in it) holds its previous state
    for m in ms:
        last = None
        for k in keys:
            last = m["states"].get(k) or dict(last, snap=False, path=None, failing=False)
            m["states"][k] = last
        m["states"] = [m["states"][k] for k in keys]
    summary = dict(task="dock", modules=sum(m["N"] for m in ms), pairs=sum(len(m["pairs"]) for m in ms),
                   failing=sum(m["failing"] for m in ms), planned_s=float(max(m["planned_s"] for m in ms)),
                   missions=[dict(name=m["name"], what=m["what"], layout=m["layout"], N=m["N"]) for m in ms])
    return ms, frames, summary


def _hover(cfg):
    t = next(iter(module.types(cfg, [0]).values()))
    z0, target = start_height(cfg, t.bottom), hover_point(cfg)
    q = [[0, 0, 0, 1]]
    states = [dict(pos=_r([[0, 0, z0]]), quat=q, rotors=False), dict(pos=_r([target]), quat=q, rotors=True),
              dict(pos=_r([target]), quat=q, rotors=True)]
    geometric = cfg.hover_controller == "geometric"
    frames = [dict(id="ground", label=LABELS["ground"], detail="", t=0.0),
              dict(id="target", label=LABELS["target"], t=cfg.rise_t if geometric else None,
                   detail="takeoff ramp over rise_t" if geometric else "stock PID: no planned ramp"),
              dict(id="end", label=LABELS["end"], detail=f"hover_tol {cfg.hover_tol:g} m", t=cfg.hover_duration)]
    m = dict(name="hover", cage=cfg.cage, layout=None, what=cfg.cage, N=1, types=_types({0: t}), kinds=["0"],
             pairs=[], mask=None, offset=[0, 0], circle=None, path=None, states=states, failing=0,
             planned_s=cfg.hover_duration, mass_kg=round(float(t.mass), 4), wide_m=round(2 * float(t.radius), 3))
    summary = dict(task="hover", modules=1, pairs=0, failing=0, planned_s=cfg.hover_duration,
                   missions=[dict(name="hover", what=cfg.cage, layout=None, N=1)])
    return [m], frames, summary


class NotAFlight(Exception):
    pass


def build(cfg):
    if cfg.task == "dock":
        return _dock(cfg)
    if cfg.task == "hover":
        return _hover(cfg)
    raise NotAFlight(f"the preview covers task: dock and task: hover; task: {cfg.task} is a study, not a flight")


def planned_seconds(cfg):
    """s, planned sim time of a dock or hover run (the progress estimate of a job); None for other tasks."""
    try:
        return build(cfg)[2]["planned_s"] if cfg.task in ("dock", "hover") else None
    except (SystemExit, Exception):                     # noqa: BLE001 (a broken layout has no plan)
        return None


def _own():
    """The state of the user's own drones and experiments, which a text may name."""
    return [(f.name, f.stat().st_mtime_ns) for folder in (drones.OWN, experiments.OWN) for f in sorted(folder.glob("*.yaml"))]


def preview(text):
    """POST /api/preview."""
    key = hashlib.sha1(f"{text}{_own()}".encode()).hexdigest()
    with _lock:
        if key in _cache:
            _cache.move_to_end(key)
            return dict(_cache[key], cached=True)
    t0 = time.perf_counter()
    with _build_lock:                                    # one build at a time: they are CPU bound
        cfg, _, err = load_text(text)
        if err:
            out = dict(ok=False, error=err)
        else:
            try:
                missions, frames, summary = build(cfg)
                out = dict(ok=True, missions=missions, keyframes=frames, summary=summary)
            except SystemExit as e:                      # layouts and missions exit with "config error: ..."
                out = dict(ok=False, error=_clean(e.code, "\0"))
            except NotAFlight as e:
                out = dict(ok=False, error=str(e))
            except Exception as e:                       # noqa: BLE001 (shown over the preview, never a 500)
                out = dict(ok=False, error=f"{type(e).__name__}: {e}")
    out["build_ms"] = round(1000 * (time.perf_counter() - t0), 1)
    with _lock:
        _cache[key] = out
        while len(_cache) > CACHE_SIZE:
            _cache.popitem(last=False)
    return dict(out, cached=False)


def outline(mission):
    """Each cage seen from above as a polygon [[x, y]], the lowest first, in a box of size 1 around the middle."""
    cages = []
    for i in np.argsort(mission.p[:, 2], kind="stable"):
        points = (mission.p[i] + mission.mtypes[mission.kinds[i]].vertices @ mission.Q[i].T)[:, :2]
        hull = points[ConvexHull(points).vertices]
        first = min(range(len(hull)), key=lambda k: tuple(hull[k].round(6)))       # the corner it starts at differs by machine
        cages.append(np.roll(hull, -first, axis=0))
    low, high = np.min([c.min(0) for c in cages], 0), np.max([c.max(0) for c in cages], 0)
    return [(c - (low + high) / 2) / (high - low).max() for c in cages]
