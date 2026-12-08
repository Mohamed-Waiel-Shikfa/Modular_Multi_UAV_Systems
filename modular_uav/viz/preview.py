"""Scenario preview for the Simulate page (POST /api/preview): the geometry and planned timeline, no physics.

The scenario is loaded with the real loader and built with the real mission code (dock/world.py missions(): layouts,
module types, staging, ground grid, failure selection, include placement), so the preview shows what the run will fly.
Nothing is stepped. The result is a list of keyframes, each the state of every module (world position, m;
quaternion x y z w, body -> world) at one planned moment, assuming every phase succeeds:

  ground -> staged (rise_t) -> docked (+ close_t, the snap) -> hover (+ hover_t)
  [failure: climb to fail_z, hold_t, failing modules at `outage` thrust] -> [recovered: + outage_t, up to the
  5 s recovery allowance of planned_duration, + final_t] -> [circle: laps x lap_t] -> landed (two-speed descent)

Times are planned sim seconds from the fields (the real run snaps and recovers when the physics lets it).
task: hover shows its one module rising to hover_target. Results are cached by the YAML text (LRU).

Speed: the slow part is the tiling patch (dock/tilings.py _patch, O(tiles^2) point-in-polygon tests: ~5 s for
3.4.6.4 at size 2). It is a pure function of (tiling, reach), so this module memoises it in the server process.
"""
import functools
import itertools
import hashlib
import threading
import time
from collections import OrderedDict

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.config.scenario_text import _clean, load_text
from modular_uav.dock import layouts, tilings, world
from modular_uav.dock.mission import start_height
from modular_uav.models import module

def fast_patch(name, reach):
    """tilings._patch with its point-in-tile tests vectorised: the same tiles in the same order (tested against
    the original in tests/test_simulate.py), ~50x faster. Every candidate triangle centroid is tested against
    every tile at once instead of one tile at a time."""
    if name == "3.3.3.3.3.3":
        return _slow_patch(name, reach)                  # no point-in-tile tests there
    a1, a2, cell = tilings.CELLS[name]
    a1, a2 = np.array(a1, float), np.array(a2, float)
    Tile = tilings.Tile
    tiles = [Tile(t.n, t.centre + i * a1 + j * a2, t.angle)
             for i, j in itertools.product(range(-reach, reach + 1), repeat=2) for t in cell]
    cand = []                                            # (centroid, outward angle), in the original order
    for t in tiles:
        c = tilings.corners(t)
        for p, q in zip(c, np.roll(c, -1, 0)):
            mid, out = (p + q) / 2, (p + q) / 2 - t.centre
            out /= np.linalg.norm(out)
            cand.append((mid + out * tilings.S3 / 6, np.arctan2(out[1], out[0])))
    P = np.array([c for c, _ in cand])
    inside = np.zeros(len(P), bool)
    for n in sorted({t.n for t in tiles}):
        C = np.array([tilings.corners(t) for t in tiles if t.n == n])          # (m, n, 2)
        E = np.roll(C, -1, 1) - C
        cross = (E[None, :, :, 0] * (P[:, None, None, 1] - C[None, :, :, 1])
                 - E[None, :, :, 1] * (P[:, None, None, 0] - C[None, :, :, 0]))   # (K, m, n)
        inside |= np.all(cross > 1e-6, axis=2).any(axis=1)
    tris = {}
    for (centroid, ang), hit in zip(cand, inside):
        if not hit:
            tris.setdefault(tuple(np.round(centroid, 5)), Tile(3, centroid, ang))
    return tiles + list(tris.values())


_slow_patch = getattr(tilings._patch, "__wrapped__", tilings._patch)
if not hasattr(tilings._patch, "cache_info"):            # memoised drop-in, this (server) process only
    tilings._patch = functools.lru_cache(maxsize=64)(fast_patch)

RECOVER_ALLOWANCE = 5.0          # s, as planned_duration (dock/mission.py)
_cache, _lock, _build_lock = OrderedDict(), threading.Lock(), threading.Lock()
CACHE_SIZE = 48
LABELS = dict(ground="On the ground", stage="Rise to staging", dock="Converge and dock", hover="Hover",
              fail="Failure", recover="Recover", circle="Circle", land="Land", target="Rise to target", end="Hold")


def _r(a, d=4):
    return np.round(np.asarray(a, float), d).tolist()


def _types(mtypes):
    out = {}
    for kind, t in mtypes.items():
        out[str(kind)] = dict(name=t.name, rods=_r([[a, b] for a, b in t.rods], 5), color=_r(t.color[:3], 3),
                              scale=round(float(t.scale), 4), radius=round(float(t.radius), 4),
                              rod_radius=float(t.rod_radius), arm=round(0.0397 * float(t.scale), 4),
                              mass_g=round(1000 * float(t.mass), 1))
    return out


def schedule(c, rest_z=0.0):
    """Planned times (s) at which each keyframe's state is reached for one dock mission config."""
    t = dict(ground=0.0, stage=c.rise_t, dock=c.rise_t + c.close_t)
    t["hover"] = t["dock"] + c.hover_t
    now, z_h = t["hover"], c.meet_z
    if c.failure:
        now += abs(c.fail_z - c.meet_z) / c.climb_rate + c.hold_t
        t["fail"] = now
        now += c.outage_t + RECOVER_ALLOWANCE + c.final_t
        t["recover"] = now
        z_h = max(c.meet_z, c.fail_z)
    if c.circle:
        now += c.laps * c.lap_t
        t["circle"] = now
    fast = max(z_h - max(c.land_slow_below, rest_z), 0) / c.land_speed
    slow = max(min(z_h, c.land_slow_below) - rest_z, 0) / c.land_speed_low
    t["land"] = now + fast + slow + 1.0                   # DONE holds 1 s after touchdown
    return t, z_h


def _mission(m):
    """One dock mission: its modules and its state at each keyframe it has."""
    c, off = m.cfg, m.offset
    quat = lambda R: Rotation.from_matrix(R).as_quat()               # noqa: E731
    qa, qq = quat(m.A), quat(m.Q)
    t, z_h = schedule(c, m.rest_z)

    def at(xy, z, q, **flags):
        return dict(pos=_r(np.column_stack([xy, z]), 4), quat=_r(q, 5), **flags)

    slot = m.p[:, :2] + off
    states = dict(
        ground=at(m.ground + off, m.z0, qa, rotors=False),
        stage=at(m.s0 * m.p[:, :2] + off, m.cz0 + m.s0 * m.p[:, 2], qa, rotors=True),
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
    states["land"] = at(slot, m.rest_z + m.p[:, 2], qq, rotors=False, welded=True)
    mask = m.mask.tolist() if m.mask is not None else None
    what = f"{c.tiling} tiling" if c.cage == "tiling" else f"{c.cage}"
    return dict(name=m.name or "assembly", cage=c.cage, layout=c.layout, what=what, N=int(m.N),
                types=_types(m.mtypes), kinds=[str(k) for k in m.kinds], pairs=[list(map(int, p)) for p in m.pairs],
                mask=mask, edge=np.flatnonzero(layouts.failure_selection("edge", m.p)).tolist(), offset=_r(off), circle=circle, times={k: round(v, 3) for k, v in t.items()},
                states=states, failing=int(m.mask.sum()) if m.mask is not None else 0, outage=c.outage,
                meet_z=c.meet_z, fail_z=c.fail_z if c.failure else None, planned_s=round(t["land"], 2))


def _dock(cfg):
    ms = [_mission(m) for m in world.missions(cfg)]
    order = ["ground", "stage", "dock", "hover", "fail", "recover", "circle", "land"]
    keys = [k for k in order if any(k in m["states"] for m in ms)]
    detail = dict(stage="staging points", dock="snap: welds close", hover=f"meet_z {cfg.meet_z:g} m",
                  fail=f"outage {cfg.outage:g} x thrust for {cfg.outage_t:g} s",
                  recover=f"up to {RECOVER_ALLOWANCE:g} s + final_t", circle=f"{cfg.laps:g} laps, r {cfg.radius:g} m")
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
    z0, target = start_height(cfg, t.bottom), np.array(cfg.hover_target, float)
    q = [[0, 0, 0, 1]]
    states = [dict(pos=_r([[0, 0, z0]]), quat=q, rotors=False), dict(pos=_r([target]), quat=q, rotors=True),
              dict(pos=_r([target]), quat=q, rotors=True)]
    geometric = cfg.hover_controller == "geometric"
    frames = [dict(id="ground", label=LABELS["ground"], detail="", t=0.0),
              dict(id="target", label=LABELS["target"], t=cfg.rise_t if geometric else None,
                   detail="takeoff ramp over rise_t" if geometric else "stock PID: no planned ramp"),
              dict(id="end", label=LABELS["end"], detail=f"hover_tol {cfg.hover_tol:g} m", t=cfg.hover_duration)]
    m = dict(name="hover", cage=cfg.cage, layout=None, what=cfg.cage, N=1, types=_types({0: t}), kinds=["0"],
             pairs=[], mask=None, offset=[0, 0], circle=None, states=states, failing=0,
             planned_s=cfg.hover_duration)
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


def preview(text):
    """POST /api/preview."""
    key = hashlib.sha1(text.encode()).hexdigest()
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
