"""Replay gallery index (task: replay with a replay_dir that holds many runs).

A run is a folder with replay.json and replay.bin (viz/export.py). `index(roots)` walks every root (any depth,
hidden folders skipped) and returns one entry per run, built from the manifest only, plus two small reads:

- summary.json next to replay.json (written by ensemble runs, --summary_json): pass = exit_code 0 and every
  check passed; absent -> None (unknown);
- compute time wall_s: the manifest's (runs recorded since 2026-12-05), else summary.json's, else None;
- the pose block of the last frame of replay.bin (n x 7 floats, one seek): the top-view schematic of the module
  layout (cage rods projected on x-y, metres). The rest of the .bin is never read.

Each entry also says where it belongs in the gallery's cards (the client only groups on these keys): `group` (box,
tetra, triangle, hex, dodeca, tiling, world, hover, realism, showcase, simulate or other), `layout` ("box/3x3"; the card),
`variant` (base, circle or fail: the row of the card's result grid) and `card` (a plain title). index() adds `blurb`,
the one sentence that says what makes the layout different (line 1 of its scenario file's header).

Entries are cached by (path, mtime, size) of replay.json, replay.bin and summary.json, so a re-scan of ~170 runs
only parses what changed. Thread-safe (the server is threaded).
"""
import json
import os
import re
import threading
from pathlib import Path

import numpy as np

SKIP_DIRS = {"__pycache__", "node_modules", "vendor"}
_cache, _lock = {}, threading.Lock()


def is_run(folder):
    folder = Path(folder)
    return (folder / "replay.json").is_file() and (folder / "replay.bin").is_file()


def find_runs(root):
    """Run folders under root (root itself included), sorted by relative path."""
    root, out = Path(root), []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if not d.startswith(".") and d not in SKIP_DIRS)
        if "replay.json" in filenames and "replay.bin" in filenames:
            out.append(Path(dirpath))
    return out


def run_id(i, rel, multi):
    """URL id of a run: its path relative to its root, prefixed by the root's index when there are several."""
    parts = ([str(i)] if multi else []) + ([] if rel == "." else [rel])
    return "/".join(parts) or "."


def family(scenario):
    """'scenarios/tetra/4.yaml' -> ('tetra', '4') (runs from before 2026-12-08 have ('tetra/4', 'base')); anything else -> ('other', stem)."""
    if not scenario:
        return "other", ""
    p = Path(str(scenario)).with_suffix("").as_posix()
    if "scenarios/" in p:
        p = p.split("scenarios/", 1)[1]
    head, _, name = p.rpartition("/")
    return head or "other", name


CAGES = ("box", "tetra", "triangle", "hex", "dodeca", "tiling")
GROUPS = CAGES + ("world", "hover", "realism", "showcase")
VARIANTS = ("base", "circle", "fail")
ROOT = Path(__file__).resolve().parents[2]            # the repo root: scenarios/ lives here
TITLES = {
    "box/3x3": "3 × 3 square", "box/diamond": "Diamond (rows 1-2-3-2-1)", "box/pair": "Box pair",
    "box/rows": "Rows 3-2-2-3", "tetra/4": "Tetra pyramid of 4", "tetra/10": "Tetra pyramid of 10",
    "tetra/recursive": "Recursive tetra pyramid", "triangle/edge3": "Triangle of 3 (edge docking)",
    "triangle/edge6": "Triangle of 6 (edge docking)", "triangle/face4": "Four triangles (face docking)",
    "triangle/face6": "Hexagon of 6 triangles", "hex/7": "Hex flower of 7", "hex/pair": "Hex pair",
    "dodeca/quad": "Quadrotor (Fig. 13a)", "dodeca/hexa": "Hexarotor (Fig. 13b)",
    "dodeca/hexa6dof": "6-DOF hexarotor (Fig. 13c)", "dodeca/tetraquad": "Tetrahedron quadrotor (Fig. 13d)",
    "dodeca/tetradeca": "Tetrahedron decarotor (Fig. 13e)", "dodeca/tetrahexadeca": "Tetrahedron hexadecarotor (Fig. 13f)",
    "tiling/dodecagons": "Truncated trihexagonal (4.6.12)", "tiling/elongated": "Elongated triangular (3.3.3.4.4)",
    "tiling/kagome": "Kagome tiling (3.6.3.6)", "tiling/octagons": "Truncated square (4.8.8)",
    "tiling/rhombitri": "Rhombitrihexagonal (3.4.6.4)", "tiling/snub": "Snub square (3.3.4.3.4)",
    "world/paper": "The paper's six Dodecacopters", "world/zoo": "Zoo: every cage at once",
    "hover/none": "Hover: bare Crazyflie", "hover/box": "Hover: box cage", "hover/tetra": "Hover: tetra cage",
    "hover/triangle": "Hover: triangle cage", "hover/hex": "Hover: hex cage", "hover/dodeca": "Hover: dodeca cage",
    "realism/battery_hover": "Battery hover", "realism/ground_sweep": "Ground-effect sweep",
    "realism/hover_jitter": "Hover jitter", "realism/imu_static": "IMU at rest", "realism/motor_step": "Motor step response",
    "showcase/pair-positioning-off": "No positioning", "showcase/box3x3-decentralised": "Decentralised control",
    "showcase/box3x3-distributed": "Distributed control", "showcase/box3x3-no-lag-comp": "No lag compensation",
    "showcase/octagons-no-froude": "No Froude scaling", "showcase/hover-stock-pid": "Stock PID hover",
    "showcase/tetradeca-no-aero": "Tetradeca, aerodynamics off", "showcase/tetrahexadeca-no-aero": "Tetrahexadeca, aerodynamics off",
    "showcase/rhombitri-no-aero": "Rhombitrihexagonal, aerodynamics off",
    "showcase/box3x3-elastic": "Elastic cage", "showcase/box3x3-elastic-no-aero": "Elastic cage, aerodynamics off",
    "showcase/box3x3-upstream-downwash": "Upstream downwash model", "showcase/upstream-hover": "Upstream hover (stock)",
}

# ------------------------------------------------------------------ the gallery's sections (edit here)
# The page lists these, in order, after "Your runs" and before "Other recorded runs" (every run no entry shows).
# key/title/about: the section; short: its name in the sticky index (default: title).
# entries: one card each, in this order. layout: 'box/3x3' or 'showcase/<name>' (see layout_of); variants: optional
# subset of base/circle/fail (default all); sub: optional subheading the cards are grouped under; note: optional one
# line on why the run fails (shown as "Why:"). A layout may appear in several sections. An entry with no
# recorded runs is skipped (no empty card). The client gets this list as gallery.json "showcase".
_CAGE_LAYOUTS = {"box": "pair 3x3 diamond rows", "tetra": "4 10 recursive", "triangle": "edge3 edge6 face4 face6",
                 "hex": "pair 7", "dodeca": "quad hexa hexa6dof tetraquad tetradeca tetrahexadeca",
                 "tiling": "rhombitri kagome snub elongated octagons dodecagons"}
def _variety(realism):
    return dict(key=f"variety-{realism}", title="Cage variety", short="Cages", realism=realism,
                about="Every cage and layout the library can build, flying the plain mission (dock and hover).",
                entries=[dict(layout=f"{c}/{n}", variants=["base"], sub=c.capitalize()) for c, ns in _CAGE_LAYOUTS.items()
                         for n in ns.split()]
                        + [dict(layout="world/zoo", variants=["base"], sub="Worlds"),
                           dict(layout="world/paper", variants=["base"], sub="Worlds")])


def _missions(realism):
    return dict(key=f"missions-{realism}", title="Missions", short="Missions", realism=realism,
                about="One module hovers on the stock PID, bare or caged; an assembly docks, hovers, flies the circle "
                      "and keeps flying after a module fails.",
                entries=[dict(layout="hover/none", variants=["base"]), dict(layout="hover/box", variants=["base"]),
                         dict(layout="hover/tetra", variants=["base"]), dict(layout="box/3x3")])


# The story the page tells, top to bottom: what we were handed, what we built on it (ideal physics), the same library
# made realistic (full physics), then what breaks it. A section with `chapter` starts a new chapter (its title and
# intro line are drawn above it); `realism` keeps only runs of that preset, so a layout can appear once per chapter.
SHOWCASE = [
    dict(key="upstream", chapter="1 · Where we started",
         chapter_about="The upstream simulators, gym-pybullet-drones and MuJoCo-drones-gym, as we received them.",
         title="What we were handed", short="Upstream", realism="ideal",
         about="One bare Crazyflie hovering on the simulator's stock PID with the upstream physics, and the upstream "
               "downwash model, which breaks as soon as several modules fly at one height.",
         entries=[dict(layout="showcase/upstream-hover"),
                  dict(layout="showcase/box3x3-upstream-downwash",
                       note="the upstream downwash is singular for modules at equal height and blows the grid apart; "
                            "we replaced it with a regularised model")]),
    dict(_variety("ideal"), chapter="2 · What we built",
         chapter_about="Caged modules that dock in the air and fly as one structure, on ideal physics: rigid welds, "
                       "ideal motors, the true state and the regularised downwash."),
    _missions("ideal"),
    dict(_variety("full"), chapter="3 · Made it realistic",
         chapter_about="The same library under full physics: analytic aerodynamics with the jets between modules, "
                       "compliant breakable welds, Crazyflie motors and battery, onboard IMU and EKF, and wind."),
    _missions("full"),
    dict(key="structures", chapter="4 · Breaking it", chapter_about="We tried to break it, to find the gaps and the hard problems worth tackling next. Each section isolates one cause; the cards say why each run fails.",
         title="Failures: 3-D structures", short="3-D structures", realism="full",
         about="Stacked layers fly in each other's jets: the downwash of the upper modules lands on the lower ones and "
               "the stack cannot hold position. With the air model off the same stacks dock and pass (Cage physics below).",
         entries=[dict(layout="dodeca/tetradeca", note="upper layers sit in the jets of the lower ones"),
                  dict(layout="dodeca/tetrahexadeca", note="four stacked quads, each in the others' jets"),
                  dict(layout="world/paper", note="holds the two stacked dodecacopters above")]),
    dict(key="hetero", title="Failures: mixed module sizes", short="Mixed sizes", realism="full",
         about="Tilings whose tiles differ by up to 50x in mass, each carrying a Froude-scaled drone. Big modules blow "
               "strong jets across small ones, and the rhombitrihexagonal tiling still fails with the air model off, "
               "so the mass mismatch itself also breaks the rigid hover.",
         entries=[dict(layout=f"tiling/{t}") for t in ("kagome", "octagons", "dodecagons", "rhombitri")]
                 + [dict(layout="world/zoo", note="holds the rhombitrihexagonal tiling")]),
    dict(key="positioning", title="Failures: no positioning", short="No positioning", realism="full",
         about="Docking needs each module's position. Without a position source the estimate integrates IMU noise, "
               "drifts, and the pair never meets.",
         entries=[dict(layout="showcase/pair-positioning-off",
                       note="positioning: none, so the IMU-only estimate drifts and the modules fly apart")]),
    dict(key="controller", title="Failures: controller choice", short="Controllers", realism="full",
         about="The same cages and physics under other control choices. The default centralised controller with lag "
               "compensation and Froude-scaled bandwidth passes all of these.",
         entries=[dict(layout="showcase/box3x3-decentralised",
                       note="each module tracks its own slot alone: the circle tracking error passes 10 cm"),
                  dict(layout="showcase/box3x3-distributed",
                       note="exchanging errors with neighbours is not enough: the circle tracking error passes 10 cm"),
                  dict(layout="showcase/box3x3-no-lag-comp",
                       note="without the lead on the rotor command the motor lag shakes the snap: no dock within 3 cm"),
                  dict(layout="showcase/octagons-no-froude",
                       note="the 2.6 kg modules' slow rotors cannot follow the small-drone position bandwidth"),
                  dict(layout="showcase/hover-stock-pid",
                       note="the stock PID assumes ideal motors and the true state: it drifts 1 to 4 m")]),
    dict(key="cagephysics", title="Failures: cage physics", short="Cage physics", realism="full",
         about="Full physics stays on but the aerodynamics are switched off (aero: none), or the cage is elastic. "
               "A pass here means the failure with air came from the jets; a failure here comes from the structure itself.",
         entries=[dict(layout="showcase/tetradeca-no-aero", note="passes: without the jets the stack docks"),
                  dict(layout="showcase/tetrahexadeca-no-aero", note="passes: without the jets the stack docks"),
                  dict(layout="showcase/rhombitri-no-aero",
                       note="still fails with no air: the assembly cannot hold a rigid hover"),
                  dict(layout="showcase/box3x3-elastic",
                       note="docks at the 3 cm snap, but the flexing structure hovers 5 to 6 cm off its target (limit 5 cm)"),
                  dict(layout="showcase/box3x3-elastic-no-aero", note="without air it is worse: 13 to 14 cm off target and up to 1.3 cm slot error, so the elastic "
                            "structure itself, not the jets")]),
]


def layout_of(scenario, folder_name="", phases=()):
    """(group, layout, variant) of a run from its scenario path.

    'scenarios/box/3x3/base.yaml' (old) and 'scenarios/box/3x3.yaml' (new) both give ('box', 'box/3x3', ...); the
    variant is the last path part when it is base/circle/fail, else the run folder's _base/_circle/_fail suffix,
    else the manifest phases (a FAILURE phase: fail, a CIRCLE phase: circle, else base). Worlds, hover and realism
    runs have one variant (base). Anything unrecognised is ('other', stem, base)."""
    p = re.sub(r"\.ya?ml$", "", str(scenario or "").replace("\\", "/"))
    if "scenarios/" not in p:
        return "other", Path(p).name or "other", "base"
    parts = p.split("scenarios/", 1)[1].split("/")
    variant = parts.pop() if len(parts) >= 3 and parts[-1] in VARIANTS else None
    if parts[0] not in GROUPS or len(parts) < 2:
        return "other", "/".join(parts), "base"
    group, layout = parts[0], "/".join(parts[:2])
    if group == "showcase":                              # scenarios/showcase/<name>.yaml: one file, variant from the phases
        names = {s.get("phase") for s in phases}
        return group, layout, "fail" if "FAILURE" in names else "circle" if "CIRCLE" in names else "base"
    if group not in CAGES:
        return group, layout, "base"
    if variant is None:
        m = re.search(r"_(base|circle|fail)(?:_|$)", folder_name)
        names = {s.get("phase") for s in phases}
        variant = m.group(1) if m else "fail" if "FAILURE" in names else "circle" if "CIRCLE" in names else "base"
    return group, layout, variant


def card_title(layout):
    return TITLES.get(layout) or layout.split("/")[-1].replace("_", " ").strip().capitalize() or layout


_blurbs = {}
RETIRABLE = {"box", "tetra", "triangle", "hex", "dodeca", "tiling", "world", "hover"}


def header_sentence(path):
    """The first sentence of a YAML file's leading comment ('# box/3x3: Nine ... square. More.' -> 'Nine ... square.');
    a 'name/path: ' prefix is dropped, wrapped comment lines are joined. '' if there is none."""
    lines = []
    try:
        with open(path) as f:
            for raw in f:
                t = raw.strip()
                if not t.startswith("#") or (lines and (t.strip("# ") == "" or re.match(r"#\s*(Mission|python|Fields|Usage|Run)\b", t))):
                    break
                lines.append(t.lstrip("# ").strip())
    except OSError:
        return ""
    text = re.sub(r"^[\w./+-]+:\s+", "", " ".join(x for x in lines if x))
    # first sentence: a period after a word (not "al.", "Fig.", "e.g.", "i.e."), then a capital or a digit
    text = re.split(r"(?<=[a-z)]\.)(?<!\bal\.)(?<!\bFig\.)(?<!e\.g\.)(?<!i\.e\.)\s+(?=[A-Z0-9])", text, maxsplit=1)[0].strip()
    text = re.sub(r"^Fig\.\s*\d+[a-z]?:\s*", "", text)          # the card title already names the figure
    if len(text) > 150:                               # cut at the last clause boundary before 150 characters
        cut = max(text.rfind(c, 40, 150) for c in ";:,")
        text = text[:cut if cut > 0 else text[:147].rfind(" ")].rstrip(" ,;:(") + "..."
    return text[:1].upper() + text[1:]


def blurb(layout):
    """One sentence on what sets this layout apart, from scenarios/<layout>.yaml or <layout>/base.yaml; '' if neither exists."""
    for rel in (f"scenarios/{layout}.yaml", f"scenarios/{layout}/base.yaml"):
        path = ROOT / rel
        try:
            mt = path.stat().st_mtime_ns
        except OSError:
            continue
        with _lock:
            hit = _blurbs.get(path)
        if hit and hit[0] == mt:
            return hit[1]
        text = header_sentence(path)
        with _lock:
            _blurbs[path] = (mt, text)
        return text
    return ""


def quat_rotate(q, v):
    """Rotate points v (..., 3) by unit quaternion q = (x, y, z, w) (body -> world)."""
    u, w = np.asarray(q[:3], float), float(q[3])
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def frame_block(folder, man, name, k=-1):
    """One block (e.g. pose (n, 7), target (n, 3)) of frame k (-1: the last), read with one seek; None if missing."""
    blocks = {b: (off, shape) for b, off, shape in man["frame"]["blocks"]}
    if name not in blocks:
        return None
    off, shape = blocks[name]
    F, size = man["frame"]["floats"], int(np.prod(shape))
    path = Path(folder) / "replay.bin"
    K = path.stat().st_size // (4 * F)
    if K < 1:
        return None
    with open(path, "rb") as f:
        f.seek(4 * ((k % K) * F + off))
        a = np.frombuffer(f.read(4 * size), "<f4")
    return a.reshape(shape).astype(float) if a.size == size and np.isfinite(a).all() else None


def last_pose(folder, man):
    """(n, 7) true pose at the last frame; None if the file is short or the block missing."""
    return frame_block(folder, man, "pose")


def schematic(folder, man):
    """Top view of the planned module layout: {rods: [[x0, y0, x1, y1], ...], centres: [[x, y]], r} (m). Each module
    is drawn at its last target (its slot), turned as it flew if it ended near the slot, else as it started, so a run
    that broke apart still shows the shape it was meant to fly."""
    pose = last_pose(folder, man)
    mods = man.get("modules", [])
    if pose is None or len(pose) != len(mods):
        return None
    target, first = frame_block(folder, man, "target"), frame_block(folder, man, "pose", 0)
    if target is not None and first is not None and len(target) == len(pose):
        near = np.linalg.norm(pose[:, :3] - target, axis=1) < 0.1
        pose = np.hstack([target, np.where(near[:, None], pose[:, 3:], first[:, 3:])])
    rods, centres, r = [], [], 0.02
    for (x, y, z, *q), mod in zip(pose, mods):
        centres.append([round(x, 4), round(y, 4)])
        r = max(r, float(mod.get("arm", 0.04)))
        if mod.get("rods"):
            pts = quat_rotate(q, np.asarray(mod["rods"], float).reshape(-1, 3)) + [x, y, z]
            for a, b in pts.reshape(-1, 2, 3):
                rods.append([round(a[0], 4), round(a[1], 4), round(b[0], 4), round(b[1], 4)])
    return dict(rods=rods, centres=centres, r=round(r, 4))


def verdict(folder):
    """summary.json next to the replay (or summary.<sim>.json above it, sim: both) -> (pass True/False, [failed checks], wall_s or None); none -> (None, [], None)."""
    folder = Path(folder)
    p = folder / "summary.json"
    if not p.is_file():                  # sim: both writes <out>/<sim>/replay.* and <out>/summary.<sim>.json
        p = folder.parent / f"summary.{folder.name}.json"
    if not p.is_file():
        return None, [], None
    try:
        s = json.loads(p.read_text())
    except (OSError, ValueError):
        return None, [], None
    failed = [k for k, v in (s.get("checks") or {}).items() if not v]
    code = s.get("exit_code")
    wall = s.get("wall_s") if isinstance(s.get("wall_s"), (int, float)) else None
    return (code == 0 and not failed) if code is not None else (not failed), failed, wall


def _stamp(folder):
    out = []
    for name in ("replay.json", "replay.bin", "summary.json"):
        try:
            st = (Path(folder) / name).stat()
            out.append((st.st_mtime_ns, st.st_size))
        except OSError:
            out.append(None)
    return tuple(out)


def entry(folder):
    """One run's gallery entry (cached); None if its manifest cannot be read."""
    folder = Path(folder)
    key = _stamp(folder)
    with _lock:
        hit = _cache.get(folder)
        if hit and hit[0] == key:
            return hit[1]
    try:
        man = json.loads((folder / "replay.json").read_text())
    except (OSError, ValueError):
        return None
    fam, name = family(man.get("scenario"))
    run = next((f for f in (folder, folder.parent) if (f / "scenario.yaml").is_file()), None)
    if str(man.get("scenario") or "").endswith("scenario.yaml") and run is not None:
        # a Simulate-page run: its folder names it (sim: both, one replay per backend below it)
        fam, name = "simulate", run.name if run == folder else f"{run.name} · {folder.name}"
        man["title"] = name
    if fam == "simulate":
        group, layout, variant = "simulate", f"simulate/{run.name}", "base"
        card, note = run.name, header_sentence(run / "scenario.yaml")
    else:
        group, layout, variant = layout_of(man.get("scenario"), folder.name, man.get("phases") or ())
        if group == "showcase":                          # a run that broke early never reaches its FAILURE/CIRCLE phase
            try:
                text = (folder / "scenario.yaml").read_text()
                variant = "fail" if "\nfailure: true" in text else "circle" if "\ncircle: true" in text else variant
            except OSError:
                pass
        card, note = card_title(layout), None
    passed, failed, summary_wall = verdict(folder)
    wall = man.get("wall_s") if man.get("wall_s") is not None else summary_wall
    try:
        sketch = schematic(folder, man)
    except (OSError, KeyError, ValueError, TypeError):
        sketch = None
    layers = man.get("layers") or {}
    e = dict(title=man.get("title") or name or folder.name, scenario=man.get("scenario"), family=fam, name=name,
             sim=man.get("sim"), realism=man.get("realism"), n=man.get("n"), frames=man.get("frames"),
             duration_s=man.get("duration_s"), wall_s=wall, rate_hz=man.get("rate_hz"), format=man.get("format"),
             size_bytes=sum(s[1] for s in key[:2] if s), mtime=key[0][0] / 1e9 if key[0] else None,
             layers=[dict(name=k, label=v.get("label", k), note=v.get("note", "")) for k, v in layers.items()],
             skipped=man.get("layers_skipped") or {}, seed=(man.get("fields") or {}).get("seed"),
             passed=passed, failed=failed[:6], schematic=sketch, group=group, layout=layout, variant=variant,
             card=card, blurb=note)
    with _lock:
        _cache[folder] = (key, e)
    return e


def index(roots):
    """Every run under the roots -> (entries [{id, folder, url, ...entry}], {id: folder})."""
    multi, entries, where = len(roots) > 1, [], {}
    for i, root in enumerate(roots):
        for folder in find_runs(root):
            e = entry(folder)
            if e is None:
                continue
            rid = run_id(i, folder.relative_to(root).as_posix(), multi)
            where[rid] = folder
            note = e["blurb"] if e["blurb"] is not None else blurb(e["layout"])
            # a library layout whose scenario file was deleted (e.g. hover/hex): still served by id, not drawn as a card
            retired = e["group"] in RETIRABLE and not note
            e = dict(e, blurb=note or e["title"], retired=retired)
            entries.append(dict(id=rid, folder=str(folder), url=f"g/{rid}/", **e))
    return entries, where
