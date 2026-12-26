"""Where a run's results go, and whether a saved result still holds.

A result answers a question: this scenario, on this engine, with these settings. It gets one folder, named
by the question (`folder_for`), and a new answer replaces the old one.

Each run's summary.json carries its provenance (`stamp`): the settings it flew with, a hash of every source
file it depended on, the package versions, and the version and commit. A saved run is

    current   if the same question asked now would run the same code with the same settings
    stale     if a setting, a source file it uses or a package has changed (`status` says which)
    unknown   if it carries no provenance

Hashes cover the parsed code, so comments, docstrings and formatting do not count. `code_files` lists the
files a run depends on; tests/test_results.py checks that list against the code that really runs.
"""
import ast
import functools
import hashlib
import json
import os
import re
import shlex
import subprocess
from datetime import datetime, timezone
from importlib.metadata import version
from pathlib import Path

from modular_uav import sims
from modular_uav.config.fields import BY_NAME, FIELDS

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parent
RESULTS = "results"

# Settings that change what is saved or shown, never the flight.
COSMETIC = {"scenario", "experiment", "cluster", "cluster_wait", "cluster_collect", "cluster_options", "output_folder", "summary_json", "simulate_dir", "gui", "plume", "plume_rate", "plume_levels",
            "print_every", "record", "plot", "live_plot", "live_plot_rate", "save_log", "log_rate", "layers",
            "smoke_rate", "smoke_life", "smoke_max", "smoke_flow", "arrow_length", "aero_arrow_length", "batch_record", "batch_device"}
FLIGHT_FIELDS = [f.name for f in FIELDS if f.name not in COSMETIC and not f.extra.get("evidence")
                 and not f.name.startswith(("replay_", "results_", "ros2_"))]
NAMED = {"task", "cage", "layout", "sim", "realism", "failure", "circle", "seed", "batch_flights"}   # already in the folder's name


# ------------------------------------------------------------------ settings
def plain(v):
    """A setting as JSON keeps it, with 1 and 1.0 the same."""
    if isinstance(v, bool) or v is None or isinstance(v, str):
        return v
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    return str(v)


def settings(cfg):
    """{field: value} of everything that affects the flight. A world lists the contents of its scenario files."""
    out = {name: plain(getattr(cfg, name)) for name in FLIGHT_FIELDS}
    if cfg.include:
        out["include"] = [f"{f}:{hashlib.sha256(Path(f).read_bytes()).hexdigest()[:12]}" if Path(f).is_file() else f
                          for f in cfg.include]
    return out


def settings_key(cfg):
    return hashlib.sha256(json.dumps(settings(cfg), sort_keys=True).encode()).hexdigest()


def changed_settings(before, now):
    """["name: old -> new"] of two configs, or of the settings that a summary keeps. A setting that one of them does not know
    counts as its default."""
    old, new = ({**{f: plain(BY_NAME[f].default) for f in FLIGHT_FIELDS}, **(s if isinstance(s, dict) else settings(s))} for s in (before, now))
    return [f"{k}: {old[k]} -> {new[k]}" for k in new if k in old and old[k] != new[k]]


def overrides(cfg):
    """{field: value} given on the command line, for asking the same question again."""
    source = getattr(cfg, "_source", {})
    out = {n: getattr(cfg, n) for n in FLIGHT_FIELDS if source.get(n) == "cli"}
    return {**out, "sim": cfg.sim}                        # with several engines, each has a copy of its own


def say(v):
    """A setting as it is written on the command line and on the pages: a saved 8.0 is 8."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if v is None:
        return "null"
    return str(int(v)) if isinstance(v, float) and v.is_integer() else str(v)


def flags(values):
    """{field: value} -> command-line words."""
    from modular_uav.config.loader import written
    out = []
    for name, v in values.items():
        if isinstance(v, (list, tuple)):
            words = ["[]"] if name in ("fail_modules", "waypoints") and not v else \
                [",".join(map(say, p)) for p in written(name, v)] if name == "waypoints" else [say(x) for x in v]
        else:
            words = [say(v)]
        out += [f"--{name}", *words]
    return out


def _files(made):
    """The scenario file and the experiment of a saved run, as command-line words."""
    return [x for name in ("scenario", "experiment") if made.get(name) for x in (f"--{name}", made[name])]


def command(made):
    """The command that asks a saved run's question again, from its provenance."""
    return shlex.join(["python", "simulate.py", *_files(made), *flags(made["overrides"])])


# ------------------------------------------------------------------ folders
def folder_for(cfg):
    """The folder of this question, e.g. results/runs/box-3x3/mujoco-full-failure, or mujoco-full-without-air for an experiment. Settings given on the command
    line that the name does not show follow in words, mujoco-full-size-8; when they get too long, as a short hash."""
    if cfg.task == "results":
        return Path(RESULTS)
    if cfg.task == "drone":
        return Path(RESULTS) / "drones" / Path(cfg.drone).stem
    if cfg.task not in ("dock", "hover", "batch"):
        return Path(RESULTS) / f"{cfg.task}-{cfg.realism}"
    if cfg.scenario:
        name = Path(cfg.scenario).with_suffix("").as_posix().split("scenarios/", 1)[-1].strip("/").replace("/", "-")
    else:
        name = f"{cfg.cage}-{cfg.layout}" if cfg.task == "dock" else f"hover-{cfg.cage}"
    words = ["+".join(sims.named(cfg)), cfg.realism]
    missions = {"circle": cfg.circle, "path": cfg.waypoints, "failure": cfg.failure}
    words += [Path(cfg.experiment).stem] if cfg.experiment else [w for w, on in missions.items() if on]
    if cfg.seed != 0:
        words.append("random" if cfg.seed is None else f"seed{cfg.seed}")
    if cfg.task == "batch":
        words.append(f"{cfg.batch_flights}-flights")
    asked = {k: v for k, v in overrides(cfg).items() if k not in NAMED or cfg.experiment and k in missions}
    if asked:
        said = "-".join(w for k, v in asked.items() for w in (k, *map(say, v if isinstance(v, (list, tuple)) else [v])))
        short = re.sub(r"[^\w.+-]+", "-", said)
        words.append(short if len(short) <= 48 and short == said else settings_key(cfg)[:6])
    return Path(RESULTS) / "runs" / name / "-".join(words)


def prepare(cfg):
    """Before a task starts: pick its folder when none was given, and have every saved flight write a summary."""
    from modular_uav.config.resolve import recorded_layers
    flight = cfg.task in ("dock", "hover")
    if cfg.output_folder is None:
        cfg.output_folder = str(folder_for(cfg))
    saves = flight and (recorded_layers(cfg) or cfg.save_log or cfg.record)
    if saves and cfg.summary_json is None:
        cfg.summary_json = str(Path(cfg.output_folder) / "summary.json")
    if flight and cfg.summary_json:
        folder = Path(cfg.output_folder)
        for old in (*folder.glob("save-flight-*.npy"), *folder.glob("replay.*"), *folder.glob("stdout.log")):
            if not _writes_to(old):
                old.unlink()                              # the answer that this run replaces


def _writes_to(path):
    """Whether this process says what it does into that file: the studies and the pages open stdout.log, then start the run."""
    try:
        return os.path.samestat(os.fstat(1), path.stat())
    except (OSError, ValueError):                         # no standard output
        return False


# ------------------------------------------------------------------ code
def code_files(cfg):
    """Source files (relative to the package) that a flight with these settings depends on. The physics is one program that
    every flight runs through, whatever is switched on, so it counts as a whole."""
    out = {"sims/base.py", f"sims/{cfg.sim}_sim.py", "utils/rng.py", *(x for f in ("models", "batch", "physics", "physics/air", "physics/structure", "sensing")
                                                                      for x in _folder(f))}
    if cfg.sim == "isaac":
        out.add("sims/isaac_server.py")
    out |= {"control/geometric.py"} | (_folder("dock") if cfg.task in ("dock", "batch") else {"tasks/hover.py", "dock/mission.py"})
    if cfg.task == "hover" and cfg.hover_controller == "stock":
        out.add("control/stock_pid.py")
    if cfg.aero == "navier_stokes":
        out |= _folder("physics/cfd")
    return sorted(out)


def _folder(name):
    return {p.relative_to(PACKAGE).as_posix() for p in (PACKAGE / name).iterdir()
            if p.suffix in (".py", ".cpp", ".cl") and p.name != "__init__.py"}


def file_hash(name):
    path = PACKAGE / name
    return _hash(path, path.stat().st_mtime_ns) if path.is_file() else "missing"


@functools.lru_cache(maxsize=512)
def _hash(path, _mtime):
    data = path.read_bytes()
    if path.suffix == ".py":
        tree = ast.parse(data)
        for node in ast.walk(tree):
            body = getattr(node, "body", None)
            if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef)) and body and isinstance(body[0], ast.Expr) \
                    and isinstance(body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
                body[0].value.value = ""                  # a docstring
        data = ast.dump(tree).encode()
    return hashlib.sha256(data).hexdigest()[:12]


@functools.lru_cache(maxsize=1)
def _libraries():
    return {p: version(p) for p in ("numpy", "scipy", "warp-lang")}


def packages(cfg):
    """{package: version} of what a flight depends on. An engine that is not on this computer has none."""
    return {cfg.sim: sims.version(cfg.sim), **_libraries()}


def newest():
    """What every saved status depends on besides the run itself: how many source and scenario files there are, and the newest change."""
    times = [e.stat().st_mtime_ns for top in (PACKAGE, ROOT / "scenarios") for e in top.rglob("*") if e.suffix in (".py", ".yaml", ".cpp", ".cl")]
    return len(times), max(times)


@functools.lru_cache(maxsize=None)
def commit():
    """Short commit of this checkout, with + when the package has uncommitted changes; None outside git. A cluster run
    gets it from the checkout that sent it (UAV_COMMIT), because only the files are copied there."""
    def git(*args):
        return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
    if "UAV_COMMIT" in os.environ:
        return os.environ["UAV_COMMIT"]
    try:
        return git("rev-parse", "--short", "HEAD") + ("+" if git("status", "--porcelain", "--", "modular_uav") else "")
    except (OSError, subprocess.CalledProcessError):
        return None


# ------------------------------------------------------------------ provenance
def stamp(cfg):
    """The provenance block of summary.json."""
    from modular_uav import __version__
    from modular_uav.config.resolve import recorded_layers
    return dict(version=__version__, commit=commit(), finished=datetime.now(timezone.utc).isoformat(timespec="seconds"),
                scenario=cfg.scenario, experiment=cfg.experiment, overrides={k: plain(v) for k, v in overrides(cfg).items()},
                layers=list(recorded_layers(cfg)), settings=settings(cfg),
                code={f: file_hash(f) for f in code_files(cfg)}, packages=packages(cfg))


def summary_path(folder):
    """The summary of a run folder. With several engines <run>/summary.<engine>.json stand beside the engine folders."""
    folder = Path(folder)
    beside = folder.parent / f"summary.{folder.name}.json"
    return beside if beside.is_file() and not (folder / "summary.json").is_file() else folder / "summary.json"


def read_summary(folder):
    try:
        return json.loads(summary_path(folder).read_text())
    except (OSError, ValueError):
        return None


def status(folder, cfg=None):
    """(state, reasons) of a saved run. cfg: the question asked now; None = ask the run's own question again, with
    its scenario file and command line as they are today."""
    made = (read_summary(folder) or {}).get("provenance")
    if not made:
        return "unknown", ["no record of what produced it"]
    if cfg is None:
        cfg = _asked_again(made)
        if cfg is None:
            return "stale", ["its scenario or settings no longer load"]
    if cfg.seed is None:
        return "stale", ["random seed: every run differs"]
    reasons = changed_settings(made["settings"], cfg)
    code = {f: file_hash(f) for f in code_files(cfg)}
    reasons += [f"{f} changed" for f in sorted(code.keys() | made["code"].keys()) if code.get(f) != made["code"].get(f)]
    pk = {p: v for p, v in packages(cfg).items() if v}     # an engine that is not here cannot have changed here
    reasons += [f"{p} {made['packages'].get(p)} -> {pk[p]}" for p in pk if pk[p] != made["packages"].get(p)]
    return ("stale" if reasons else "current"), reasons


def _asked_again(made):
    from modular_uav.config.loader import load
    try:
        return load([*_files(made), *flags(made["overrides"])])
    except SystemExit:
        return None
