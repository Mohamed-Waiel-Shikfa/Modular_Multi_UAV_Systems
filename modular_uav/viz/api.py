"""JSON API of the replay server for the Simulate page (simulate.html; tasks/replay.py routes /api/* here).

  GET  /api/fields               {"fields": [...], "ui": catalog}                         config/ui.py
  GET  /api/scenarios            {"scenarios": [{"path", "folder", "name", "about"}]}     the library, scenarios/**
  GET  /api/scenario?path=...    {"yaml": text}  (only files under scenarios/)
  GET  /api/run-scenario?id=<run id>   {"yaml", "exact", "source"}: the scenario that produced a gallery run
  POST /api/parse    {"yaml"}             {"ok", "values", "config", "comment"} | {"ok": false, "error"}
  POST /api/yaml     {"values", "comment"} {"yaml", "errors"}                            config/scenario_text.py
  POST /api/preview  {"yaml"}             {"ok", "missions", "keyframes", "summary"} | {"ok": false, "error"}
  POST /api/match    {"yaml"}             {"match": {id, title, passed, mtime, exact} | null}  viz/match.py
  POST /api/run      {"yaml", "name"?, "force"?}  {"job"} | {"existing": match}   viz/jobs.py; an identical finished
                                          run is returned instead of started, unless "force": true
  GET  /api/jobs                          {"jobs": [...]}, newest first
  POST /api/jobs/<id>/cancel              {"job"}
  POST /api/runs/delete {"id"}              {"trashed": path}: moves a gallery run into <its root>/.trash/ (hidden from
                                          the gallery, restorable by moving it back); never a root, never a running job

Every POST needs Content-Type: application/json, and an Origin header, when present, must be this server
(http://127.0.0.1:<port> or http://localhost:<port>): a web page elsewhere cannot make the local server run a
scenario. Output paths never come from the client: a run goes into a new folder under simulate_dir.
"""
import json
import shutil
import time
import urllib.parse
from pathlib import Path

from modular_uav.config import scenario_text, ui
from modular_uav.config.fields import BY_NAME
from modular_uav.config.loader import legacy_scenario
from modular_uav.viz import preview
from modular_uav.viz.export import NOT_SCENARIO
from modular_uav.viz.jobs import ROOT, Jobs
from modular_uav.viz.match import Matcher

SCENARIOS = ROOT / "scenarios"
MAX_BODY = 4 << 20
FLIGHTS = ("dock", "hover")


class ApiError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def library():
    out = []
    for p in sorted(SCENARIOS.rglob("*.yaml")):
        rel = p.relative_to(SCENARIOS)
        first = next((ln for ln in p.read_text().splitlines() if ln.startswith("#")), "")
        out.append(dict(path=f"scenarios/{rel.as_posix()}", folder="" if rel.parent == Path(".") else rel.parent.as_posix(),
                        name=p.stem, about=first.lstrip("#").strip()))
    return out


def library_file(path):
    """A scenario file under scenarios/, by its path relative to the codebase root; no escapes."""
    if not path or not path.startswith("scenarios/") or not path.endswith(".yaml") or "\\" in path or "\0" in path:
        raise ApiError(400, "path must be a scenarios/....yaml file")
    full = (ROOT / path).resolve()
    if SCENARIOS.resolve() not in full.parents or not full.is_file():
        raise ApiError(404, f"no scenario {path}")
    return full




def rebuild(folder):
    """The scenario of an older run (replay.json only): the library file it names, plus the recorded fields that
    differ from what that file resolves to. Only some field groups were recorded (viz/export.py KEY_GROUPS)."""
    try:
        man = json.loads((folder / "replay.json").read_text())
    except (OSError, ValueError):
        raise ApiError(404, "the run has no readable replay.json") from None
    name = man.get("scenario")
    base_text, source = "", "the recorded fields only (the run names no scenario file)"
    if isinstance(name, str):
        try:
            base_text, source = library_file(name).read_text(), name
        except ApiError:
            old = legacy_scenario(ROOT / name) if name.startswith("scenarios/") and ".." not in name else None
            if old:                                        # an old variant path: its layout file plus the variant flag
                base_text = Path(old[0]).read_text() + "".join(f"\n{k}: {str(v).lower()}" for k, v in old[1].items())
                source = f"{Path(old[0]).relative_to(ROOT).as_posix()} ({name} before the variants were merged)"
            else:
                source = f"the recorded fields only ({name} no longer exists)"
    cfg, _, err = scenario_text.load_text(base_text)
    if err:
        raise ApiError(500, f"{source}: {err}")
    # start from what the file sets, not its resolved config: automatic settings (null, auto) must stay automatic
    given = getattr(cfg, "_source", {})
    values = {n: getattr(cfg, n) if given.get(n, "default") != "default" else f.default for n, f in BY_NAME.items()}
    for n, v in (man.get("fields") or {}).items():
        auto = BY_NAME[n].default in (None, "auto") if n in BY_NAME else False   # resolved at run time: keep automatic
        study = n.startswith(("benchmark_", "ablation_", "gate_", "scale_", "scorecard_", "report_", "physics_benchmark_"))
        if n in BY_NAME and not auto and not study and n not in NOT_SCENARIO and not n.startswith("replay_") \
                and not scenario_text.same(v, getattr(cfg, n)):
            values[n] = v
    first = base_text.lstrip().splitlines()[0] if base_text.lstrip().startswith("#") else ""
    comment = first.lstrip("# ").strip() or f"Rebuilt from {source}; only some field groups were recorded, so this is approximate."
    return dict(yaml=scenario_text.write(values, comment)["yaml"], exact=False, source=source)


def run_name(name, comment, cfg):
    if name and str(name).strip():
        return str(name).strip()[:80]
    first = (comment or "").splitlines()[0] if comment else ""
    head = first.split(":", 1)[0].strip()
    if head and len(head) <= 48 and " " not in head:
        return head                                        # "box/3x3: ..." -> box/3x3
    if cfg.task == "hover":
        return f"hover-{cfg.cage}"
    return "world" if cfg.include else f"{cfg.cage}-{cfg.tiling if cfg.cage == 'tiling' else cfg.layout}"


class Api:
    def __init__(self, simulate_dir, locate=None, run_folder=None, runs=None, roots=None):
        self.jobs = Jobs(simulate_dir, locate)
        self.matcher = Matcher(runs, rebuild)              # runs() -> the listed runs (gallery entries), see viz/match.py
        self.run_folder = run_folder                       # gallery id -> run folder (the lookup /g/<id>/ uses)
        self.roots = roots or (lambda: [])                 # the folders searched for runs (trash goes under one)

    # ------------------------------------------------------------------ GET
    def get(self, path, query):
        q = urllib.parse.parse_qs(query)
        if path == "/api/fields":
            return ui.fields_payload()
        if path == "/api/scenarios":
            return dict(scenarios=library())
        if path == "/api/scenario":
            return dict(yaml=library_file((q.get("path") or [""])[0]).read_text())
        if path == "/api/run-scenario":
            return self.run_scenario((q.get("id") or [""])[0])
        if path == "/api/jobs":
            return dict(jobs=self.jobs.list())
        raise ApiError(404, f"no API route GET {path}")

    def run_scenario(self, rid):
        if not rid or "\0" in rid or len(rid) > 400:
            raise ApiError(400, "id must be a gallery run id")
        folder = self.run_folder(rid) if self.run_folder else None
        if not folder:
            raise ApiError(404, f"no run {rid}")
        folder = Path(folder)
        exact = folder / "scenario.yaml"
        if exact.is_file():
            return dict(yaml=exact.read_text(), exact=True, source="scenario.yaml recorded with the run")
        return rebuild(folder)

    # ------------------------------------------------------------------ POST
    @staticmethod
    def check(headers, port):
        ctype = (headers.get("Content-Type") or "").split(";")[0].strip().lower()
        if ctype != "application/json":
            raise ApiError(415, "POST needs Content-Type: application/json")
        origin = headers.get("Origin")
        if origin is not None and origin not in (f"http://127.0.0.1:{port}", f"http://localhost:{port}"):
            raise ApiError(403, f"cross-origin request from {origin} refused")

    @staticmethod
    def body(raw):
        try:
            data = json.loads(raw or b"{}")
        except ValueError:
            raise ApiError(400, "body is not JSON") from None
        if not isinstance(data, dict):
            raise ApiError(400, "body must be a JSON object")
        return data

    def post(self, path, data):
        text = data.get("yaml")
        if path in ("/api/parse", "/api/preview", "/api/run", "/api/match") and not isinstance(text, str):
            raise ApiError(400, "yaml must be a string")
        if path == "/api/parse":
            return scenario_text.parse(text)
        if path == "/api/yaml":
            values = data.get("values") or {}
            if not isinstance(values, dict):
                raise ApiError(400, "values must be an object")
            return scenario_text.write(values, str(data.get("comment") or ""))
        if path == "/api/preview":
            return preview.preview(text)
        if path == "/api/match":
            return dict(match=self.matcher.find(text))
        if path == "/api/run":
            if not data.get("force") and (existing := self.matcher.find(text)):
                return dict(existing=existing)
            return dict(job=self.run(text, data.get("name")))
        if path == "/api/runs/delete":
            rid = data.get("id")
            folder = self.run_folder(rid) if isinstance(rid, str) and rid and self.run_folder else None
            if folder is None:
                raise ApiError(404, f"no run {rid}")
            return dict(trashed=self.trash(Path(folder)))
        parts = path.strip("/").split("/")
        if len(parts) == 4 and parts[:2] == ["api", "jobs"] and parts[3] == "cancel":
            job = self.jobs.cancel(parts[2])
            if job is None:
                raise ApiError(404, f"no job {parts[2]}")
            return dict(job=job)
        raise ApiError(404, f"no API route POST {path}")

    def trash(self, folder):
        """Move a run folder into <root>/.trash/<time>-<path under root> (dot folders are never listed)."""
        folder = folder.resolve()
        root = max((Path(r).resolve() for r in self.roots() if Path(r).resolve() in folder.parents),
                   key=lambda r: len(r.parts), default=None)
        if root is None:
            raise ApiError(400, "only a run inside a served folder can be deleted, not a served folder itself")
        if any(j["status"] == "running" and (Path(j["folder"]).resolve() == folder or folder in Path(j["folder"]).resolve().parents
                                             or Path(j["folder"]).resolve() in folder.parents) for j in self.jobs.list()):
            raise ApiError(409, "this run is still running: cancel it first")
        dest = root / ".trash" / f"{time.strftime('%Y%m%d-%H%M%S')}-{folder.relative_to(root).as_posix().replace('/', '__')}"
        dest.parent.mkdir(exist_ok=True)
        shutil.move(str(folder), str(dest))
        return str(dest)

    def run(self, text, name):
        cfg, _, err = scenario_text.load_text(text)
        if err:
            raise ApiError(400, err)
        if cfg.task not in FLIGHTS:
            raise ApiError(400, f"Simulate runs task: dock and task: hover; task: {cfg.task} is a study, "
                                "run it with simulate.py")
        plan = preview.preview(text)
        if not plan.get("ok"):
            raise ApiError(400, plan.get("error", "the scenario does not build"))
        name = run_name(name, scenario_text.comment_of(text), cfg)
        return self.jobs.start(text, name, plan["summary"]["planned_s"], passes=2 if cfg.sim == "both" else 1)


def locator(served):
    """folder -> gallery run id of the (first) run recorded in it, when the server is a gallery."""
    def locate(folder):
        if not served.gallery:
            return None
        folder = Path(folder).resolve()
        _, where = served.index()
        hits = sorted(rid for rid, f in where.items() if Path(f).resolve() == folder or folder in Path(f).resolve().parents)
        return hits[0] if hits else None
    return locate
