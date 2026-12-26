"""JSON API of the replay server for the Fly page (simulate.html; tasks/replay.py routes /api/* here).

  GET  /api/fields               {"fields": [...], "ui": catalog}                         config/ui.py
  GET  /api/references           {"topics": [...]}: the cited works and the settings that use them     config/references.py
  GET  /api/scenarios            {"scenarios": [{"path", "folder", "name", "about", what, n, outline, values}]}     the library, scenarios/**
  GET  /api/experiments          {"experiments": the menu, "fixed": [settings that no experiment may set]}     config/experiments.py
  GET  /api/scenario?path=...&size=3...    {"yaml": text}  (only files under scenarios/), with the settings that the address adds
  GET  /api/start                {"gallery", "version", "drone", "plan", "match"}: the run that the page begins with, so that it can be drawn at once
  GET  /api/run-scenario?id=<run id>   {"yaml"}: the scenario that produced a run, with what it takes to repeat it: name, command, checks, whether it still holds (`repeat`)
  GET  /api/drones               {"drones": [{key, name, about, own, mass_kg, reach_m, arm, prop, group}]}, shipped first     viz/hangar.py
  GET  /api/drone?name=KEY       what is known about a drone, with the source of every number (config/describe.py, report), and `test`, its last one
  GET  /api/parts                the parts to build a drone from (config/parts.py); every frame with a set that makes a good drone
  POST /api/drone/check  {"yaml"} | {"choice"} | {"from"?, "values", "bench"?}, "name"?   {"ok", "report", "yaml", "bench"} | {"ok": false, "error"}
  POST /api/drone/save   the same with "name", "force"?   {"key", "report"}: my_drones/<name>.yaml. 409 when the name is taken
  POST /api/drone/test   {"name": KEY}    {"job"}: task: drone. A job of `kind` "drone" has `step` [flight, of] and, when it is over, `test`: its drone.json
  POST /api/parse    {"yaml"}             {"ok", "values", "config", "comment", "drone": as /api/drone} | {"ok": false, "error"}
  POST /api/yaml     {"values", "comment"} {"yaml", "errors"}                            config/scenario_text.py
  POST /api/preview  {"yaml"}             {"ok", "missions", "keyframes", "summary"} | {"ok": false, "error"}
  POST /api/match    {"yaml", "times"?, "vary"?}   {"match": {id, title, passed, end, mtime} | null, "error"}  viz/match.py. error: why it cannot fly that often
  POST /api/run      {"yaml", "name"?, "force"?, "times"?, "vary"?, "batch"?}  {"job"} | {"existing": match}   viz/jobs.py; an identical finished
                                          run is returned instead of started, unless "force": true. times: fly it that often (task: batch);
                                          the job is of `kind` "many" and has `flown`, `count` and in the end `end`. vary: what differs
                                          then besides chance, {"name", "values", "chance"} (config/vary.py)
                                          batch: the id of the many flights of which this is one, flown again to record everything
  POST /api/experiment/save  {"name", "title", "about", "values", "force"?}  {"key"}: my_experiments/<name>.yaml. 409 when the name is taken
  POST /api/own/delete   {"kind": "drone" or "experiment", "name"}   {"trashed": path}: moves one of the user's own into .trash/ beside it
  GET  /api/jobs                          {"jobs": [...]}, newest first
  POST /api/jobs/<id>/cancel              {"job"}
  POST /api/runs/delete {"id"}              {"trashed": path}: moves a gallery run into <its root>/.trash/ (hidden from
                                          the gallery, restorable by moving it back); never a root, never a running job

Every POST needs Content-Type: application/json, and an Origin header, when present, must be this server
(http://127.0.0.1:<port> or http://localhost:<port>): a web page elsewhere cannot make the local server run a
scenario. Output paths never come from the client: a run goes into a new folder under simulate_dir, or
inside the folder of its batch.
"""
import functools
import json
import shutil
import threading
import time
import urllib.parse
from pathlib import Path

from modular_uav import __version__, sims
from modular_uav.config import drones, experiments, references, scenario_text, ui
from modular_uav.config.fields import BY_NAME, ConfigError
from modular_uav.utils import results
from modular_uav.viz import chosen, gallery, hangar, many, preview
from modular_uav.viz.jobs import ROOT, Jobs, slug, stored_name
from modular_uav.viz.match import Matcher

SCENARIOS = ROOT / "scenarios"
MAX_BODY = 4 << 20
FLIGHTS = ("dock", "hover")
MOST_TIMES, MOST_DRAWN = 1000, 256         # flights at once, and how many of them are recorded


class ApiError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def often(text, data):
    """The scenario, or when data["times"] asks for it the same one flown that many times over (task: batch), with data["vary"] as the setting
    that changes from flight to flight."""
    times = data.get("times") or 1
    if not isinstance(times, int) or not 1 <= times <= MOST_TIMES:
        raise ApiError(400, f"times is a number of flights from 1 to {MOST_TIMES}")
    if times == 1:
        return text
    more = dict(task="batch", sim="mujoco", batch_flights=times, batch_record=max(min(times, MOST_DRAWN), 4))
    if changes := data.get("vary"):
        if not isinstance(changes, dict) or not isinstance(changes.get("name"), str) or not isinstance(changes.get("values"), list):
            raise ApiError(400, "vary needs the name of a setting and a list of values")
        more |= dict(batch_vary=changes["name"], batch_values=[results.say(v) for v in changes["values"]], batch_chance=bool(changes.get("chance")))
    return "\n".join([text.rstrip(), *(f"{k}: {json.dumps(v)}" for k, v in more.items())]) + "\n"


def library():
    out = []
    for p in sorted(SCENARIOS.rglob("*.yaml")):
        rel = p.relative_to(SCENARIOS)
        first = next((ln for ln in p.read_text().splitlines() if ln.startswith("#")), "")
        out.append(dict(path=f"scenarios/{rel.as_posix()}", folder="" if rel.parent == Path(".") else rel.parent.as_posix(),
                        name=p.stem, about=first.lstrip("#").strip()))
    return out


@functools.lru_cache(maxsize=1)
def _board(stamps):
    """{path: {what, n, outline, values}} of the structures of the library, built once per state of its files."""
    from modular_uav.config.loader import load, read_yaml
    from modular_uav.dock.mission import Mission
    out = {}
    for path, _ in stamps:
        try:
            cfg = load(["--scenario", path])
            m = Mission(cfg)
        except (SystemExit, Exception):                                  # noqa: B014 (a broken file is left off the board)
            continue
        other = "" if cfg.drone == BY_NAME["drone"].default else f"{cfg.drone.removeprefix('crazyflie').replace('_', ' ').replace('-', ' ').strip()} drones"
        out[path] = dict(what=gallery.what_flew(vars(cfg), m.N), n=m.N, other=other, outline=[c.round(3).tolist() for c in preview.outline(m)], values=read_yaml(path))
    return out


_drawing = threading.Lock()


def board():
    """The library with a drawing of every structure, for the Fly page."""
    items = library()
    shapes = [x["path"] for x in items if x["folder"] in gallery.CAGES and x["name"] != "master"]
    with _drawing:                                                       # who comes while the first one draws them waits for the result
        drawn = _board(tuple((p, (ROOT / p).stat().st_mtime_ns) for p in shapes))
    return [{**x, **drawn.get(x["path"], {})} for x in items]


def library_file(path):
    """A scenario file under scenarios/, by its path relative to the codebase root; no escapes."""
    if not path or not path.startswith("scenarios/") or not path.endswith(".yaml") or "\\" in path or "\0" in path:
        raise ApiError(400, "path must be a scenarios/....yaml file")
    full = (ROOT / path).resolve()
    if SCENARIOS.resolve() not in full.parents or not full.is_file():
        raise ApiError(404, f"no scenario {path}")
    return full


def repeat(rid, folder):
    """What the pages say about a run besides its flight: {label, passed, checks, file, command, needs_file, state,
    reasons, made, settings}. The command names the library scenario when it still asks the same question; else it runs the
    settings file (`needs_file`), which the page offers as a download under the name `file`."""
    e = gallery.entry(folder)
    summary = results.read_summary(folder) or {}
    made = summary.get("provenance")
    state, reasons = results.status(folder)
    file = f"{slug(rid.removeprefix('runs/').removeprefix(chosen.PREFIX)) if not rid.isdigit() else slug(folder.name)}.yaml"
    moved = any(r.split(":")[0] in results.FLIGHT_FIELDS for r in reasons)      # the library file has changed since
    library = bool(made) and str(made["scenario"] or "scenarios/").startswith("scenarios/") and not moved
    return dict(label=(stored_name(folder) or gallery.label(e)) if e else folder.name, end=e["end"] if e else "", why=e and e["why"], what=e and e["what"], did=e and e["did"], notes=e and e["notes"], variant=e and e["variant"], n=e and e["n"], passed=gallery.verdict(summary or None),
                checks=summary.get("checks") or {}, file=file, needs_file=not library, state=state, reasons=reasons,
                command=results.command(made) if library else f"python simulate.py --scenario {file}",
                made=made and {k: made.get(k) for k in ("version", "commit", "finished")},
                settings=made and made.get("settings") and {**made["settings"], "drone": drones.title(made["settings"].get("drone") or drones.DEFAULT)}, facts=facts((made or {}).get("settings"), e))


def facts(settings, e):
    """What flew, for the panel beside a flight: [[group, [[name, value]]]]. Empty for a run that kept no settings."""
    if not settings or not e:
        return []
    s = settings.get
    word = lambda v: results.say(v).replace("_", " ")                                                # noqa: E731
    mission = [["After docking", {"circle": f"{word(s('laps'))} laps of {word(s('radius'))} m", "fail": "a failure", "path": f"a path through {len(s('waypoints') or []) // 3} points"}.get(e["variant"], "hover and land")]]
    if e["variant"] == "fail":
        failing = s("fail_modules")
        mission += [["Failing modules", ", ".join(map(word, failing)) if isinstance(failing, list) else word(failing)],
                    ["Thrust they keep", f"{100 * s('outage'):.0f}% for {word(s('outage_t'))} s"]]
    physics = [["Air", {"analytic": "jets and drag", "none": "off", "upstream": "published model"}.get(s("aero"), word(s("aero")))],
               ["Cages", {"elastic": "bend", "compliant": "rigid, on springs", "rigid": "rigid"}.get(s("structure"), word(s("structure")))],
               ["Motors", {"crazyflie": "with lag", "ideal": "ideal"}.get(s("actuators"), word(s("actuators")))],
               ["Position from", {"mocap": "motion capture", "none": "nothing"}.get(s("positioning"), word(s("positioning"))) if s("sensing") == "onboard" else "the true state"],
               ["Wind", {"off": "none", "mean": "steady", "ou": "random drafts (Ornstein\u2060–\u2060Uhlenbeck)", "dryden": "outdoor gusts (Dryden)"}.get(s("wind"), word(s("wind")))]]
    return [["Structure", [["Shape", e["what"]], ["Modules", str(e["n"])], ["Drone", drones.title(s("drone"))]]], ["Mission", mission],
            ["Physics", [["Realism", gallery.PHYSICS.get(e["realism"], e["realism"])], *(physics if e["realism"] != "ideal" else [])]],
            ["Run", [["Physics engine", {"mujoco": "MuJoCo", "pybullet": "PyBullet", "isaac": "Isaac Sim"}.get(e["sim"], e["sim"])], ["Controller", word(s("controller"))], ["Seed", word(s("seed"))]]]]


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
        self.matcher = Matcher(runs)              # runs() -> the listed runs (gallery entries), see viz/match.py
        self.run_folder = run_folder                       # gallery id -> run folder (the lookup /g/<id>/ uses)
        self.roots = roots or (lambda: [])                 # the folders searched for runs (trash goes under one)
        threading.Thread(target=board, daemon=True).start()          # takes a second, once: done before the first page asks

    # ------------------------------------------------------------------ GET
    def get(self, path, query):
        q = urllib.parse.parse_qs(query)
        if path == "/api/fields":
            return ui.fields_payload()
        if path == "/api/references":
            return references.catalog()
        if path == "/api/scenarios":
            return dict(scenarios=board())
        if path == "/api/start":
            return dict(gallery=bool(self.roots()), version=__version__, drone=self.drone(BY_NAME["drone"].default), plan=self.plan(""), match=self.match(""))
        if path == "/api/experiments":
            return dict(experiments=experiments.catalog(), fixed=sorted(experiments.FIXED))
        if path == "/api/drones":
            return dict(drones=hangar.listed())
        if path == "/api/drone":
            return self.drone((q.get("name") or [""])[0])
        if path == "/api/parts":
            return hangar.library()
        if path == "/api/scenario":
            text, more = library_file((q.get("path") or [""])[0]).read_text(), {k: v[0] for k, v in q.items() if k in BY_NAME}
            said = scenario_text.parse(text) if more else {}
            return dict(yaml=scenario_text.write({**said["values"], **more}, said["comment"])["yaml"] if more else text)
        if path == "/api/run-scenario":
            return self.run_scenario((q.get("id") or [""])[0])
        if path == "/api/jobs":
            return dict(jobs=self.jobs.list())
        raise ApiError(404, f"no API route GET {path}")

    def drone(self, name):
        if name not in hangar.keys():
            raise ApiError(404, f"no drone {name}")
        try:
            return self.sheet(name)
        except ConfigError as e:
            raise ApiError(422, str(e)) from None

    def sheet(self, name):
        """What is known about a drone, and its last test."""
        return {**hangar.known(name), "test": hangar.tested(name, self.jobs.root_dir, Path(results.RESULTS) / "drones")}

    def test_drone(self, name):
        if name not in hangar.keys():
            raise ApiError(404, f"no drone {name}")
        if "drone" not in BY_NAME["task"].choices:
            raise ApiError(400, "this version has no test of a drone")
        return self.jobs.start(f"task: drone\ndrone: {name}\n", f"test {name}", kind="drone")

    def run_scenario(self, rid):
        if not rid or "\0" in rid or len(rid) > 400:
            raise ApiError(400, "id must be a gallery run id")
        folder = self.run_folder(rid) if self.run_folder else None
        if not folder:
            raise ApiError(404, f"no run {rid}")
        try:
            text = (Path(folder) / "scenario.yaml").read_text()
        except OSError:
            raise ApiError(404, f"the run {rid} has no scenario.yaml") from None
        return {"yaml": text, **repeat(rid, Path(folder)), "deletable": bool(self.roots()) and Path(folder).parent != chosen.FOLDER}

    @staticmethod
    def plan(text):
        out = preview.preview(text)
        if not out.get("ok"):
            return out
        return {**out, "what": gallery.what_flew(scenario_text.parse(text).get("values") or {}, out["summary"]["modules"])}

    def match(self, text):
        found = self.matcher.find(text)
        folder = found and self.run_folder and self.run_folder(found["id"])
        e = folder and (many.entry(folder) or gallery.entry(folder))
        return found and {**found, "end": e["end"] if e else ""}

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
            out = scenario_text.parse(text)
            return {**out, "drone": self.sheet(out["config"]["drone"])} if out["ok"] else out
        if path == "/api/yaml":
            values = data.get("values") or {}
            if not isinstance(values, dict):
                raise ApiError(400, "values must be an object")
            return scenario_text.write(values, str(data.get("comment") or ""))
        if path == "/api/preview":
            return self.plan(text)
        if path == "/api/match":
            asked = often(text, data)
            return dict(match=self.match(asked), error=scenario_text.load_text(asked)[2] if asked != text else None)
        if path == "/api/run":
            if not data.get("force") and (existing := self.matcher.find(often(text, data))):
                return dict(existing=existing)
            batch = self.folder(data["batch"]) if data.get("batch") else None
            inside = batch if batch and batch.parent != chosen.FOLDER else None                         # nothing is added to what comes with the simulator
            return dict(job=self.run(text, data.get("name"), inside, often(text, data)))
        if path == "/api/drone/check":
            return hangar.check(data)
        if path == "/api/drone/save":
            try:
                return hangar.save(data)
            except hangar.Taken as e:
                raise ApiError(409, str(e)) from None
            except ConfigError as e:
                raise ApiError(422, str(e)) from None
        if path == "/api/drone/test":
            return dict(job=self.test_drone(data.get("name")))
        if path == "/api/experiment/save":
            return self.save_experiment(data)
        if path == "/api/own/delete":
            return dict(trashed=self.trash_own(data.get("kind"), data.get("name")))
        if path == "/api/runs/delete":
            return dict(trashed=self.trash(self.folder(data.get("id"))))
        parts = path.strip("/").split("/")
        if len(parts) == 4 and parts[:2] == ["api", "jobs"] and parts[3] == "cancel":
            job = self.jobs.cancel(parts[2])
            if job is None:
                raise ApiError(404, f"no job {parts[2]}")
            return dict(job=job)
        raise ApiError(404, f"no API route POST {path}")

    @staticmethod
    def save_experiment(data):
        name, values = str(data.get("name") or ""), data.get("values") or {}
        if not isinstance(values, dict):
            raise ApiError(400, "values must be an object")
        if slug(name, "") in experiments.names() or not data.get("force") and slug(name, "") in experiments.own():
            raise ApiError(409, f"There is already an experiment called {slug(name)}")
        try:
            return dict(key=experiments.write(name, str(data.get("title") or ""), str(data.get("about") or ""), values, bool(data.get("force"))).stem)
        except ConfigError as e:
            raise ApiError(422, str(e)[:1].upper() + str(e)[1:]) from None

    def folder(self, rid):
        found = self.run_folder(rid) if isinstance(rid, str) and rid and self.run_folder else None
        if found is None:
            raise ApiError(404, f"no run {rid}")
        return Path(found)

    @staticmethod
    def trash_own(kind, name):
        """Move a drone or an experiment of the user into <its folder>/.trash/<time>-<name>.yaml."""
        owner = dict(drone=drones, experiment=experiments).get(kind)
        if owner is None or name not in owner.own():
            raise ApiError(404, f"no {kind} of your own called {name}")
        dest = owner.OWN / ".trash" / f"{time.strftime('%Y%m%d-%H%M%S')}-{name}.yaml"
        dest.parent.mkdir(exist_ok=True)
        shutil.move(str(owner.OWN / f"{name}.yaml"), str(dest))
        return str(dest)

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

    def run(self, text, name, batch=None, asked=None):
        """Fly a scenario. batch: the folder of many flights of which this is one; it is kept in there. asked: what `often` made of it; the
        plan is that of a single flight."""
        often = asked is not None and asked != text
        cfg, _, err = scenario_text.load_text(asked if often else text)
        if err:
            raise ApiError(400, err)
        if cfg.task not in FLIGHTS and not often:
            raise ApiError(400, f"Simulate runs task: dock and task: hover; task: {cfg.task} is a study, "
                                "run it with simulate.py")
        plan = preview.preview(text)
        if not plan.get("ok"):
            raise ApiError(400, plan.get("error", "the scenario does not build"))
        name = run_name(name, scenario_text.comment_of(text), cfg)
        return self.jobs.start(asked if often else text, name, plan["summary"]["planned_s"], passes=len(sims.named(cfg)), inside=batch, kind="many" if often else "flight")


def locator(served):
    """folder -> gallery run id of the (first) run recorded in it, when the server is a gallery."""
    def locate(folder):
        if not served.gallery:
            return None
        folder = Path(folder).resolve()
        hits = sorted(rid for rid, f in served.folders().items() if Path(f).resolve() == folder or folder in Path(f).resolve().parents)
        return hits[0] if hits else None
    return locate
