"""task: replay. Show recorded runs (every dock and hover run records one, see `layers`) in the browser, browse a
folder of many runs, or render runs to a video.

  python simulate.py --task replay --replay_dir results/a                         # one run: the viewer
  python simulate.py --task replay --replay_dir results/ideal results/full        # side by side, one clock
  python simulate.py --task replay --replay_dir results                           # a folder of runs: the gallery
  python simulate.py --task replay --replay_dir results/a --replay_video results/a/replay.mp4

When every replay_dir is a run (replay.json + replay.bin), the page opens the viewer on them. Otherwise the
replay_dirs are searched at any depth for runs and the page is the gallery (viz/gallery.py), which opens the
viewer on one run or two side by side. Static files come from viz/replay/ (index.html = viewer, gallery.html;
three.js and uPlot vendored, works offline). Served on http://127.0.0.1:replay_port/ only:
  /                  the viewer (runs mode) or the gallery (gallery mode)
  /index.html        the viewer; ?r=<id>&r=<id> picks gallery runs, layers=, plots=, t=, cam=, theme= (docs/dev/realism/realism_viz.md)
  /runs.json         the runs the viewer loads: [{"url", "folder", "id"}]; in gallery mode those named by ?r=
  /gallery.json      gallery mode: {"roots", "runs": [entry]}; manifests only, cached by mtime
  /runs/<i>/<file>   replay_dir[i] (runs mode)
  /g/<id>/<file>     a gallery run's replay.json, replay.bin, summary.json or scenario.yaml
  /api/run-scenario?id=<id>   the scenario of a gallery run, for "Open in Simulate" (viz/api.py)
  /fields.html       the field reference (docs/fields.html, read per request), shown in the Simulate page's side panel
  /simulate.html     compose a scenario, preview it and run it (both modes); its JSON API is /api/* (viz/api.py)
Runs launched from the Simulate page are written under simulate_dir. In gallery mode their runs are listed too, with
ids "@simulate/<run folder>" (the replay_dir runs keep their ids; a replay_dir that already contains simulate_dir
lists them under their own path), so a finished run opens at /index.html?r=<id>; in runs
mode the page shows the run folder and the command that opens it. Runs still going when the server stops are
terminated. Runs until Ctrl-C. With replay_video (runs mode only), renders the replay to an MP4 instead (viz/video.py) and exits.
"""
import http.server
import signal
import json
import threading
import urllib.parse
from pathlib import Path

from modular_uav.viz import gallery
from modular_uav.config.help import HTML_PATH as FIELDS_HTML
from modular_uav.viz.api import Api, ApiError, MAX_BODY, locator
from modular_uav.viz.jobs import stored_name

APP = Path(__file__).resolve().parents[1] / "viz" / "replay"
RUN_FILES = {"replay.json", "replay.bin", "summary.json", "scenario.yaml"}
SIMULATE_ID = "@simulate"                    # gallery id prefix of runs under simulate_dir (when not in a replay_dir)


class Served:
    """What the server serves: run folders (runs mode) or roots searched for runs (gallery mode)."""

    def __init__(self, dirs, simulate_dir=None):
        self.dirs = [Path(d).resolve() for d in dirs]
        self.gallery = not all(gallery.find_runs(d) == [d] for d in self.dirs)      # a run with runs inside: gallery
        self._where = {}
        self.simulate_dir = Path(simulate_dir).resolve() if simulate_dir else None
        # runs launched from the Simulate page: their own id namespace, so the ids of the replay_dir runs never change
        self.extra = self.simulate_dir if self.gallery and self.simulate_dir and not any(
            d == self.simulate_dir or d in self.simulate_dir.parents for d in self.dirs) else None

    @property
    def roots(self):
        return self.dirs + ([self.extra] if self.extra else [])

    def runs(self, ids=()):
        if not self.gallery:
            return [{"url": f"runs/{i}/", "folder": str(r), "id": str(i)} for i, r in enumerate(self.dirs)]
        _, where = self.index()
        return [{"url": f"g/{i}/", "folder": str(where[i]), "id": i} for i in ids if i in where]

    def index(self):
        entries, where = gallery.index(self.dirs)
        if self.extra:                                         # ids "@simulate/<run folder>"
            more, more_where = gallery.index([self.extra])
            for e in more:
                e["id"] = rid = f"{SIMULATE_ID}/{e['id']}"
                e["url"] = f"g/{rid}/"
            entries += more
            where = {**where, **{f"{SIMULATE_ID}/{k}": v for k, v in more_where.items()}}
        self._where = where
        for e in entries:                                      # a Simulate-page run is titled by the name it was given
            if e.get("group") == "simulate" and (name := stored_name(e["folder"])):
                run = Path(e["folder"])
                e["card"] = name
                e["title"] = name if (run / "run.json").is_file() else f"{name} · {run.name}"
        return entries, where

    def listed(self):
        """Runs for Api.matcher: [{id, title, folder, passed, mtime}] (gallery mode; runs mode has no ids)."""
        if not self.gallery:
            return []
        return [{k: e.get(k) for k in ("id", "title", "folder", "passed", "mtime")} for e in self.index()[0]]

    def run_folder(self, rid):
        if rid not in self._where:
            self.index()
        return self._where.get(rid)


def handler(served, api=None):
    """Request handler class serving APP, runs.json, gallery.json, the run folders (no path escapes) and /api/*."""
    if not isinstance(served, Served):                                   # old call: a list of run folders
        served = Served(served)
    if api is None:
        api = Api(served.simulate_dir or Path("results/simulate").resolve(), locator(served), served.run_folder,
                  served.listed, lambda: served.roots if served.gallery else [])

    class Handler(http.server.SimpleHTTPRequestHandler):
        def translate_path(self, path):
            raw = urllib.parse.urlsplit(path).path
            parts = [p for p in urllib.parse.unquote(raw).split("/") if p and p not in (".", "..")]
            if not parts:
                return str(APP / ("gallery.html" if served.gallery else "index.html"))
            if not served.gallery and len(parts) >= 3 and parts[0] == "runs" and parts[1].isdigit() \
                    and int(parts[1]) < len(served.dirs):
                return str(served.dirs[int(parts[1])].joinpath(*parts[2:]))
            if served.gallery and len(parts) >= 3 and parts[0] == "g" and parts[-1] in RUN_FILES:
                folder = served.run_folder("/".join(parts[1:-1]))
                return str(folder / parts[-1]) if folder else str(APP / "__missing__")
            return str(APP.joinpath(*parts))

        def send_json(self, obj, status=200):
            body = json.dumps(obj).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def send_bytes(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def api_call(self, fn):
            try:
                return self.send_json(fn())
            except ApiError as e:
                return self.send_json({"error": str(e)}, e.status)
            except Exception as e:                                    # noqa: BLE001 (a JSON 500, never a dead socket)
                return self.send_json({"error": f"{type(e).__name__}: {e}"}, 500)

        def do_POST(self):
            url = urllib.parse.urlsplit(self.path)
            if not url.path.startswith("/api/"):
                return self.send_json({"error": "POST only on /api/"}, 405)

            def call():
                api.check(self.headers, self.server.server_address[1])
                n = int(self.headers.get("Content-Length") or 0)
                if n > MAX_BODY:
                    raise ApiError(413, "body too large")
                return api.post(url.path, api.body(self.rfile.read(n)))
            return self.api_call(call)

        def do_GET(self):
            url = urllib.parse.urlsplit(self.path)
            if url.path.startswith("/api/"):
                return self.api_call(lambda: api.get(url.path, url.query))
            if url.path == "/fields.html":
                try:
                    body = FIELDS_HTML.read_bytes()
                except OSError:
                    return self.send_json({"error": "docs/fields.html is missing; run python -m modular_uav.config.master"}, 404)
                return self.send_bytes(body, "text/html; charset=utf-8")
            parts = [p for p in url.path.split("/") if p]
            if served.gallery and len(parts) >= 3 and parts[0] == "g" and parts[-1] == "replay.json":
                folder = served.run_folder("/".join(parts[1:-1]))
                name = stored_name(folder) if folder else None
                if name:                                          # the viewer's title is the run's name
                    try:
                        man = json.loads((Path(folder) / "replay.json").read_text())
                        man["title"] = name
                        return self.send_json(man)
                    except (OSError, ValueError):
                        pass
            if url.path == "/runs.json":
                return self.send_json(served.runs(urllib.parse.parse_qs(url.query).get("r", [])))
            if url.path == "/gallery.json":
                entries, _ = served.index()
                return self.send_json({"gallery": served.gallery, "roots": [str(d) for d in served.roots],
                                       "runs": entries, "showcase": gallery.SHOWCASE})
            super().do_GET()

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            super().end_headers()

        def log_message(self, *args):
            pass

        def handle(self):
            try:
                super().handle()
            except (BrokenPipeError, ConnectionResetError):         # the page went away mid-download
                pass
    Handler.api = api
    Handler.extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript",
                              ".bin": "application/octet-stream", ".json": "application/json"}
    return Handler


def serve(cfg, port=None):
    """Start the server in a background thread -> (server, url). server.shutdown() stops it."""
    if not cfg.replay_dir:
        raise SystemExit("task: replay: set replay_dir to a run folder (replay.json + replay.bin) or a folder of runs")
    for d in cfg.replay_dir:
        if not Path(d).is_dir():
            raise SystemExit(f"task: replay: {d} is not a folder (record a run with --output_folder {d})")
    served = Served(cfg.replay_dir, cfg.simulate_dir)
    if served.gallery and cfg.replay_video:
        raise SystemExit("task: replay: replay_video needs run folders (replay.json + replay.bin), not a folder of runs")
    port = cfg.replay_port if port is None else port
    try:
        server = http.server.ThreadingHTTPServer(("127.0.0.1", port), handler(served))
    except OSError as e:
        raise SystemExit(f"task: replay: port {port} is busy ({e.strerror}); pick another with --replay_port")
    server.served = served
    server.api = server.RequestHandlerClass.api
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}/"


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def run(cfg):
    server, url = serve(cfg)
    # A terminal closing (SIGHUP) or a kill (SIGTERM) must also stop the Simulate page's runs, which live in their
    # own process groups: turn both into the Ctrl-C path so the finally block below runs.
    if threading.current_thread() is threading.main_thread():      # signal handlers live on the main thread only
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, _interrupt)
    try:
        if cfg.replay_video:
            from modular_uav.viz.video import render
            return render(url, cfg)
        if server.served.gallery:
            n = len(server.served.index()[0])
            print(f"replay gallery: {url}  ({n} runs under {', '.join(cfg.replay_dir)}; Ctrl-C stops it)")
        else:
            show = f"?layers={','.join(cfg.replay_show)}" if cfg.replay_show else ""
            print(f"replay viewer: {url}{show}  ({', '.join(cfg.replay_dir)}; Ctrl-C stops it)")
        threading.Event().wait()
    except KeyboardInterrupt:
        print()
    finally:
        server.api.jobs.shutdown()
        server.shutdown()
        server.server_close()
    return 0
