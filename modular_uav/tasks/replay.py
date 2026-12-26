"""task: replay. Show recorded runs (every dock and hover run records one, see `layers`) in the browser, browse a
folder of many runs, or render runs to a video.

  python simulate.py --task replay                                                # the story, the gallery and every run in results/
  python simulate.py --task replay --replay_dir results/a                         # one run: the flight page
  python simulate.py --task replay --replay_dir results/ideal results/full        # side by side, one clock
  python simulate.py --task replay --replay_dir results/a --replay_video results/a/replay.mp4

When every replay_dir is a run (replay.json + replay.bin), the flight page opens on them. Otherwise the replay_dirs
are searched at any depth for runs (viz/gallery.py; "gallery mode" below): the start page is the story, and a run or
two of the gallery open on the flight page. Static files come from viz/replay/ (three.js, KaTeX and the fonts are
vendored, works offline). Served on http://127.0.0.1:replay_port/ only:
  /                  the flight page (runs mode) or the story (gallery mode, viz/story.py)
  /gallery.html      gallery mode: every run, newest first, and the flights that come with the simulator (viz/chosen.py)
  /index.html        the flight page; ?r=<id>&r=<id> names the runs, layers=, plots=, t=, cam=, theme= (docs/dev/viewer.md)
  /runs.json         the runs the flight page loads: [{"url", "folder", "id"}]; in gallery mode those named by ?r=
  /gallery.json      gallery mode: {"roots", "runs": [entry], "story"}; manifests only, cached by mtime. An entry with
                     "many" is a recording of many flights of one scenario (viz/many.py)
  /runs/<i>/<file>   replay_dir[i] (runs mode)
  /g/<id>/<file>     a gallery run's replay.json, replay.bin, summary.json or scenario.yaml
  /g/<id>/exposures.json   its poses at equal steps in time, for the picture of the flight (viz/exposures.py)
  /api/run-scenario?id=<id>   the scenario of a run and how to repeat it (viz/api.py)
  /simulate.html     compose a scenario, preview it and run it (both modes); its JSON API is /api/* (viz/api.py)
Runs launched from the Fly page are written under simulate_dir. In gallery mode their runs are listed too, with
ids "@simulate/<run folder>", and the flights of viz/chosen.py with "@gallery/<name>" (the replay_dir runs keep their ids; a replay_dir that already
contains simulate_dir lists them under their own path), so a finished run opens at /index.html?r=<id>; in runs
mode the page shows the run folder and the command that opens it. Runs still going when the server stops are
terminated. Runs until Ctrl-C. With replay_video (runs mode only), renders the replay to an MP4 instead (viz/video.py) and exits.
"""
import hashlib
import http.server
import json
import re
import signal
import threading
import urllib.parse
from pathlib import Path

from modular_uav.utils import results
from modular_uav.viz import chosen, exposures, gallery, many, packed, story
from modular_uav.viz.api import MAX_BODY, Api, ApiError, locator
from modular_uav.viz.jobs import stored_name

APP = Path(__file__).resolve().parents[1] / "viz" / "replay"
RUN_FILES = {"replay.json", "replay.bin", "summary.json", "scenario.yaml", *many.FILES}
SIMULATE_ID = "@simulate"                    # gallery id prefix of runs under simulate_dir (when not in a replay_dir)
DATA = re.compile(r'(<script type="application/json" id="data" data-from="([^"]*)">)</script>')       # a page's place for the data it starts from
TITLE = re.compile(r"<title>.*?</title>")


class Served:
    """What the server serves: run folders (runs mode) or roots searched for runs (gallery mode)."""

    def __init__(self, dirs, simulate_dir=None):
        self.dirs = [Path(d).resolve() for d in dirs]
        self.gallery = not all(gallery.find_runs(d) == [d] for d in self.dirs)      # a run with runs inside: gallery
        self._where = {}
        self.simulate_dir = Path(simulate_dir).resolve() if simulate_dir else None
        # runs launched from the Fly page: their own id namespace, so the ids of the replay_dir runs never change
        self.extra = self.simulate_dir if self.gallery and self.simulate_dir and not any(
            d == self.simulate_dir or d in self.simulate_dir.parents for d in self.dirs) else None

    @property
    def roots(self):
        return self.dirs + ([self.extra] if self.extra else [])

    def runs(self, ids=()):
        if not self.gallery:
            return [{"url": f"runs/{i}/", "folder": str(r), "id": str(i)} for i, r in enumerate(self.dirs)]
        where = {**self.index()[1], **chosen.listed()[1]}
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
        for e in entries:                                      # a run of the Fly page is titled by the name it was given
            if e["group"] == "simulate" and (name := stored_name(e["folder"])):
                e["what"] = e["label"] = name
        return entries, where

    def together(self):
        """The recordings of many flights at once (viz/many.py)."""
        entries, where = many.index(self.dirs) if self.gallery else ([], {})
        if self.gallery and self.extra:                        # those of the Fly page, by the names they were given
            for e in (more := many.index([self.extra]))[0]:
                folder, rid = more[1][e["id"]], f"{SIMULATE_ID}/{e['id']}"
                name = stored_name(folder) or e["what"]
                entries.append(dict(e, id=rid, group="simulate", what=name, label=f"{name}, {e['flown']} times"))
                where[rid] = folder
            entries.sort(key=lambda e: -e["mtime"])
        self._where = {**self._where, **where}
        return entries

    def chosen(self):
        """The flights that come with the simulator, single ones and many at once."""
        entries, where = chosen.listed() if self.gallery else ([], {})
        self._where = {**self._where, **where}
        return entries

    def folders(self):
        """{id: folder} of every recording."""
        self.index()
        self.together()
        self.chosen()
        return self._where

    def listed(self):
        """Runs for Api.matcher: [{id, title, folder, passed, mtime}] (gallery mode; runs mode has no ids)."""
        if not self.gallery:
            return []
        every = [*self.index()[0], *self.together(), *self.chosen()]
        return [dict(id=e["id"], folder=str(self._where[e["id"]]), passed=e["passed"] == e["flown"] if e.get("many") else e["passed"], mtime=e["mtime"], title=e["label"]) for e in every]

    def run_folder(self, rid):
        if not self.gallery:                                   # runs mode: the ids are the numbers of runs.json
            return dict(enumerate(self.dirs)).get(int(rid)) if rid.isdigit() else None
        return self._where.get(rid) or self.folders().get(rid)


def handler(served, api=None):
    """Request handler class serving APP, runs.json, gallery.json, the run folders (no path escapes) and /api/*."""
    if api is None:
        api = Api(served.simulate_dir or Path("results/simulate").resolve(), locator(served), served.run_folder,
                  served.listed, lambda: served.roots if served.gallery else [])

    class Handler(http.server.SimpleHTTPRequestHandler):
        protocol_version = "HTTP/1.1"                                 # one connection for many files

        def translate_path(self, path):
            raw = urllib.parse.urlsplit(path).path
            parts = [p for p in urllib.parse.unquote(raw).split("/") if p and p not in (".", "..")]
            if not parts:
                return str(APP / ("story.html" if served.gallery else "index.html"))
            if not served.gallery and len(parts) >= 3 and parts[0] == "runs" and parts[1].isdigit() \
                    and int(parts[1]) < len(served.dirs):
                return str(served.dirs[int(parts[1])].joinpath(*parts[2:]))
            if served.gallery and len(parts) >= 3 and parts[0] == "g" and parts[-1] in RUN_FILES:
                folder = served.run_folder("/".join(parts[1:-1]))
                return str(folder / parts[-1]) if folder else str(APP / "__missing__")
            return str(APP.joinpath(*parts))

        def send_json(self, obj, status=200):
            self.send_bytes(json.dumps(obj).encode(), "application/json", status)

        def send_bytes(self, body, ctype, status=200, tag=None):
            """The body, or 304 when the browser has the same one already. With a tag of its own, the body is only made when it is needed."""
            tag = f'"{tag or hashlib.sha1(body).hexdigest()[:20]}"'
            same = status == 200 and self.headers.get("If-None-Match") == tag
            if not same and callable(body):
                body = body()
            self.send_response(304 if same else status)
            self.send_header("Content-Type", ctype)
            self.send_header("ETag", tag)
            self.send_header("Content-Length", str(0 if same else len(body)))
            self.end_headers()
            if not same:
                self.wfile.write(body)

        def runs(self):
            entries, _ = served.index()
            rows = [e for e in entries if not (Path(e["folder"]).parent / many.FILES[0]).is_file()]      # one flight of a batch belongs to its batch
            ours = served.chosen()
            return {"gallery": served.gallery, "roots": [str(d) for d in served.roots], "runs": [*rows, *served.together(), *ours], "story": story.told({e["id"] for e in ours})}

        def page(self, file):
            """A page with the data it starts from written into it: its first picture is the whole page. What cannot be had now is left out,
            and the page asks for it itself."""
            def fill(m):
                data = {}
                for route in m[2].split():
                    try:
                        data[route] = self.runs() if route == "gallery.json" else api.get(f"/{route}", "")
                    except Exception:                                 # noqa: BLE001 (the page then shows the error of its own request)
                        continue
                return m[1] + json.dumps(data).replace("<", "\\u003c") + "</script>"
            return DATA.sub(fill, file.read_text(encoding="utf-8")).encode()

        def window(self, file):
            """What a browser window gets instead of the page: shell.html, which shows the page in a frame, under the name of the page."""
            name = TITLE.search(file.read_text(encoding="utf-8"))
            return TITLE.sub(lambda _: name[0], (APP / "shell.html").read_text(encoding="utf-8")).encode()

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
            parts = [p for p in url.path.split("/") if p]
            if served.gallery and len(parts) >= 3 and parts[0] == "g" and parts[-1] == "exposures.json":
                folder = served.run_folder("/".join(parts[1:-1]))
                try:
                    return self.send_json(exposures.of(folder))
                except (OSError, ValueError, TypeError, StopIteration) as e:
                    return self.send_json({"error": f"this run has no flight to draw ({type(e).__name__})"}, 404)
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
            if served.gallery and len(parts) >= 3 and parts[0] == "g" and parts[-1] in ("replay.bin", many.FILES[1]):
                folder = served.run_folder(urllib.parse.unquote("/".join(parts[1:-1])))
                if folder and (file := packed.there(folder, parts[-1])) and file.suffix == ".xz":
                    stamp = file.stat()
                    return self.send_bytes(lambda: packed.content(folder, parts[-1]), "application/octet-stream", tag=f"{stamp.st_mtime_ns:x}-{stamp.st_size:x}")
            if url.path == "/runs.json":
                return self.send_json(served.runs(urllib.parse.parse_qs(url.query).get("r", [])))
            if url.path == "/gallery.json":
                return self.send_json(self.runs())
            if not parts and served.gallery and len(served.dirs) == 1 and many.find(served.dirs[0]) == [served.dirs[0]]:      # nothing else in there
                self.send_response(302)
                self.send_header("Location", "many.html?r=@many")
                self.send_header("Content-Length", "0")
                return self.end_headers()
            file = Path(self.translate_path(self.path))
            if file.suffix == ".html" and file.is_file():
                window = self.headers.get("Sec-Fetch-Dest") == "document" and "video=1" not in url.query.split("&")         # browsers say what they ask for
                return self.send_bytes(self.window(file) if window else self.page(file), "text/html; charset=utf-8")
            super().do_GET()

        def end_headers(self):
            self.send_header("Cache-Control", "no-cache")                 # keep it, and ask whether it has changed
            self.send_header("Vary", "Sec-Fetch-Dest")                    # a window and the frame in it get different answers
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
    for d in cfg.replay_dir:
        if Path(d) == Path(results.RESULTS):                   # before the first flight there is none yet
            Path(d).mkdir(exist_ok=True)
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


def warm(served, api):
    """Work out what the pages start from before somebody opens one: the first time takes a second or two."""
    for path in ("/api/fields", "/api/references", "/api/scenarios"):
        api.get(path, "")
    served.index()


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def run(cfg):
    server, url = serve(cfg)
    # A terminal closing (SIGHUP) or a kill (SIGTERM) must also stop the Fly page's runs, which live in their
    # own process groups: turn both into the Ctrl-C path so the finally block below runs.
    if threading.current_thread() is threading.main_thread():      # signal handlers live on the main thread only
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, _interrupt)
    try:
        if cfg.replay_video:
            from modular_uav.viz.video import render
            return render(url, cfg)
        threading.Thread(target=warm, args=(server.served, server.api), daemon=True).start()
        if server.served.gallery:
            n = len(server.served.index()[0])
            print(f"replay gallery: {url}  ({len(chosen.listed()[0])} flights that come with the simulator, {n} runs under {', '.join(cfg.replay_dir)}; Ctrl-C stops it)")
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
