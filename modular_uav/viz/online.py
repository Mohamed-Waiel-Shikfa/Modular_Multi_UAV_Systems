"""The pages as plain files, for a website that has no simulator behind it, such as GitHub Pages. Level: tooling.

    python -m modular_uav.viz.online build/site              # write them; the folder is replaced
    python -m http.server 8790 --directory build/site        # look at them

The server of task: replay is asked for everything a visitor could ask it for, and its answers become files, so there is one version of every page.
Only the flights that come with the simulator are in it (viz/chosen.py): no run, drone or experiment of whoever builds it. What differs:

  <page>.html         the window around the pages (replay/shell.html), under the public address of the page
  <page>.page.html    the page itself, which the window shows. <html data-online> tells both that no server answers (ONLINE in replay/shared.js)
  simulate.html       replay/online.html: a picture of the Fly page, taken here, and how to get the simulator
  g/<id>/*.bin.gz     the recordings, unpacked by the browser
  g/<id>/info.json, api/drone/<name>.json     answers that the server gives to a question after a "?"
"""
import argparse
import asyncio
import gzip
import io
import json
import re
import shutil
import tempfile
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from modular_uav.config import drones, experiments, load
from modular_uav.tasks.replay import APP, serve
from modular_uav.viz.video import Page

DATA = re.compile(r'(<script type="application/json" id="data"[^>]*>)(.*?)(</script>)', re.S)
MARK = "online"                                              # this file of a folder says that it may be replaced
SIZE = (1440, 900)                                           # of the picture of the Fly page
READY = "(() => { const d = replayShell.page.contentDocument; return d.getElementById('sim')?.dataset.state === 'ready' && d.getElementById('pv')?.dataset.pv === 'ready'; })()"


def ask(url, window=False):
    with urllib.request.urlopen(urllib.request.Request(url, headers={"Sec-Fetch-Dest": "document"} if window else {}), timeout=300) as r:
        return r.read()


def public(data):
    """An answer without the places on this computer."""
    if "runs" in data:
        return {k: v for k, v in data.items() if k != "roots"} | {"runs": [{k: v for k, v in r.items() if k != "folder"} for r in data["runs"]]}
    return data


def page(html):
    """A page, or the window, as it is online."""
    def clean(m):
        data = {route: public(x) for route, x in json.loads(m[2] or "{}").items()}
        return m[1] + json.dumps(data, separators=(",", ":")).replace("<", "\\u003c") + m[3]
    return DATA.sub(clean, html.decode()).replace("<html ", "<html data-online ", 1)


async def _pictures(url, out):
    from PIL import Image
    async with Page(*SIZE) as tab:
        await tab.call("Emulation.setEmulatedMedia", features=[{"name": "prefers-reduced-motion", "value": "reduce"}])
        for theme in ("light", "dark"):
            await tab.call("Page.navigate", url=f"{url}simulate.html?theme={theme}")
            for _ in range(240):
                await asyncio.sleep(0.25)
                try:
                    if await tab.eval(READY):
                        break
                except RuntimeError:                         # the window is not there yet
                    pass
            else:
                raise SystemExit("online: the Fly page did not get ready for its picture")
            await asyncio.sleep(1)                           # drawn by then
            bar = await tab.eval("replayShell.page.contentDocument.querySelector('.top').getBoundingClientRect().bottom")
            Image.open(io.BytesIO(await tab.shot("png"))).convert("RGB").crop((0, round(bar), *SIZE)).save(out / f"fly-{theme}.webp", quality=82, method=6)


def write(out):
    """Write the site into the folder `out`. -> its size in bytes."""
    out = Path(out).resolve()
    if out.exists() and any(out.iterdir()) and not (out / MARK).is_file():
        raise SystemExit(f"online: {out} holds something else; choose another folder")
    shutil.rmtree(out, ignore_errors=True)
    shutil.copytree(APP, out, ignore=lambda folder, names: [n for n in names if n.endswith(".html") or (Path(folder) == APP and n == "gallery")])
    (out / MARK).write_text("Written by modular_uav/viz/online.py\n")

    def put(path, body):
        file = out / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_bytes(body.encode() if isinstance(body, str) else body)

    own = drones.OWN, experiments.OWN
    with tempfile.TemporaryDirectory() as empty:
        drones.OWN, experiments.OWN = Path(empty) / "my_drones", Path(empty) / "my_experiments"
        (Path(empty) / "results").mkdir()
        server, url = serve(load(["--task", "replay", "--replay_dir", f"{empty}/results", "--simulate_dir", f"{empty}/simulate"]), port=0)
        try:
            for name in sorted(p.stem for p in APP.glob("*.html") if p.stem not in ("shell", "online", "simulate")):
                put(f"{name}.page.html", page(ask(f"{url}{name}.html")))
                if name not in ("story", "index"):
                    put(f"{name}.html", page(ask(f"{url}{name}.html", window=True)))
            put("index.html", page(ask(url, window=True)))   # of the story, and of the flight page when a flight is named
            put("simulate.html", page(ask(f"{url}online.html", window=True)))
            put("simulate.page.html", page(ask(f"{url}online.html")))
            for d in json.loads(ask(f"{url}api/drones"))["drones"]:
                known = json.loads(ask(f"{url}api/drone?name={urllib.parse.quote(d['key'])}"))
                put(f"api/drone/{d['key']}.json", json.dumps({k: known[k] for k in ("name", "values", "around")}))

            def flight(r):
                at, kind = f"g/{r['id']}", "flights" if r.get("many") else "replay"
                for file in (f"{kind}.json", "exposures.json"):
                    put(f"{at}/{file}", ask(f"{url}{at}/{file}"))
                put(f"{at}/info.json", ask(f"{url}api/run-scenario?id={urllib.parse.quote(r['id'])}"))
                put(f"{at}/{kind}.bin.gz", gzip.compress(ask(f"{url}{at}/{kind}.bin"), 9, mtime=0))
            with ThreadPoolExecutor(2) as pool:              # a flight takes up to 75 MB, some of it twice
                list(pool.map(flight, json.loads(ask(f"{url}gallery.json"))["runs"]))
            asyncio.run(_pictures(url, out))
        finally:
            server.api.jobs.shutdown()
            server.shutdown()
            server.server_close()
            drones.OWN, experiments.OWN = own
        private = {str(Path.home()), str(APP.parents[2]), empty}
    for file in out.rglob("*"):
        if file.suffix in (".html", ".json", ".js", ".css") and any(p in file.read_text(encoding="utf-8") for p in private):
            raise SystemExit(f"online: {file.relative_to(out)} names a folder of this computer")
    return sum(f.stat().st_size for f in out.rglob("*") if f.is_file())


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("out", help="folder for the site; it is replaced")
    out = p.parse_args(argv).out
    print(f"{out}: {write(out) / 1e6:.0f} MB. To look at it: python -m http.server 8790 --directory {out}")


if __name__ == "__main__":
    main()
