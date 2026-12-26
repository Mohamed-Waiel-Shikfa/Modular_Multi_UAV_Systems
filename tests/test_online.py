"""The website (viz/online.py) in a real browser: plain files in a sub-folder, as GitHub Pages serves them."""
import functools
import http.server
import re
import threading
from pathlib import Path

import pytest

from modular_uav.viz import chosen, online
from modular_uav.viz.video import chromium
from tests.test_pages import FLIGHT, GALLERY, MANY, REFERENCES, SETTINGS, STORY, VIDEOS, WRITING, Tab

FEW = ("mixed-no-air", "pair", "drafts")
MESSAGE = "online.dataset.state === 'ready'"


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


@pytest.fixture(scope="module")
def tab(tmp_path_factory):
    pytest.importorskip("websockets", reason="the browser is driven through websockets (pip install websockets)")
    try:
        chromium()
    except SystemExit:
        pytest.skip("no Chromium or Chrome on this computer")
    root = tmp_path_factory.mktemp("web")
    with pytest.MonkeyPatch.context() as m:
        entries, where = chosen.listed()
        m.setattr(chosen, "listed", lambda: ([dict(e) for e in entries if where[e["id"]].name in FEW], where))       # quicker
        online.write(root / "uav")
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Quiet, directory=root))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    tab = Tab(f"http://127.0.0.1:{server.server_address[1]}/uav/")
    yield tab
    tab.close()
    server.shutdown()
    server.server_close()


def go(tab, path, ready):
    tab.do(tab.page.call("Page.navigate", url="about:blank"))
    tab.do(tab.page.call("Page.navigate", url=tab.url + path))
    there(tab, path, ready)


def address(tab):
    return tab.do(tab.page.eval("location.href")).removeprefix(tab.url)


def there(tab, path, ready):
    """The page is ready, and the window has its public address."""
    tab.until(f"self !== top && ({ready})")
    assert address(tab).startswith(path) and ".page." not in address(tab)


@pytest.mark.parametrize("path, ready", [("", STORY), ("gallery.html", GALLERY), ("index.html?r=@gallery/pair", FLIGHT), ("many.html?r=@gallery/drafts", MANY), ("simulate.html", MESSAGE),
                                         ("videos.html", VIDEOS), ("settings.html", SETTINGS), ("writing.html", WRITING), ("references.html", REFERENCES)])
def test_page_needs_no_server(tab, path, ready):
    go(tab, path, ready)
    assert tab.js("wrong") == []
    tab.do(tab.page.call("Emulation.setDeviceMetricsOverride", width=390, height=844, deviceScaleFactor=1, mobile=False))
    try:
        tab.until("innerWidth === 390 && document.documentElement.scrollWidth === 390", 5)
    finally:
        tab.do(tab.page.call("Emulation.setDeviceMetricsOverride", width=1000, height=640, deviceScaleFactor=1, mobile=False))


def test_from_page_to_page(tab):
    go(tab, "", STORY)
    tab.click('nav a[href="gallery.html"]')
    there(tab, "gallery.html", GALLERY)
    tab.click('.run a[href*="pair"]')
    there(tab, "index.html?r=@gallery/pair", FLIGHT)
    tab.click('#facts-acts [data-act="repeat"]')
    tab.click('#repeat [data-act="link"]')
    assert tab.until("window.copied").startswith(f"{tab.url}index.html?r=")
    tab.click('#facts-acts a[href^="simulate.html"]')                        # "Fly it differently"
    there(tab, "simulate.html?run=%40gallery%2Fpair", MESSAGE)
    tab.do(tab.page.eval("history.back()"))
    tab.until(FLIGHT)
    tab.do(tab.page.eval("history.go(-2)"))
    there(tab, "", STORY)
    go(tab, "many.html?r=@gallery/drafts&pick=3", MANY)
    tab.click("#open")                                                      # it would have to fly again
    there(tab, "simulate.html", MESSAGE)


def test_compare_and_look_up(tab):
    go(tab, "index.html?r=@gallery/pair&r=@gallery/mixed-no-air", FLIGHT)
    assert "Side by side" in tab.js("facts.textContent")
    go(tab, "settings.html?drone=holybro_x500_v2", SETTINGS)
    assert "Holybro" in tab.js("document.getElementById('drone_mass')?.textContent ?? document.getElementById('list').textContent")
    go(tab, "settings.html#seed", SETTINGS)
    assert address(tab) == "settings.html#seed"


def test_choose_modules_of_either_run(tab):
    """Side by side, each run has its own list, and the address keeps both choices."""
    go(tab, "index.html?r=@gallery/pair&r=@gallery/mixed-no-air", FLIGHT)
    count = "document.getElementById('%s').options.length"
    assert tab.js(count % "focus") == 3 and tab.js(count % "focus-b") > 3
    for select, key in (("focus-b", "4"), ("focus", "1")):
        tab.type(f"#{select}", key)
    assert tab.js("['who-now', 'who-now-b'].map((x) => document.getElementById(x).textContent).join()") == "No. 1,No. 4"
    go(tab, address(tab), FLIGHT)
    assert tab.js("['focus', 'focus-b'].map((x) => document.getElementById(x).value).join()") == "1,4" and tab.js("wrong") == []


def test_the_commands_are_those_of_the_readme():
    text = (online.APP / "online.html").read_text()
    lines = re.search(r'id="commands">(.*?)</pre>', text, re.S)[1].replace("&amp;", "&").splitlines()
    readme = (Path(__file__).resolve().parents[1] / "README.md").read_text()
    assert len(lines) == 5 and all(line in readme for line in lines)


def test_it_replaces_only_its_own_folder(tmp_path):
    (tmp_path / "thesis.txt").write_text("mine")
    with pytest.raises(SystemExit, match="something else"):
        online.write(tmp_path)
    assert (tmp_path / "thesis.txt").is_file()
