"""The pages in a real browser: read the story, find a run, compare two, change a setting and fly it, share a view, repeat.

The browser is the one that renders videos (viz/video.py). Without one these tests are skipped."""
import asyncio
import json
import re
import shlex
import shutil
from pathlib import Path

import pytest
from PIL import Image

from modular_uav import sims
from modular_uav.config import drones, experiments, load, references, ui
from modular_uav.config.fields import BY_NAME, FIELDS
from modular_uav.tasks import run
from modular_uav.tasks.replay import serve
from modular_uav.utils import results
from modular_uav.viz import chosen, story
from modular_uav.viz.video import Page, chromium
from tests.test_realism_viz import fake_run

HOVER = ["--scenario", "scenarios/hover/box.yaml", "--realism", "ideal", "--hover_duration", "0.5"]
WINDOW = (1000, 640)
REPLAY = Path(__file__).resolve().parents[1] / "modular_uav" / "viz" / "replay"
MANY = "app.dataset.state === 'ready' && window.replay?.ready"
STORY, GALLERY = "story.dataset.state === 'ready'", "gallery.dataset.state === 'ready'"
VIDEOS, SETTINGS = "videos.dataset.state === 'ready'", "reference.dataset.state === 'ready'"
WRITING, REFERENCES = "writing.dataset.state === 'ready'", SETTINGS
FLIGHT, FLY = "window.replay?.ready", "sim.dataset.state === 'ready' && pv.dataset.pv === 'ready' && !document.getElementById('run').disabled"
# what a page did wrong: errors and rejected promises, and files it could not get
WATCH = """window.wrong = [];
addEventListener('error', (e) => wrong.push(String(e.message)));
addEventListener('unhandledrejection', (e) => wrong.push(String(e.reason)));
new PerformanceObserver((l) => l.getEntries().forEach((e) => { if (e.responseStatus >= 400) wrong.push(e.responseStatus + ' ' + e.name); })).observe({ type: 'resource', buffered: true });
window.shifts = [];
{ const place = (r) => [r.x, r.y, r.width, r.height].map(Math.round).join(' '), name = (n) => { n = n?.nodeType === 1 ? n : n?.parentElement; return n ? n.tagName + '#' + n.id + '.' + n.className : '?'; };
new PerformanceObserver((l) => l.getEntries().forEach((e) => shifts.push([performance.timeOrigin + e.startTime, e.value, e.sources.map((s) => `${name(s.node)} ${place(s.previousRect)} -> ${place(s.currentRect)}`).join(', ')])))
  .observe({ type: 'layout-shift', buffered: true }); }
if (self === top) new MutationObserver((l) => { if (l.some((m) => m.removedNodes.length)) window.shown = performance.timeOrigin + performance.now(); }).observe(document, { childList: true, subtree: true });
window.moved = () => shifts.filter(([t]) => t > (top.shown ?? 0));                       // since the page came to the front: [when, how much, what]
navigator.clipboard.writeText = async (text) => { window.copied = text; };"""


class Tab:
    """viz/video.py's page, one step after the other."""

    def __init__(self, url):
        self.url, self.loop, self.page = url, asyncio.new_event_loop(), Page(*WINDOW)
        self.do(self.page.__aenter__())
        # no animation: steadier, and less to draw without a graphics card
        self.do(self.page.call("Emulation.setEmulatedMedia", features=[{"name": "prefers-reduced-motion", "value": "reduce"}]))
        self.do(self.page.call("Page.enable"))
        self.do(self.page.call("Page.addScriptToEvaluateOnNewDocument", source=WATCH))

    def do(self, coroutine):
        return self.loop.run_until_complete(coroutine)

    def js(self, expression):
        """In the page itself, which lives in a frame of the window around the pages (shell.html)."""
        return self.do(self.page.eval(f"(self.replayShell ? replayShell.page.contentWindow : self).eval({json.dumps(expression)})"))

    def until(self, condition, seconds=30):
        for _ in range(int(20 * seconds)):
            try:
                if value := self.js(condition):
                    return value
            except RuntimeError:                                    # the element is not there yet
                pass
            self.do(asyncio.sleep(0.05))
        raise AssertionError(f"never true: {condition}\n{self.js('document.body.innerText')[:1500]}")

    def go(self, path, ready):
        self.do(self.page.call("Page.navigate", url="about:blank"))          # a new page, even when only the part after # is another one
        self.do(self.page.call("Page.navigate", url=self.url + path))
        self.until(f"location.href === {json.dumps(self.url + path)} && document.readyState === 'complete' && ({ready})")

    def click(self, selector):
        self.until(f"(() => {{ const e = document.querySelector({json.dumps(selector)}); e?.click(); return e !== null; }})()")

    def key(self, key, text=""):
        code = {"Tab": 9, "Enter": 13, "Escape": 27, " ": 32}.get(key, 0)
        for kind in ("keyDown", "keyUp"):
            self.do(self.page.call("Input.dispatchKeyEvent", type=kind, key=key, windowsVirtualKeyCode=code,
                                   **({"text": text} if text and kind == "keyDown" else {})))

    def type(self, selector, value):
        self.js(f"(() => {{ const e = document.querySelector({json.dumps(selector)}); e.focus(); e.value = {json.dumps(value)};"
                " for (const n of ['input', 'change']) e.dispatchEvent(new Event(n, { bubbles: true })); })()")

    def close(self):
        self.do(self.page.__aexit__())
        self.loop.close()


@pytest.fixture(scope="module")
def site(tmp_path_factory):
    """A served results folder: one hover that passed, one that failed, a copy of the first whose code has changed, and one
    flight of the story, made up."""
    pytest.importorskip("websockets", reason="the browser is driven through websockets (pip install websockets)")
    try:
        chromium()
    except SystemExit:
        pytest.skip("no Chromium or Chrome on this computer")
    root = tmp_path_factory.mktemp("results")
    good, bad, old = (root / "runs" / "hover-box" / name for name in ("mujoco-ideal", "mujoco-ideal-seed3", "older"))
    assert run(load([*HOVER, "--hover_tol", "5", "--output_folder", str(good)])) == 0
    assert run(load([*HOVER, "--hover_tol", "0.0001", "--seed", "3", "--output_folder", str(bad)])) == 1
    shutil.copytree(good, old)
    summary = json.loads((old / "summary.json").read_text())
    summary["provenance"]["code"]["sims/base.py"] = "another"
    (old / "summary.json").write_text(json.dumps(summary))
    pair = root / "runs" / "box-pair" / "mujoco-full"
    fake_run(pair, "scenarios/box/pair.yaml", frames=200)
    (pair / "replay.json").write_text((pair / "replay.json").read_text().replace('"seed": 3', '"seed": 0'))
    assert run(load(["--task", "batch", "--scenario", "scenarios/box/pair.yaml", "--rise_t", "0.6", "--close_t", "0.6", "--meet_z", "0.3", "--land_speed", "0.5",
                     "--batch_flights", "5", "--batch_record", "5", "--batch_device", "cpu", "--output_folder", str(root / "runs" / "box-pair" / "together")])) == 0
    folders = drones.OWN, experiments.OWN
    drones.OWN, experiments.OWN = root / "my_drones", root / "my_experiments"
    server, url = serve(load(["--task", "replay", "--replay_dir", str(root), "--simulate_dir", str(root / "simulate")]), port=0)
    tab = Tab(url)
    yield tab, root
    tab.close()
    drones.OWN, experiments.OWN = folders
    server.api.jobs.shutdown()
    server.shutdown()
    server.server_close()


def test_read_the_story(site):
    """Every flight is a picture, and all of them come with the simulator. The words open one at their moment, and the button from its start."""
    tab, _ = site
    tab.go("", STORY)
    assert tab.js("document.querySelectorAll('.plate, .beside figure').length") == len(story.flights()) and tab.js("document.querySelectorAll('.missing').length") == 0
    pair = "[...document.querySelectorAll('.plate')].find((x) => x.textContent.includes('Two modules find each other'))"
    tab.js(f"{pair}.scrollIntoView()")
    tab.until(f"{pair}.querySelector('canvas') !== null && {pair}.querySelector('.words.set') !== null")
    assert tab.js(f"{pair}.querySelector('.moment').getAttribute('href')").startswith("index.html?r=@gallery/pair&play=1&t=4.8&layers=bodies,target")
    assert tab.js("[...document.querySelectorAll('.plate a')].some((a) => a.getAttribute('href').startsWith('many.html?r=@gallery/same-256&play=1'))")          # many flights too
    tab.js("scrollTo(0, 0)")
    tab.until("document.querySelector('.opening canvas') !== null")
    tab.js(f"{pair}.querySelector('.btn.main').click()")
    tab.until(FLIGHT)
    assert tab.js("document.querySelector('h1').textContent") == "Pair of boxes" and "3 of 3 checks met" in tab.js("facts.textContent")


def test_the_pages_start_light(site):
    """Also on a computer that is set to dark. The button switches, and the browser remembers it."""
    tab, _ = site
    calm, theme = {"name": "prefers-reduced-motion", "value": "reduce"}, "document.documentElement.dataset.theme"
    tab.go("gallery.html?theme=light", GALLERY)
    tab.js("localStorage.removeItem('replay-theme')")
    tab.do(tab.page.call("Emulation.setEmulatedMedia", features=[calm, {"name": "prefers-color-scheme", "value": "dark"}]))
    try:
        tab.go("gallery.html", GALLERY)
        assert tab.js(theme) == "light"
        tab.click("#theme")
        tab.go("videos.html", VIDEOS)
        assert tab.js(theme) == "dark"
    finally:
        tab.js("localStorage.removeItem('replay-theme')")
        tab.do(tab.page.call("Emulation.setEmulatedMedia", features=[calm]))


def test_find_a_run_and_open_it(site):
    tab, _ = site
    tab.go("gallery.html?theme=light", GALLERY)
    assert tab.js("kinds.textContent.replace(/\\s+/g, ' ')").startswith(f"All {5 + len(chosen.FLIGHTS)}Held ")
    assert tab.js("(() => { const at = [...document.querySelectorAll('.run')].map((x) => x.run.mtime); return at.every((t, i) => !i || t <= at[i - 1]); })()")                 # newest first
    assert tab.js("document.querySelectorAll('#list > .day').length === new Set([...document.querySelectorAll('.run')].map((x) => new Date(x.run.mtime * 1000).toDateString())).size")
    ours = "[...document.querySelectorAll('.run')].find((x) => x.run.id === '@gallery/circle')"
    assert "9 modules dock and fly 2 laps" in tab.js(f"{ours}.textContent") and tab.js(f"{ours}.querySelector('[data-act=delete]') === null && {ours}.querySelector('[data-act=repeat]') !== null")
    tab.type("#search", "hovers seed 3")
    assert tab.js("[...document.querySelectorAll('.run')].map((x) => x.run.id)") == ["runs/hover-box/mujoco-ideal-seed3"]
    tab.click(".run .go")
    tab.until(FLIGHT)
    assert tab.js("document.querySelector('h1').textContent") == "One box"
    assert "0 of 1 check met" in tab.js("facts.textContent") and "hover tolerance 0.0001" in tab.js("facts.textContent")


def test_compare_two_runs(site):
    tab, _ = site
    tab.go("gallery.html", GALLERY)
    for name in ("mujoco-ideal", "mujoco-ideal-seed3"):
        tab.js(f"[...document.querySelectorAll('.run')].find((x) => x.run.id === 'runs/hover-box/{name}').querySelector('[data-act=pick]').click()")
    tab.click("#tray a")
    tab.until(FLIGHT)
    assert tab.js("document.querySelectorAll('.strips .exposure').length") == 2
    assert tab.js("[...document.querySelectorAll('#facts-list dt')].find((x) => x.textContent === 'seed').nextSibling.textContent") == "03"


@pytest.mark.parametrize("by", [".go", "h3 a"])
def test_click_the_run_to_compare_with(site, by):
    """After "Compare" on the flight page or on a run, a click on another run opens both."""
    tab, _ = site
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    tab.click('#facts-acts a[href^="gallery.html?pick"]')
    tab.until(f"self.gallery && {GALLERY}")
    find = "[...document.querySelectorAll('.run')].find((x) => x.run.id === 'runs/%s')"
    assert tab.js(find % "box-pair/together" + ".inert")
    tab.js(find % "hover-box/mujoco-ideal-seed3" + f".querySelector('{by}').click()")
    tab.until(f"self.replay && {FLIGHT}")
    assert tab.js("document.querySelectorAll('.strips .exposure').length") == 2
    tab.go("gallery.html", GALLERY)                                           # and without one, a click opens the run alone
    tab.js(find % "hover-box/mujoco-ideal-seed3" + ".querySelector('[data-act=pick]').click()")
    tab.click('[data-act="unpick"]')
    assert tab.js(find % "hover-box/mujoco-ideal" + ".querySelector('.go').getAttribute('href')") == "index.html?r=runs/hover-box/mujoco-ideal&play=1"


def test_choose_what_to_show_and_measure(site):
    """Every view and measurement that a recording holds can be switched on and off, and the address keeps the choice."""
    tab, _ = site
    tab.go("index.html?r=runs/hover-box/mujoco-ideal&plots=height&layers=bodies", FLIGHT)
    tab.click('[data-view="thrust"]')
    tab.js("""(() => { let x; while ((x = document.querySelector('#plots-menu [data-plot]:enabled:not(:checked)'))) x.click(); })()""")
    offered = tab.js("document.querySelectorAll('#plots-menu [data-plot]:enabled').length")
    assert tab.js("document.querySelectorAll('.track').length") == offered >= 6
    tab.until("[...document.querySelectorAll('.t-val')].every((x) => /[\\d–]/.test(x.textContent))")
    tab.click('.track [data-act="remove"]')
    assert tab.js("document.querySelectorAll('.track').length") == offered - 1
    assert "thrust" in tab.js("new URLSearchParams(location.search).get('layers')") and "height" not in tab.js("new URLSearchParams(location.search).get('plots')")


def test_the_panel_is_the_same_for_every_run(site):
    """What a run does not have stays in its place, struck through, says so when pointed at, and cannot be switched on."""
    tab, _ = site
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    assert tab.js("document.querySelectorAll('#layer-list [data-view]').length") == 16 and tab.js("document.querySelectorAll('#plots-menu [data-plot]').length") == 13
    assert "Not recorded" not in tab.js("document.body.innerText") and tab.js("document.querySelector('[data-view=est]').ariaDisabled") == "true"
    tab.click('[data-view="est"]')
    assert "est" not in tab.js("new URLSearchParams(location.search).get('layers') ?? ''").split(",")
    tab.js("document.querySelector('[data-view=est]').dispatchEvent(new PointerEvent('pointerover', { bubbles: true }))")
    assert tab.js("tip.hidden ? '' : tip.textContent") == "Not available for this run"


def test_from_page_to_page(site):
    """The window stays and only its page changes. The next one is on the screen when it is whole, never before. The browser's permission for the sound is
    asked for once. Back leads to where one was."""
    tab, _ = site
    tab.go("settings.html#sec-wind", SETTINGS)
    tab.until("scrollY > 0")                                          # it goes where the address leads
    tab.js("document.dispatchEvent(new PointerEvent('pointerdown', { bubbles: true }))")
    assert tab.js("top !== self && top.replayAudio !== undefined")
    tab.js("top.mark = top.replayAudio; scrollTo(0, 900)")
    # A page that takes longer than LATE is shown while it loads, and says so: that is right on a slow computer
    tab.js("""top.eval("self.seen = []; self.asked = performance.now(); (function look() { const d = replayShell.page.contentDocument, state = d?.querySelector('[data-state]')?.dataset.state ?? 'loading', now = d?.title + ', ' + state;"
              + "if (seen.at(-1) !== now && !(state === 'loading' && performance.now() - asked > LATE)) seen.push(now); if (!self.enough) requestAnimationFrame(look); })()")""")
    for href, name in (("gallery.html", "Gallery"), ("references.html", "References")):
        tab.js("top.eval('self.asked = performance.now()')")
        tab.click(f"nav a[href='{href}']")
        tab.until(f"top.seen.at(-1) === '{name}, ready'")
    tab.js("top.enough = true")
    assert tab.js("top.seen") == ["Settings: every field of a scenario, ready", "Gallery, ready", "References, ready"]
    tab.js("top.history.go(-2)")
    tab.until(f"document.title.startsWith('Settings') && {SETTINGS} && scrollY === 900 && location.hash === '#sec-wind'")
    tab.js("top.history.forward()")
    tab.until(f"document.title === 'Gallery' && {GALLERY}")
    tab.click(".run .go")
    tab.until(FLIGHT)
    assert tab.js("top.replayAudio === top.mark && top.location.href === location.href && location.search.includes('&play=1') && top.document.title === document.title")
    assert tab.js("top.document.querySelectorAll('iframe').length") == 1


def test_change_one_setting_and_fly_it(site):
    tab, _ = site
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    tab.click("#facts-acts a")
    tab.until(f"{FLY} && document.getElementById('open-run') !== null")                              # this very flight is known
    tab.type("#f-seed", "5")
    tab.until("document.getElementById('yaml').value.includes('seed: 5')")
    tab.until(f"{FLY} && !document.getElementById('open-run')")
    tab.click("#run")
    tab.until("document.querySelector('#launch a.fly-it')?.href.includes('?r=simulate')", 60)
    assert "Held" in tab.js("launch.textContent")
    tab.click("#launch a.fly-it")
    tab.until(FLIGHT)
    assert "1 of 1 check met" in tab.js("facts.textContent")


def test_fly_ghosts(site):
    """Beside the button: how many. In the Experiment step: what makes them differ, chance or one setting. Counted when they are down, and watched
    together, with what changed. Starting over takes them back."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=all", FLY)
    tab.type("#yaml", tab.js(YAML) + "\nrise_t: 0.6\nclose_t: 0.6\nmeet_z: 0.3\nland_speed: 0.5\n")
    tab.until(f"{FLY} && {YAML}.includes('rise_t: 0.6') && !document.getElementById('open-run')")
    tab.click("#ghosts [data-step='1']")
    tab.until("launch.textContent.includes('Fly 8 ghosts') && location.search.includes('times=8')")
    tab.click("#ghosts-what")
    tab.until("document.querySelector('.step[aria-selected=true]').dataset.step === 'experiment' && document.getElementById('ghost-n').value === '8'")
    tab.click("[data-how='one']")
    tab.until("document.getElementById('ghosts-what').textContent.includes('0 to 0.6 m/s') && location.search.includes('vary=wind_sigma&values=0,0.6&chance=false')")
    tab.type("#ghost-name", "drone_mass")
    tab.type("#ghost-to", "heavy")
    tab.until("document.getElementById('ghost-err').textContent === 'The last value needs a number.' && document.getElementById('run').disabled")
    tab.type("#ghost-to", "0.12")                                                                     # kg, more than four motors lift
    tab.until("document.getElementById('ghost-err').textContent.startsWith('At 0.12 kg: the drone cannot lift itself') && document.getElementById('run').disabled")
    tab.type("#ghost-to", "0.056")
    tab.type("#ghost-n", "4")
    tab.until(f"{FLY} && launch.textContent.includes('Fly 4 ghosts')")
    tab.click("#run")
    tab.until("document.querySelector('#launch a.fly-it')?.href.includes('many.html?r=simulate')", 240)
    assert re.search(r"[1-3] of 4 held", tab.js("launch.textContent"))
    tab.click("#launch a.fly-it")
    tab.until(MANY)
    assert "goes from 0.013 to 0.056 kg, and nothing else changes" in tab.js("titles.textContent") and re.search(r"It holds up to 0\.0\d+ kg", tab.js("facts.textContent"))
    assert tab.js("document.querySelectorAll('.over2 circle').length") == 4
    tab.js("document.querySelector('.over2 circle').dispatchEvent(new MouseEvent('click', { bubbles: true }))")
    assert "0.013 kg" in tab.js("facts.textContent")
    tab.click("#open")                                                                                # flown again on its own, without what made it a batch
    tab.until(f"location.pathname === '/index.html' && {FLIGHT}", 60)
    assert tab.js("fetch(`api/run-scenario?id=${encodeURIComponent(new URLSearchParams(location.search).get('r'))}`).then((r) => r.json()).then((x) => x.settings.drone_mass)") == 0.013
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=mission&times=16", FLY)
    tab.click("#start-over")
    tab.until(f"{FLY} && document.getElementById('step-drone').getAttribute('aria-selected') === 'true' && document.getElementById('ghosts-n').value === '1' && !location.search.includes('times')")


def test_dropdowns_have_a_list_of_their_own(site):
    """It opens with a press or a key, finds what is typed, takes what is pressed, and Escape leaves everything as it was."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=experiment&times=8&vary=wind_sigma&values=0,1&chance=true", FLY)
    press = "document.getElementById('ghost-name').dispatchEvent(new MouseEvent('mousedown', { bubbles: true, cancelable: true }))"
    rows, value = "[...document.querySelectorAll('.list-row')].filter((x) => x.checkVisibility()).map((x) => x.querySelector('span').firstChild.textContent)", "document.getElementById('ghost-name').value"
    assert tab.js(press) is False                                                                    # the browser's own does not open
    assert tab.js("document.activeElement.className") == "list-find" and len(tab.js(rows)) == tab.js("document.getElementById('ghost-name').options.length") > 50
    tab.type(".list-find", "weight of drone")
    assert tab.js("document.querySelector('.list-none').textContent") == "Nothing matches."
    tab.type(".list-find", "how slow")
    assert tab.js(rows) == ["How slow may the motors be?"]
    tab.key("Enter")
    tab.until(f"{value} === '?motor_tau_rise' && location.search.includes('vary=motor_tau_rise') && document.activeElement.id === 'ghost-name'")
    tab.key("Enter")                                                                                 # by keys as well
    tab.until("document.querySelectorAll('.list').length === 1")
    tab.key("ArrowDown")
    tab.key("Escape")
    tab.until(f"!document.querySelector('.list') && {value} === '?motor_tau_rise' && document.activeElement.id === 'ghost-name'")


def step(tab, name):
    tab.js(f"document.getElementById('step-{name}').click()")
    assert tab.js("document.querySelector('.step[aria-selected=true]').dataset.step") == name


def test_look_up_a_setting(site):
    """The last step of the Fly page has every setting it offers, by group or by a word, and says the same as the Settings page, to which each leads."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=all", FLY)
    shown = "[...document.querySelectorAll('#sections .fld')].filter((e) => e.checkVisibility()).map((e) => e.dataset.name)"
    tab.click('[data-k="changed"]')
    assert "Nothing is changed" in tab.js("document.getElementById('all').innerText") and set(ui.placed()) == set(tab.js("[...document.querySelectorAll('#sections .fld')].map((e) => e.dataset.name)"))
    tab.click('[data-k="controller"]')
    assert set(tab.js(shown)) == {f.name for f in FIELDS if f.group == "controller" and f.level != "expert" and f.name != "hover_controller"}                          # that one is for a drone on its own
    tab.type("#find", "wind_tau")                                                                     # one for experts: its fold opens
    assert tab.js(shown) == ["wind_tau"]
    short = tab.js("(() => { const e = document.querySelector('[data-name=wind_tau]'); e.querySelector('.info').click(); return [e.querySelector('.fld-help').firstChild.textContent, e.querySelector('.def').textContent, e.querySelector('.fld-more').getAttribute('href')]; })()")
    tab.go(short[2], SETTINGS)
    full = tab.js("(() => { const e = document.querySelector('.named'); return [e.id, e.querySelector('header + div > p').textContent, e.querySelector('header b').textContent]; })()")
    assert full == ["wind_tau", short[0], "1.0 s"] and short[0] == BY_NAME["wind_tau"].help and short[1] == "usually 1"
    tab.go("settings.html?drone=holybro_x500_v2#drone_arm", SETTINGS)                                 # the numbers of another drone, each with where it is from
    assert tab.js("['drone_arm', 'box_size', 'meet_z'].map((n) => document.querySelector(`#${n} header b`).textContent).join('; ')") == "0.25 m; 0.6614, 0.6614, 0.2756 m; 1.0 m"
    assert "Half of the wheelbase" in tab.js("document.querySelector('#drone_arm .details').textContent") and "Holybro X500 V2" in tab.js("document.querySelector('#box_size header').textContent")


def test_every_setting_has_its_place(site):
    """The Settings page holds the whole registry with its details. Search, level and address each lead to what they name."""
    tab, _ = site
    tab.go("settings.html", SETTINGS)
    shown = "[...document.querySelectorAll('.setting')].filter((e) => e.checkVisibility()).map((e) => e.id)"
    assert sorted(tab.js(shown)) == sorted(f.name for f in FIELDS)
    text = tab.js("Object.fromEntries([...document.querySelectorAll('.setting')].map((e) => [e.id, e.textContent.replace(/\\s+/g, ' ')]))")
    plain = lambda t: " ".join(t.replace("`", "").replace("*", "").split())
    assert not [f.name for f in FIELDS if any(plain(t) not in plain(text[f.name]) for t in (f.help, f.source))]
    tab.type("#search", "wind ou")
    assert "wind_sigma" in tab.js(shown) and "size" not in tab.js(shown) and "q=wind+ou" in tab.js("location.search")
    assert tab.js("document.getElementById('numbers-of').checkVisibility()")                      # what chooses the drone is not one of the settings
    tab.click('[data-level="expert"]')
    assert set(tab.js(shown)) == {f.name for f in FIELDS if f.level == "expert" and all(w in " ".join([f.name, f.help, f.source]).lower() for w in ("wind", "ou"))}
    tab.js("location.hash = 'size'")                                                               # an address wins over the search
    tab.until("document.querySelector('.named')?.id === 'size' && document.getElementById('size').checkVisibility()")
    tab.js("location.hash = 'eq-wind-0'")
    tab.until("document.querySelector('.named')?.id === 'eq-wind-0' && document.querySelector('.named').checkVisibility() && document.querySelector('.named math') !== null")


def test_watch_a_video(site):
    """Eleven videos with their chapters, all in one window. A published one plays there, from the chapter that was pressed, and asks nothing of YouTube before."""
    tab, _ = site
    listed = json.loads((REPLAY / "videos.json").read_text())["videos"]
    assert {work for v in listed for _, work in v.get("works", [])} <= {w["id"] for t in references.topics() for w in t["works"]}
    assert len(listed) == 11 and all((REPLAY / "videos" / f"{i:02d}.webp").is_file() and v["chapters"][0][0] == 0 for i, v in enumerate(listed, 1))
    linked = {pair for p in (REPLAY.parents[2] / "docs").rglob("*.md") for pair in re.findall(r"\[([^]]+)\]\(https://youtu\.be/([\w-]+)\)", p.read_text())}
    assert linked == {(v["name"], v["youtube"]) for v in listed if v["youtube"]}                    # each has a document that it explains
    script = tab.do(tab.page.call("Page.addScriptToEvaluateOnNewDocument", source="""const real = fetch; window.fetch = (u, ...a) => real(u, ...a).then(async (r) => {
        if (!String(u).endsWith('videos.json')) return r; const d = await r.json(); d.videos.forEach((v, i) => { v.youtube = i === 7 ? 'abcdefghijk' : ''; }); return new Response(JSON.stringify(d)); });"""))
    try:
        tab.go("videos.html#downwash", VIDEOS)
        assert tab.js("document.querySelectorAll('#list a').length") == 11 and tab.js("document.querySelector('#says h2').textContent") == "Downwash"
        assert not tab.js("document.querySelector('iframe') || performance.getEntriesByType('resource').some((e) => /youtube|ytimg/.test(e.name))")
        tab.click('.chapters [data-from="48"]')
        assert tab.js("document.querySelector('#screen iframe').src").startswith("https://www.youtube-nocookie.com/embed/abcdefghijk?") and "start=48" in tab.js("document.querySelector('#screen iframe').src")
        assert tab.js("document.querySelectorAll('.chapters button').length") == len(listed[7]["chapters"]) and not tab.js("document.querySelector('#screen img')")       # its text stays beside it
        tab.click('#list a[href="#mixed-sizes"]')                                                   # not there yet: it says so, and its chapters are only text
        tab.until("document.querySelector('#says h2').textContent === 'Mixed sizes'")
        assert tab.js("document.querySelector('#screen .btn').disabled") and not tab.js("document.querySelector('.chapters button')")
        for size in ((1280, 600), (1366, 657), (1920, 947)):                                        # nothing lies below the window, whatever the video
            tab.do(tab.page.call("Emulation.setDeviceMetricsOverride", width=size[0], height=size[1], deviceScaleFactor=1, mobile=False))
            tab.until(f"innerHeight === {size[1]}")
            tab.do(asyncio.sleep(0.5))                                                              # Chrome passes the new height and the new font size on one after the other
            for v in listed:
                tab.js(f"location.hash = '{v['file']}'")
                tab.until(f"document.querySelector('#says h2').textContent === {json.dumps(v['name'])}")
                assert tab.js("document.documentElement.scrollHeight - innerHeight") <= 0, (size, v["file"])
    finally:
        tab.do(tab.page.call("Emulation.setDeviceMetricsOverride", width=WINDOW[0], height=WINDOW[1], deviceScaleFactor=1, mobile=False))
        tab.do(tab.page.call("Page.removeScriptToEvaluateOnNewDocument", identifier=script["identifier"]))


def test_the_bar_stays_in_sight(site):
    """The bar stands at the same place on every page. However far a long page has moved, it is there, and what an address leads to stands below it."""
    tab, _ = site
    places = {}
    for path, ready in (("", STORY), ("videos.html", VIDEOS), ("gallery.html", GALLERY), ("simulate.html?s=scenarios/box/pair.yaml", FLY), ("settings.html", SETTINGS), ("writing.html", WRITING),
                        ("references.html", REFERENCES), ("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT), ("many.html?r=runs/box-pair/together", MANY)):
        tab.go(path, ready)
        places[path] = tab.js("['.top nav a', '#theme'].flatMap((s) => { const b = document.querySelector(s).getBoundingClientRect(); return [Math.round(10 * b.x), Math.round(10 * b.y)]; })")
    assert len({tuple(p) for p in places.values()}) == 1, places
    for path, ready in (("", STORY), ("gallery.html", GALLERY), ("settings.html", SETTINGS), ("writing.html", WRITING), ("references.html", REFERENCES)):
        tab.go(path, ready)
        tab.js("scrollTo(0, 1e6)")
        tab.until("scrollY > 0 && document.querySelector('.top').hasAttribute('data-over')")
        assert tab.js("document.querySelector('.top nav').getBoundingClientRect().top") >= 0, path
    for path in ("settings.html#jet_length", "references.html#kiran2025"):
        tab.go(path, SETTINGS)
        tab.until("document.querySelector('.named') !== null && scrollY > 0")
        assert tab.js("document.querySelector('.named').getBoundingClientRect().top - document.querySelector('.find input').getBoundingClientRect().bottom") > 0, path


def test_look_at_what_was_written(site):
    """Every work hangs there with some of its pages, and a page opens the document there."""
    tab, _ = site
    listed = json.loads((REPLAY / "writing.json").read_text())
    sheets = [(w["file"], *s) for w in listed for s in w["sheets"] + w.get("parts", [])]
    assert all((REPLAY / "writing" / f"{w['file']}.pdf").read_bytes().startswith(b"%PDF") for w in listed)
    assert not [name for _, name, _, *size in sheets if Image.open(REPLAY / "writing" / name).size != tuple(size)]
    tab.go("writing.html", WRITING)
    assert tab.js("[...document.querySelectorAll('.sheet')].map((e) => e.getAttribute('href'))") == [f"writing/{file}.pdf" + (f"#page={page}" if page > 1 else "") for file, _, page, *_ in sheets]
    assert tab.js("(async () => (await fetch(document.querySelector('.sheet').href)).headers.get('Content-Type'))()") == "application/pdf"


def test_find_a_work_and_what_uses_it(site):
    """A source on the Settings page leads to its work, and the work names the settings that take something from it."""
    tab, _ = site
    tab.go("settings.html#jet_length", SETTINGS)
    assert tab.js("document.querySelector('.named a[href^=references]').getAttribute('href')") == "references.html#kiran2025"
    tab.go("references.html#kiran2025", REFERENCES)
    assert tab.js("document.querySelector('.named a[href=\"settings.html#jet_length\"]') !== null")
    works, shown = [w for t in references.topics() for w in t["works"]], "[...document.querySelectorAll('.work')].filter((e) => e.checkVisibility()).map((e) => e.id)"
    assert tab.js(shown) == [w["id"] for w in works] and int(tab.js("count.textContent")) == len(works)
    tab.type("#search", "saldana 2018")                                                             # he is Saldaña in the list
    assert tab.js(shown) == ["gabrich2018", "saldana2018"]
    tab.click('[data-show="used"]')
    assert tab.js(shown) == ["saldana2018"] and "show=used" in tab.js("location.search")


def test_rotors_have_as_many_warm_colours_as_cold_ones():
    """Five from standing still to hover, five from there to the limit of the motor, in both themes. The legend and the 3-D view read the same list."""
    scales = re.findall(r"--rpm: ([^;]+);", (REPLAY / "theme.css").read_text())
    assert len(scales) == 2 and all(len(set(re.findall(r"#[0-9a-f]{6}", s))) == 11 for s in scales)


NOW, SAID, YAML = "document.querySelector('.step[aria-selected=true] > span').textContent", "document.getElementById('simple').textContent", "document.getElementById('yaml').value"


def test_every_step_changes_the_run(site):
    """One path of six steps. What is picked on the left stands under the name of the step, on the right and in the run at once; the page itself stays."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml", FLY)
    tab.js("window.same = [document, document.getElementById('pv-canvas'), document.getElementById('steps')]")

    def pick(name, key, now, said, run, plan="true"):
        step(tab, name)
        tab.click(f"#board [data-k='{key}']")
        tab.until(f"{NOW}.includes({json.dumps(now)}) && {SAID}.replace(/\\s+/g, ' ').includes({json.dumps(said)})", 5)
        tab.until(f"{FLY} && {YAML}.includes({json.dumps(run)}) && ({plan})")
        assert tab.js(f"document.querySelector(\"#board [data-k='{key.strip('+')}']\").getAttribute('aria-pressed')") == "true"
    title = "document.getElementById('pv-what').textContent"
    pick("drone", "holybro_x500_v2", "Holybro X500 V2", "up to 4.8 kg", "drone: holybro_x500_v2", "document.getElementById('pv-facts').textContent.includes('Holybro X500 V2')")
    pick("structure", "scenarios/hex/pair.yaml", "Pair of hexagons", "with drones and cages", "cage: hex", f"{title} === 'Pair of hexagons'")
    pick("experiment", "on-its-own", "Every module on its own", "sends no messages", "controller: decentralised", "document.querySelector('.block[data-k=circle]') !== null")
    assert "drone: holybro_x500_v2" in tab.js(YAML) and "cage: hex" in tab.js(YAML)                       # an experiment keeps both
    pick("mission", "+fail", "with a failure and a circle", "Thrust kept", "failure: true", "document.querySelector('.block[data-k=fail]') !== null")
    pick("physics", "=ideal", "Ideal", "Air model", "realism: ideal", "document.getElementById('pv-facts').textContent.includes('ideal physics')")
    step(tab, "all")
    assert tab.js(NOW) == "2 changed"
    tab.click('[data-k="changed"]')
    assert tab.js("[...document.querySelectorAll('#sections .fld')].filter((e) => e.checkVisibility()).map((e) => e.dataset.name).join()") == "failure,realism"
    tab.click("[data-name=realism] .reset")
    tab.until(f"{FLY} && !{YAML}.includes('realism')")
    step(tab, "experiment")
    tab.click('[data-k="dock-and-land"]')                                                                 # it takes its own settings back, and what was changed by hand stays
    tab.until(f"{FLY} && !{YAML}.includes('controller') && !{YAML}.includes('circle')")
    assert "failure: true" in tab.js(YAML)
    assert tab.js("same[0] === document && same[1] === document.getElementById('pv-canvas') && same[2] === document.getElementById('steps') && location.search.endsWith('step=experiment')")
    before = tab.js(YAML)
    tab.until(f"JSON.parse(localStorage.getItem('fly-last'))?.yaml === {YAML}")                           # the browser keeps it once the server has answered everything
    tab.go("simulate.html?step=mission", FLY)                                                             # it survives another visit, and is whole with the first picture: nothing is asked for before it
    assert tab.js(YAML) == before and "Holybro" in tab.js("document.getElementById('step-drone').textContent") and tab.js(SAID) != ""
    assert tab.js("performance.getEntriesByType('resource').filter((e) => /api\\/(fields|scenarios|experiments|drones|parse)/.test(e.name)).length") == 0
    for name in ("physics", "all", "drone", "experiment", "structure"):                                   # and nothing moves after it, nor when the step changes
        step(tab, name)
        tab.do(asyncio.sleep(0.05))
    moved = tab.js("moved()")
    assert sum(value for _, value, _ in moved) < 0.02, moved
    tab.click("#start-over")
    tab.until(f"{FLY} && {YAML} === ''")
    tab.click("#note button")
    tab.until(f"{FLY} && {YAML} === {json.dumps(before)}")


def test_a_run_that_an_older_version_kept(site):
    """The browser keeps the last run, with what was known of its drone. After an update that may lack what the page shows today: then the server is asked."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&drone=holybro_x500_v2", FLY)
    tab.until(f"JSON.parse(localStorage.getItem('fly-last'))?.yaml === {YAML} && {YAML}.includes('holybro')")
    tab.js("(() => { const k = JSON.parse(localStorage.getItem('fly-last')); k.version = '1.9.0'; delete k.drone.core; localStorage.setItem('fly-last', JSON.stringify(k)); })()")
    tab.go("simulate.html?step=drone", FLY)
    assert tab.js(NOW) == "Holybro X500 V2" and "How sure the numbers are" in tab.js(SAID)


def test_make_a_drone_from_parts(site):
    """A frame brings a set that flies. With a name it is a drone of one's own, and flies; the numbers changed on its sheet can be saved too."""
    tab, root = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml", FLY)
    tab.click('[data-k="+parts"]')
    tab.until("document.querySelector('#d-out .dfacts') !== null")
    choose = lambda part, value: tab.js(f"(() => {{ const e = document.getElementById('p-{part}'); e.value = '{value}'; e.dispatchEvent(new Event('change', {{ bubbles: true }})); }})()")
    choose("motor", "bitcraze-7x16")
    tab.until("document.querySelector('#d-out [role=alert]')?.textContent.includes('cannot lift itself')")
    choose("frame", "dji-f450")
    tab.until("document.querySelector('#d-out .dfacts')?.textContent.includes('times its weight')")
    tab.click("[data-use]")
    assert tab.js("document.getElementById('d-err').textContent") == "Give it a name." and tab.js("document.activeElement.id") == "d-name"
    tab.type("#d-name", "My F450")
    tab.click("[data-use]")
    tab.until(f"{FLY} && {YAML}.includes('drone: my-f450') && {NOW} === 'My F450'")
    assert (root / "my_drones/my-f450.yaml").is_file() and tab.js("document.querySelector('#board [data-k=my-f450]').getAttribute('aria-pressed')") == "true"
    tab.type("#simple [data-name=drone_mass] input", "1.4")                                               # a setting of this run
    tab.until(f"{YAML}.includes('drone_mass: 1.4') && document.querySelector('.dfacts').textContent.includes('1.4\u00a0kg')")
    tab.click("[data-save]")
    tab.click("[data-use]")
    tab.until("document.querySelector('[data-force]') !== null")                                          # the name is taken: over it only when asked to
    tab.click("[data-force]")
    tab.until(f"{FLY} && !{YAML}.includes('drone_mass')")
    assert "value: 1.4" in (root / "my_drones/my-f450.yaml").read_text()
    tab.click("[data-delete]")
    tab.click(".ask [value=no]")                                                                          # kept, when asked
    tab.until("document.querySelector('.ask') === null && document.querySelector('[data-delete]') !== null")
    tab.click("[data-delete]")
    tab.click(".ask [value=yes]")                                                                            # and gone again: the Crazyflie flies
    tab.until(f"{FLY} && {NOW} === 'Crazyflie 2.x' && document.querySelector('#board [data-k=my-f450]') === null")
    assert not (root / "my_drones/my-f450.yaml").exists() and len(list((root / "my_drones/.trash").iterdir())) == 1


def test_make_an_experiment_and_a_path(site):
    """What was changed becomes an experiment that flies with every structure. A path starts from a ready one, and its points can be moved without a pointer."""
    tab, root = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=mission", FLY)
    tab.click('[data-k="+path"]')
    tab.until(f"{FLY} && document.querySelectorAll('.points li').length === 4 && {YAML}.includes('waypoints: [[1.0, 0.0, 1.0], [1.0, 1.0, 1.0]')")
    tab.click('.points li:nth-child(1) [data-move="1"]')
    assert tab.js("document.activeElement.dataset.move") == "1"                                           # the focus goes with the point
    tab.until(f"{YAML}.includes('waypoints: [[1.0, 1.0, 1.0], [1.0, 0.0, 1.0]')")
    step(tab, "experiment")
    tab.click('[data-k="+new"]')
    tab.click("#exp-over")
    tab.type("#exp-find", "speed on the path")
    assert tab.js("(() => { const b = document.querySelector('[data-add=path_speed]'); document.getElementById('exp-find').dispatchEvent(new Event('change', { bubbles: true })); return b.isConnected; })()")                                        # the search is left while a found setting is pressed: it stays where it is
    tab.click('[data-add="path_speed"]')
    tab.type("#simple [data-name=path_speed] input", "0.3")
    tab.type("#exp-title", "Slow corners")
    tab.until(f"{YAML}.includes('path_speed: 0.3')")
    tab.click("[data-save]")
    tab.until(f"{NOW} === 'Slow corners' && document.getElementById('step-all').textContent.includes('None changed')")
    assert experiments.read("slow-corners") == {"waypoints": [1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 0, 1], "path_speed": 0.3}
    step(tab, "structure")
    tab.click('[data-k="scenarios/tetra/4.yaml"]')
    tab.until(f"{FLY} && {YAML}.includes('cage: tetra') && {YAML}.includes('path_speed: 0.3')")
    step(tab, "experiment")
    tab.click("[data-delete]")
    tab.click(".ask [value=no]")                                                                          # kept, when asked
    tab.until("document.querySelector('.ask') === null && document.querySelector('[data-delete]') !== null")
    tab.click("[data-delete]")
    tab.click(".ask [value=yes]")
    tab.until(f"{NOW} === 'Dock, hover and land' && document.querySelector('#board [data-k=slow-corners]') === null && !{YAML}.includes('path_speed')")


def test_build_the_cage_from_another_material(site):
    """A material of your own starts with the numbers of the one before it; a named one brings its own, so none are written."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=structure", FLY)
    has = lambda *words: " && ".join(f"{YAML}.includes('{w}')" for w in words)
    tab.click('#simple [data-v="petg"]')
    tab.until(has("cage_material: petg"))
    tab.click('#simple [data-v="custom"]')
    tab.until(has("cage_material: custom", "cage_density: 1270", "elastic_young:", "elastic_shear:", "elastic_damping: 0.005"))
    tab.until(FLY)
    tab.click('#simple [data-v="carbon"]')
    tab.until(has("cage_material: carbon"))
    assert not tab.js(f"/cage_density|elastic_/.test({YAML})")
    tab.until(FLY)


def test_engines_switch_one_by_one(site):
    """Any set of physics engines, at least one. One that cannot run here is refused, with the reason next to it."""
    tab, _ = site
    tab.go("simulate.html?s=scenarios/box/pair.yaml&step=physics", FLY)
    tab.click('[data-k="engine"]')
    chosen = "[...document.querySelectorAll('[data-widget=engines] .seg [aria-pressed=true]')].map((x) => x.dataset.v).join()"
    assert tab.js(chosen) == "mujoco"
    tab.click("[data-widget=engines] [data-v=mujoco]")
    assert "One physics engine has to fly" in tab.js("[...document.querySelectorAll('.refusal')].at(-1).textContent") and tab.js(chosen) == "mujoco"
    for engine in ("pybullet", "isaac"):
        tab.click(f"[data-widget=engines] [data-v={engine}]")
        if sims.missing(engine):
            assert "is not installed on this computer" in tab.js("[...document.querySelectorAll('.refusal')].at(-1).textContent")
        assert (engine in tab.js(chosen)) == (not sims.missing(engine))


def test_share_a_view(site):
    tab, _ = site
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    tab.click('[data-cam="top"]')
    tab.js("window.replay.seek(0.3)")
    tab.click('#facts-acts [data-act="repeat"]')
    tab.click('#repeat [data-act="link"]')
    link = tab.until("window.copied")
    tab.go(link.removeprefix(tab.url), FLIGHT)
    assert tab.js("clock.textContent") == "0.3 s"
    assert tab.js("""document.querySelector('[data-cam="top"]').getAttribute('aria-pressed')""") == "true"


@pytest.mark.parametrize("page", ["gallery", "flight"])
def test_repeat_a_run(site, page):
    """The copied command asks exactly the run's question; a run that no longer holds says so, and why."""
    tab, root = site
    for name, holds in (("mujoco-ideal", True), ("older", False)):
        if page == "gallery":
            tab.go("gallery.html", GALLERY)
            tab.js(f"[...document.querySelectorAll('.run')].find((x) => x.run.id === 'runs/hover-box/{name}').querySelector('[data-act=repeat]').click()")
        else:
            tab.go(f"index.html?r=runs/hover-box/{name}", FLIGHT)
            tab.click('#facts-acts [data-act="repeat"]')
        tab.click('#repeat [data-act="command"]')
        words = shlex.split(tab.until("window.copied"))
        assert words[:2] == ["python", "simulate.py"]
        made = json.loads((root / "runs/hover-box" / name / "summary.json").read_text())["provenance"]
        assert results.settings(load(words[2:])) == made["settings"]
        text = tab.js("document.querySelector('#repeat').textContent")
        assert ("This result still holds" in text) == holds
        assert ("This result no longer holds" in text and "sims/base.py changed" in text) == (not holds)
        assert "hover_duration: 0.5" in text                             # the settings, to read and to save
        assert tab.js("""document.querySelector('#repeat [data-act="save"]') !== null""")


def test_keyboard_alone(site):
    tab, _ = site
    tab.go("gallery.html", GALLERY)
    tab.key("/")
    tab.until("document.activeElement.id === 'search'")
    tab.js("(window.good = [...document.querySelectorAll('.run')].find((e) => e.run.id === 'runs/hover-box/mujoco-ideal')).querySelector('[data-act=pick]').focus()")
    tab.key("Enter", "\r")
    tab.until("!tray.hidden")
    tab.js("good.querySelector('[data-act=repeat]').focus()")
    tab.key("Enter", "\r")
    tab.until("document.activeElement.dataset.act === 'command'")         # the sheet opens on its main action
    tab.key("Escape")
    tab.until("!document.querySelector('#repeat') && document.activeElement.dataset.act === 'repeat'")
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    tab.key(" ", " ")
    tab.until("window.document.getElementById('app').dataset.playing === 'true'")
    tab.go("simulate.html?s=scenarios/box/pair.yaml", FLY)                                               # the steps are one stop of the Tab key, and the arrows go along them
    tab.js("document.getElementById('step-drone').focus()")
    tab.key("ArrowRight")
    tab.key("ArrowRight")
    assert tab.js("document.activeElement.id + document.getElementById('pick-title').textContent") == "step-experimentPick an experiment"
    assert tab.js("[...document.querySelectorAll('.step')].map((b) => b.tabIndex).join()") == "-1,-1,0,-1,-1,-1"
    tab.js("document.querySelector('#board [data-k=circle]').focus()")
    tab.key("Enter", "\r")
    tab.until(f"{FLY} && document.querySelector('.block[data-k=circle]') !== null")
    assert tab.js("document.activeElement.dataset.k") == "circle"                                         # the list was drawn again around the focus


def test_sound_can_be_turned_off_for_good(site):
    tab, _ = site
    pressed = "document.getElementById('sound').getAttribute('aria-pressed')"
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    assert tab.js(pressed) == "true"
    tab.key("m", "m")
    tab.until(f"{pressed} === 'false'")
    tab.go("gallery.html", GALLERY)
    assert tab.js(pressed) == "false"
    tab.type("#volume", "40")                                             # moving the slider turns it on again
    assert tab.js(pressed) == "true"
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    assert tab.js("document.getElementById('volume').value") == "40"
    kinds = "[...document.querySelectorAll('[data-sound]')].map((x) => x.getAttribute('aria-pressed')).join()"
    assert tab.js(kinds) == "true,true,true,true"
    tab.click('[data-sound="air"]')
    tab.go("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT)
    assert tab.js(kinds) == "true,false,true,true"


def test_move_the_view(site):
    """The view can be moved away from the structure, stays there while the flight goes on, and Follow brings it back."""
    tab, _ = site
    tab.go("index.html?r=runs/hover-box/mujoco-ideal&t=0.2", FLIGHT)
    away = "import('./scene.js').then((m) => m.controls.target.x)"
    home = tab.js(away)
    tab.key("h", "h")
    tab.key("ArrowRight")
    tab.until(f"{away}.then((x) => Math.abs(x - {home}) > 0.01)")
    moved = tab.js(away)
    tab.js("window.replay.seek(0.4)")
    assert abs(tab.js(away) - moved) < 0.01
    tab.click('[data-cam="follow"]')
    tab.until(f"{away}.then((x) => Math.abs(x - {home}) < 0.01)")


def test_pick_one_of_many_flights(site):
    """From the gallery to all flights at once, and to one of them: in the picture, in the address and in words."""
    tab, _ = site
    tab.go("gallery.html", GALLERY)
    tab.type("#search", "together")
    assert tab.js("document.querySelectorAll('.run').length") == 1 and "5 flights in one picture" in tab.js("list.textContent") and "5 of 5 held" in tab.js("list.textContent")
    tab.until("document.querySelector('.run canvas') !== null")
    tab.click(".run .go")
    tab.until(MANY)
    assert "5 of 5 held" in tab.js("facts.textContent") and tab.js("document.querySelectorAll('#sheet button').length") == 5
    tab.js("(() => { count.value = 2; count.dispatchEvent(new Event('input')); count.dispatchEvent(new Event('change')); })()")
    assert tab.js("document.querySelectorAll('#sheet [data-hidden]').length") == 3
    tab.click('#sheet [data-f="1"]')
    assert tab.js("location.search").endswith("&pick=1") and "Seed 1" in tab.js("facts.textContent")
    tab.click('[data-k="off"]')
    assert tab.js("document.querySelector('#colours [aria-pressed=true]').textContent") == "Worst error"
    tab.key("Escape")
    tab.until("!location.search.includes('pick')")
    assert "5 of 5 held" in tab.js("facts.textContent")


@pytest.mark.parametrize("path, ready", [("", STORY), ("gallery.html", GALLERY), ("index.html?r=runs/hover-box/mujoco-ideal", FLIGHT),
                                         ("simulate.html?s=scenarios/box/pair.yaml", FLY), ("many.html?r=runs/box-pair/together", MANY),
                                         ("videos.html", VIDEOS), ("settings.html", SETTINGS), ("writing.html", WRITING), ("references.html", REFERENCES)])
def test_page_is_sound(site, path, ready):
    """No error, no missing file, no path of this computer, a name on every control, and no sideways scrolling on a phone."""
    tab, root = site
    tab.go(path, ready)
    assert tab.js("wrong") == []
    assert tab.js("[...document.querySelectorAll('nav[aria-label=Pages] a')].map((x) => x.textContent)") == ["The story", "Videos", "Gallery", "Fly", "Settings", "Writing", "References"]
    assert str(root) not in tab.js("document.body.innerText")
    nameless = """[...document.querySelectorAll('button, a, input, select, textarea, [role=radiogroup], [tabindex]')].filter((e) => e.checkVisibility()
        && !(e.getAttribute('aria-label') || e.getAttribute('aria-labelledby') || e.labels?.length || e.textContent.trim() || e.querySelector('img')?.alt)).map((e) => e.outerHTML.slice(0, 90))"""
    assert tab.js(nameless) == []
    tab.do(tab.page.call("Emulation.setDeviceMetricsOverride", width=390, height=844, deviceScaleFactor=1, mobile=False))
    try:
        tab.until("innerWidth === 390 && document.documentElement.scrollWidth === 390", 5)
    finally:
        tab.do(tab.page.call("Emulation.setDeviceMetricsOverride", width=WINDOW[0], height=WINDOW[1], deviceScaleFactor=1, mobile=False))
