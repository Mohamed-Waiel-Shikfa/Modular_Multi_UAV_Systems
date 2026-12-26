"""The flights that come with the simulator: what the gallery shows before anybody has flown, and what the story tells (viz/story.py).

They are at most MOST, and each is there for a reason that no other one has: `why` says it. Edit the list here. A flight is a scenario and
what was asked of it, so anybody can fly it again; `many` flies it that often at once (task: batch), with `vary` as the setting that changes. Its
recording lies packed (viz/packed.py) in viz/replay/gallery/<name>/, beside its results and its settings, without anything about the computer that
flew it.

After a change of the list, of the physics or of a drone:

    python -m modular_uav.viz.chosen                    # which are missing, or were flown with older code
    python -m modular_uav.viz.chosen fly [NAME ...]     # fly those, or the named ones, and pack them. --at_once 3, --cluster true for many flights
    python -m modular_uav.viz.chosen take NAME FOLDER   # pack a recording that is there already
"""
import argparse
import json
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

from modular_uav.utils import results
from modular_uav.viz import gallery, many, packed

ROOT = Path(__file__).resolve().parents[2]
FOLDER, PREFIX, MOST = ROOT / "modular_uav/viz/replay/gallery", "@gallery", 24                    # PREFIX: of their ids on the pages

CHOSEN = [
    # what the story tells of
    dict(name="nineteen", scenario="hex/7", settings=dict(size=3, seed=1), why="The whole idea: a hexagon in the middle, and two rings close around it."),
    dict(name="pair", scenario="box/pair", why="The smallest docking, and the quickest flight to try something with."),
    dict(name="circle", scenario="box/3x3", settings=dict(circle=True), why="The sample mission: nine docked modules fly two laps."),
    dict(name="six-shapes", scenario="world/zoo", settings=dict(realism="ideal", circle=False, include_order="in_turn"), why="Every kind of cage, one structure after the other."),
    dict(name="three-fail", scenario="box/3x3", settings=dict(failure=True), why="A failure that the other modules catch."),
    dict(name="four-fail", scenario="tetra/recursive", settings=dict(failure=True), why="The same failure in a pyramid, which hardly takes notice."),
    dict(name="same-256", scenario="hex/7", settings=dict(size=3), many=256, why="How often it holds when gusts and noise differ."),
    dict(name="three-layers", scenario="dodeca/tetradeca", why="The jets of the upper modules push the lower ones away."),
    dict(name="no-air", scenario="showcase/tetradeca-no-aero", settings=dict(circle=True), why="The counter-check: without the jets the same stack flies."),
    dict(name="mixed-sizes", scenario="tiling/rhombitri", why="Large modules blow across small ones."),
    dict(name="no-position", scenario="showcase/pair-positioning-off", why="Two modules that trust only their own motion sensor part for good."),
    dict(name="slow-motors", scenario="showcase/box3x3-no-lag-comp", settings=dict(failure=True), why="What happens when the controller ignores that motors need time."),
    dict(name="bare-drone", scenario="showcase/upstream-hover", settings=dict(realism="ideal"), why="What the inherited simulator was made for."),
    dict(name="thrown-out", scenario="showcase/box3x3-upstream-downwash", settings=dict(realism="ideal", sim="pybullet"), why="The published force of the air has no limit at the same height."),
    dict(name="blown-up", scenario="showcase/box3x3-upstream-downwash", settings=dict(realism="ideal", sim="mujoco"), why="The same formula in the other engine: the numbers blow up."),
    dict(name="first-limit", scenario="box/3x3", settings=dict(realism="ideal"), why="The first patch of that formula."),
    # and what it leaves out
    dict(name="no-leader", scenario="showcase/box3x3-decentralised", why="Every module steers by its own estimate, without messages, and they still fly the laps."),
    dict(name="stock-controller", scenario="showcase/hover-stock-pid", why="The published controller, made for a bare drone, cannot hold a drone in a cage."),
    dict(name="mixed-no-air", scenario="showcase/rhombitri-no-aero", why="The mixed tiling fails without the jets as well, so they are not its only trouble."),
    dict(name="six-at-once", scenario="world/zoo", settings=dict(realism="ideal", circle=True), why="Fifty-one modules in the air at the same time, all on a circle."),
    dict(name="sixty-four", scenario="box/3x3", settings=dict(size=8), why="The largest square: 112 joints close in the same moment."),
    dict(name="outdoors", scenario="tetra/10", settings=dict(drone="holybro_x500_v2", wind="dryden"), why="Another drone: ten of 1.5 kg in the wind of a breezy day."),
    dict(name="path", scenario="triangle/face6", experiment="path", why="Another mission: four points, with corners and a climb."),
    dict(name="drafts", scenario="box/3x3", many=64, vary=dict(name="wind_sigma", values=[0, 0.6], chance=False), why="How much a structure can take: 64 flights, each in stronger drafts."),
]
FLIGHTS = {f["name"]: f for f in CHOSEN}


# ------------------------------------------------------------------ asking for one of them
def asked(flight):
    """{setting: value} on top of the scenario file."""
    out = dict(flight.get("settings", {}))
    if n := flight.get("many"):
        out |= dict(task="batch", batch_flights=n, batch_record=n)
        if vary := flight.get("vary"):
            out |= dict(batch_vary=vary["name"], batch_values=vary["values"], batch_chance=vary["chance"])
    return out


def words(flight):
    experiment = ["--experiment", flight["experiment"]] if "experiment" in flight else []
    return ["--scenario", f"scenarios/{flight['scenario']}.yaml", *experiment, *results.flags(asked(flight))]


def command(flight):
    return " ".join(["python simulate.py", *words(flight)])


def here(name):
    """Its folder, when the recording is there."""
    folder = FOLDER / name
    return folder if (folder / "summary.json").is_file() and (packed.there(folder) or packed.there(folder, many.FILES[1])) else None


def listed():
    """([entry], {id: folder}) of those that are there: what the gallery says of any run (viz/gallery.py, viz/many.py), at the time when it was flown.
    `shipped`: it belongs to the simulator, so the pages do not offer to delete it."""
    if not FOLDER.is_dir():
        return [], {}
    entries, where = [], {}
    for e in (*gallery.index([FOLDER])[0], *many.index([FOLDER])[0]):
        if (name := e["id"]) in FLIGHTS:
            rid, made = f"{PREFIX}/{name}", (results.read_summary(FOLDER / name) or {}).get("provenance") or {}
            flown = datetime.fromisoformat(made["finished"]).timestamp() if made.get("finished") else e["mtime"]
            entries.append(dict(e, id=rid, folder=str(FOLDER / name), url=f"g/{rid}/", shipped=True, mtime=flown))
            where[rid] = FOLDER / name
    return entries, where


# ------------------------------------------------------------------ making them
PRIVATE = {"output_folder", "summary_json", "simulate_dir", "replay_dir", "replay_video", "flights_folder"}         # where a run went on somebody's computer


def take(name, folder):
    """Pack a recording into gallery/<name>/. -> the size of all its files."""
    folder, out = Path(folder), FOLDER / name
    summary = json.loads((folder / "summary.json").read_text())
    made = summary["provenance"]
    state, why = results.status(folder)
    if state != "current":
        print(f"{name}: flown with older code: {'; '.join(why[:3])}")
    if out.is_dir():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    summary = {k: v for k, v in summary.items() if k not in ("realism_fields", "wall_s")}
    summary["provenance"] = {k: v for k, v in made.items() if k != "commit"}
    (out / "summary.json").write_text(json.dumps(summary, separators=(",", ":")) + "\n")
    kind = "flights.json" if (folder / "flights.json").is_file() else "replay.json"
    man = json.loads((folder / kind).read_text())
    man.pop("device", None)                                  # on which computer or card is nobody's business
    if "fields" in man:
        man["fields"] = {k: v for k, v in man["fields"].items() if k not in PRIVATE and not k.startswith("cluster")}
    (out / kind).write_text(json.dumps(man, separators=(",", ":")) + "\n")
    (out / "scenario.yaml").write_text((folder / "scenario.yaml").read_text())
    packed.pack(folder, out)
    return sum(p.stat().st_size for p in out.iterdir())


def behind():
    """{name: why} of those that are missing or no longer hold."""
    out = {}
    for name in FLIGHTS:
        folder = here(name)
        state, why = results.status(folder) if folder else ("missing", ["not recorded"])
        if state != "current":
            out[name] = "; ".join(why[:3])
    return out


def fly(name, more=()):
    """Fly one of them and pack it. -> a line that says how it went."""
    folder, t = ROOT / results.RESULTS / ".new" / name, time.time()
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "stdout.log", "w") as log:
        code = subprocess.run([sys.executable, "simulate.py", *words(FLIGHTS[name]), "--output_folder", str(folder), *more], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
    if not (folder / "summary.json").is_file():
        return f"{name}: no recording, exit code {code}: {(folder / 'stdout.log').read_text().strip().splitlines()[-1:]}"
    size = take(name, folder)
    shutil.rmtree(folder)
    return f"{name}: {size / 1e6:.1f} MB, {time.time() - t:.0f} s"


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("do", nargs="?", choices=("list", "fly", "take"), default="list")
    p.add_argument("names", nargs="*")
    p.add_argument("--at_once", type=int, default=2, help="flights at a time")
    a, more = p.parse_known_args(argv)
    if a.do == "take":
        return print(f"{a.names[0]}: {take(*a.names) / 1e6:.1f} MB")
    if unknown := set(a.names) - set(FLIGHTS):
        raise SystemExit(f"no such flight: {', '.join(sorted(unknown))}")
    for gone in {f.name for f in FOLDER.glob("*") if f.is_dir()} - set(FLIGHTS):
        print(f"{gone}: in gallery/, but not on the list")
    todo = {n: "asked for" for n in a.names} or behind()
    if a.do == "list":
        for name, why in todo.items():
            print(f"{name}: {why}\n    {command(FLIGHTS[name])}")
        size = sum(f.stat().st_size for f in FOLDER.rglob("*") if f.is_file())
        return print(f"{len(FLIGHTS) - len(todo)} of {len(FLIGHTS)} are there and hold, {size / 1e6:.0f} MB")
    with ThreadPoolExecutor(a.at_once) as pool:
        for line in pool.map(lambda n: fly(n, more), todo):
            print(line, flush=True)


if __name__ == "__main__":
    main()
