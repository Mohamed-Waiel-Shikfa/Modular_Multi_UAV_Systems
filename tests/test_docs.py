"""The documents say what is there: every command loads, every file, setting and link exists, and the numbers are those of the code
and of the accepted results. Nothing flies here."""
import functools
import json
import re
import shlex
import shutil
from importlib.util import find_spec
from pathlib import Path

import pytest

from modular_uav import __version__
from modular_uav.config import load
from modular_uav.config.fields import BY_NAME, EFFECTS, FIELDS, ConfigError
from modular_uav.config.loader import convert
from modular_uav.tasks import ablation, gate

ROOT = Path(__file__).resolve().parents[1]
DOCS = [ROOT / "README.md", ROOT / "CONTRIBUTING.md", *sorted((ROOT / "docs").rglob("*.md")), *sorted((ROOT / ".github").rglob("*.md"))]
name_of = lambda p: str(p.relative_to(ROOT))                                                             # noqa: E731
each_document = pytest.mark.parametrize("path", DOCS, ids=name_of)
ENDINGS = "py|js|html|css|yaml|json|md|toml|txt|cpp|png|bin|npy"
CAGES = "box|tetra|triangle|hex|dodeca|tiling|world|hover|physics|realism|showcase"


@functools.cache
def text(path):
    return path.read_text(encoding="utf-8")


@functools.cache
def code():
    """Everything that a document may name without its being a setting or a file: the source, as one text."""
    kinds = {".py", ".js", ".cpp", ".html", ".css", ".yaml", ".json", ".toml"}
    files = [p for d in ("modular_uav", "tests", "scenarios") for p in (ROOT / d).rglob("*") if p.suffix in kinds and not {"vendor", "gallery"} & set(p.parts)]
    return "\n".join(text(p) for p in [*files, ROOT / "pyproject.toml"] if p != Path(__file__).resolve())


@functools.cache
def file_names():
    return {p.name for d in ("modular_uav", "tests", "scenarios", "docs", ".github") for p in (ROOT / d).rglob("*")} | {p.name for p in ROOT.iterdir()}


def quoted(path):
    """What stands between single backticks, outside of code blocks."""
    return re.findall(r"(?<!`)`([^`\n]+)`(?!`)", re.sub(r"```.*?```", "", text(path), flags=re.S))


# ------------------------------------------------------------------ commands
def commands(path):
    """The words of every `python simulate.py ...`, and of every `python -m ...`, that can be typed as it stands."""
    for m in re.finditer(r"python (simulate\.py|-m [\w.]+)([^\n`|]*)", re.sub(r"\\\n\s*", " ", text(path))):
        words = re.sub(r"\s#.*$", "", m[2]).strip()
        if not re.search(r"<\w+>|\.\.\.|\b(FILE|GROUP|WORD|NAME)\b", words):
            yield m[1], shlex.split(words)


@each_document
def test_every_command_loads(path, tmp_path, capsys):
    """Without flying. A file of the reader's own is the example that the document gives, or a copy of the default drone."""
    for block in re.findall(r"```yaml\n(.*?)```", text(path), re.S):
        if m := re.match(r"# ([\w/-]+):", block):
            (tmp_path / f"{m[1]}.yaml").parent.mkdir(parents=True, exist_ok=True)
            (tmp_path / f"{m[1]}.yaml").write_text(block)
    wrong = []
    for program, words in commands(path):
        if program != "simulate.py":
            module, tests = program.removeprefix("-m "), [w.split("::")[0] for w in words if w.startswith("tests/")]
            wrong += [module] * (not find_spec(module)) + [t for t in tests if not (ROOT / t).is_file()]
            continue
        for i, w in enumerate(words):
            if w.endswith(".yaml") and "*" not in w and not (ROOT / w).is_file():
                if words[i - 1] == "--drone":
                    shutil.copy(ROOT / "modular_uav/drones/crazyflie.yaml", tmp_path / w)
                words[i] = str(tmp_path / w)
        try:
            load(words)
        except SystemExit as stop:
            if stop.code not in (0, None):                  # 0: the help
                wrong.append(f"{shlex.join(words)}: {stop.code}")
    capsys.readouterr()
    assert not wrong


# ------------------------------------------------------------------ files, settings, links
def found(path, name):
    """A file or folder that a document names: from the top, from its own folder, or from a folder of the package."""
    if name.startswith(("results/", "~", "mine/", "my_drones/", "my_experiments/")) or name.startswith(".") and name.strip("/") in code():       # what a run or the reader writes
        return True
    homes = [ROOT, path.parent, ROOT / "docs", ROOT / "docs/dev", ROOT / "scenarios",
             *(ROOT / "modular_uav" / d for d in ("", "viz", "viz/replay", "physics", "physics/cfd"))]
    return any(next(h.glob(name.rstrip("/")), None) if "*" in name else (h / name).exists() for h in homes)


@each_document
def test_every_file_that_is_named_exists(path):
    """With a folder it has to be there. A bare name may also be a file that the code writes, such as gate.md."""
    wrong = []
    for q in quoted(path):
        if re.fullmatch(rf"({CAGES})/[\w*-]+", q):           # a scenario by its short name
            wrong += [q] * (not list((ROOT / "scenarios").glob(f"{q}.yaml")))
        elif re.fullmatch(r"[\w.*-]+(/[\w.*-]+)*/", q) or re.fullmatch(rf"[\w.*-]+(/[\w.*-]+)+\.({ENDINGS})", q):
            wrong += [q] * (not found(path, q))
        elif re.fullmatch(rf"[\w-]+\.({ENDINGS})", q) and q not in file_names():
            wrong += [q] * (q not in code() and Path(q).stem not in code())
    assert not wrong


@each_document
def test_every_setting_that_is_named_exists(path):
    """`name`, `name: value` and `--name value`, with a value that the setting takes. Other names with an underscore stand in the code."""
    wrong = []
    for q in (word if word.count('"') % 2 == 0 else word.strip('"') for q in quoted(path) for word in re.split(r"\s+(?=--)", q)):
        m = re.fullmatch(r"(--)([a-z]\w*)(?: (.+))?|()([a-z]\w*)(?:: (.+))?", q)
        if not m:
            continue
        flag, name, value = m.groups()[:3] if m[1] else m.groups()[3:]
        if name in BY_NAME and value and "..." not in value and not value.startswith(("[", "<")):
            words = shlex.split(value)
            try:
                convert(BY_NAME[name], words if BY_NAME[name].kind == "list" else words[0], "")
            except ConfigError as e:
                wrong.append(str(e))
        elif name not in BY_NAME and (flag or "_" in name) and name not in ("help", "print_config", "scenario", "network", "ipc"):      # the last two: docker's
            wrong += [q] * (not re.search(rf"\b{name}" + r"\b" * (not name.endswith("_")), code()))
    assert not wrong


def anchors(path):
    """The addresses that GitHub gives the headings of a document."""
    out = set()
    for title in re.findall(r"^#+ (.+?)\s*$", re.sub(r"```.*?```", "", text(path), flags=re.S), re.M):
        plain = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", title).lower()
        slug = base = re.sub(r"[^\w\- ]", "", plain).replace(" ", "-")
        n = 0
        while slug in out:
            n += 1
            slug = f"{base}-{n}"
        out.add(slug)
    return out


def leads_somewhere(path, target):
    file, _, anchor = target.partition("#")
    there = (path.parent / file).resolve() if file else path
    return there.exists() and (not anchor or there.suffix == ".md" and anchor in anchors(there))


@each_document
def test_every_link_leads_somewhere(path):
    prose = re.sub(r"```.*?```|`[^`\n]+`", "", text(path), flags=re.S)
    targets = re.findall(r"\]\(([^)\s]+)\)|(?:src|srcset|href)=\"([^\"]+)\"|^\[[^\]]+\]: (\S+)", prose, re.M)
    assert not [t for t in map("".join, targets) if not re.match(r"https?:|mailto:|\.\.\.$", t) and not leads_somewhere(path, t)]
    assert not [label for label in re.findall(r"\]\[(\w+)\]", prose) if f"\n[{label}]: " not in prose]


def test_the_code_names_documents_that_exist():
    files = [p for d in ("modular_uav", "scenarios", "tests") for p in (ROOT / d).rglob("*") if p.suffix in (".py", ".yaml", ".js", ".html")]
    named = {(name_of(p), m[0]) for p in files for m in re.finditer(r"\bdocs/[\w/-]+\.md(?:#[\w-]+)?", text(p))}
    assert named and not {(p, t) for p, t in named if not leads_somewhere(ROOT / "README.md", t)}


# ------------------------------------------------------------------ what stays at home
# ------------------------------------------------------------------ words
WORDS = {                                                 # what is not written -> what is
    r"(?i)\bdatasheets?\b": "data sheet", r"(?i)\bNavier-Stokes\b": "Navier–Stokes", r"(?<![\w.×/-])\d+ ?x ?\d+(?![\w^-])": "3 × 3",
    r"\bGPUs?\b(?! Gems)": "graphics card", r"\bCPUs?\b": "processor", r"(?i)\bmocap\b": "motion capture", r"(?i)\bcolors?\b": "colour", r"\b[Mm]eters?\b": "metre",
    r"(?:January|February|March|April|May|June|July|August|September|October|November|December) 20\d\d": "a version"}
NAMES = re.compile(r"`[^`]*`|<[^>]+>|https?://\S+|\]\([^)]*\)|\b(?:Philox|Graupner|T1045\w*)\b[^,.;]*")        # code, addresses and names of products stay


def test_one_word_for_one_thing():
    """In the documents and in what the pages and --help say about a setting. A result names the version it was made with, not a date. Slurm's
    options are called as Slurm calls them (docs/cluster.md)."""
    said = {name_of(p): re.sub(r"```.*?```", "", text(p), flags=re.S) for p in DOCS if p.name not in ("references.md", "cluster.md")}
    said |= {f"--help {f.name}": f.help for f in FIELDS}
    help_words = {rx for rx, word in WORDS.items() if word not in ("graphics card", "processor", "motion capture")}         # a setting's own words, such as mocap
    wrong = [f"{name}: {m[0]} (write: {word})" for name, words in said.items() for rx, word in WORDS.items() if not name.startswith("--help") or rx in help_words
             for m in re.finditer(rx, NAMES.sub("", words))]
    assert not wrong


# ------------------------------------------------------------------ numbers
ACCEPTED = json.loads(text(ROOT / "docs/dev/realism/accepted.json"))


def passes(layouts, ideal):
    """(flights that passed, flights) of some layouts or folders, from the accepted results."""
    runs = [run["pass"] for label, engines in ACCEPTED["flights"].items() if label.endswith(", ideal") == ideal
            and any(re.split(r"[ ,]", label)[0] == x or x.endswith("/") and label.startswith(x) for x in layouts) for seeds in engines.values() for run in seeds.values()]
    return sum(runs), len(runs)


def test_the_counts_are_those_of_the_code():
    paths = gate.discover(BY_NAME["gate_scenarios"].default)
    layouts, scenarios = [p for p in paths if gate.is_layout(p)], gate.expand(paths, BY_NAME["gate_variants"].default)
    tilings, engines, seeds = sum(p.parts[1] == "tiling" for p in layouts), len(BY_NAME["engines"].default), len(BY_NAME["seeds"].default)
    effects = [e for names in EFFECTS.values() for e in names]
    study = len(ablation.design([*effects, *ablation.EXTRA], range(BY_NAME["ablation_seeds"].default), BY_NAME["ablation_scenarios"].default))
    words = {20: "Twenty", 6: "Six"}
    for file, sentence in {
        "README.md": f"**Dock {len(layouts)} structures.** {words[len(layouts) - tilings]} are built from one kind of cage",
        "docs/scenarios.md": f"There are {len(FIELDS)} settings, and you need very few of them. They come in three levels. The {sum(f.level == 'essential' for f in FIELDS)} essential ones",
        "docs/experiments.md": f"each of the {len(layouts)} layout files three times (plain, `--circle true`, `--failure true`), the two `world/` files and the three `hover/` files: {len(scenarios)} scenarios. "
                               f"With three engines and three seeds that is {len(scenarios) * engines * seeds} flights, and {len(scenarios) * engines} under `realism: ideal`",
        "docs/dev/realism/evidence.md": f"{len(effects) + len(ablation.EXTRA)} in all",
    }.items():
        assert sentence in text(ROOT / file), sentence
    assert f"The whole study is {study:,} flights" in text(ROOT / "docs/experiments.md") and f"= {study:,} flights" in text(ROOT / "docs/dev/realism/evidence.md")
    assert f"{words[tilings]} are tilings" in text(ROOT / "README.md")
    table = text(ROOT / "docs/scenarios.md")
    assert not [p for p in layouts if not re.search(rf"^\| `{p.parts[1]}` \|.*`{p.stem}`", table, re.M)]


def test_the_results_are_the_accepted_ones():
    """The counts in docs/reproduce.md and in the description of the README's figures, and the values of the scorecard."""
    rows = re.findall(r"^\| ([A-Z][^|]*?): ([^|]*`[^|]*) \| (\d+)/(\d+) \| (\d+)/(\d+)", text(ROOT / "docs/reproduce.md"), re.M)
    folder = {"Box": "box", "Tetrahedron": "tetra", "Triangle": "triangle", "Hexagon": "hex", "Dodecahedron": "dodeca", "Dodecahedron stacks": "dodeca", "Tilings": "tiling"}
    assert len(rows) == 12
    for family, named, *counts in rows:
        layouts = [q if q.endswith("/") else f"{folder[family]}/{q}" for q in re.findall(r"`([^`]+)`", named)]
        assert (*passes(layouts, True), *passes(layouts, False)) == tuple(map(int, counts)), (family, named)
    total = "**{}/{}** | **{}/{}**".format(*passes([f"{c}/" for c in CAGES.split("|")], True), *passes([f"{c}/" for c in CAGES.split("|")], False))
    assert total in text(ROOT / "docs/reproduce.md")

    shares = [passes([p.with_suffix("").as_posix().removeprefix("scenarios/")], False) for p in gate.discover(BY_NAME["gate_scenarios"].default) if gate.is_layout(p)]
    every, none = sum(a == b for a, b in shares), sum(a == 0 for a, _ in shares)
    assert f"{len(shares)} structures seen from above. {every} pass every flight with real physics, {len(shares) - every - none} pass some, and {none} pass none" in text(ROOT / "README.md")
    banded = {k: m for k, m in ACCEPTED["measurements"].items() if m["band"]}
    inside = sum(m["pass"] for m in banded.values())
    assert f"{len(banded)} measurements of the simulator placed in their published range. {inside} are inside" in text(ROOT / "README.md")
    card = text(ROOT / "docs/dev/realism/README.md")
    assert f"{inside} of {len(banded)} entries with a published range do" in card
    for key, m in banded.items():
        said = re.search(rf"^\| \**{key}\** \| \D*([\d.]+(?:e-\d+)?)", card, re.M)[1]
        near = 0.6 * 10 ** -len(said.partition("e")[0].partition(".")[2]) * float(f"1{said[said.index('e'):]}" if "e" in said else 1)      # of its last digit
        assert any(abs(float(said) - f * m["value"]) <= near for f in (1, 100)), (key, said, m["value"])


def test_the_version_is_the_same_everywhere():
    readme, cff = text(ROOT / "README.md"), text(ROOT / "CITATION.cff")
    assert f"\nversion: {__version__}\n" in cff and f"(version {__version__})" in readme and f"version = {{{__version__}}}" in readme
    title = re.search(r'^title: "(.*)"$', cff, re.M)[1]
    assert readme.count(title) == 2
    assert re.search(r"^## \[(\d.+?)\]", text(ROOT / "CHANGELOG.md"), re.M)[1] == __version__
