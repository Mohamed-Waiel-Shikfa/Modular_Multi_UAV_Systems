"""The works that the project cites, read from docs/references.md, and where other texts name one of them: by the first author
or by the name of the system, then the year (Luis and Le Ny 2016, Crazyflow 2026), or by its DOI. The References page lists
them (viz/replay/references.html), and a source on the Settings page leads to its work there."""
import functools
import re
import unicodedata
from pathlib import Path

from modular_uav.config.fields import FIELDS

LIST = Path(__file__).resolve().parents[2] / "docs" / "references.md"
LINK = r"\[[^\]]+\]\([^)\s]+\)"
WORK = re.compile(r"- (?P<authors>.+?) (?P<year>\d{4})\. \*(?P<title>.+?)\.\* (?P<venue>.+?)\. "
                  rf"(?P<links>{LINK}(?:, {LINK})*)\. (?P<related>Related: )?(?P<note>(?!Related:)\S.+)")


def plain(text):
    """The text without the marks on its letters, letter for letter: Saldaña is Saldana in the code."""
    return "".join(unicodedata.normalize("NFKD", c)[0] for c in text)


def topics():
    """[{id, title, about, works: [{id, authors, year, title, venue, links: [[name, address]], kind, note}]}], as in the file.
    kind is "used" where the project takes something from the work, and "related" where it does not."""
    return _read(LIST.stat().st_mtime_ns)[0]


@functools.lru_cache(maxsize=1)
def _read(_changed):
    out, names = [], []
    for line in LIST.read_text(encoding="utf-8").splitlines():
        if line.startswith("## "):
            out.append(dict(id=re.sub(r"\W+", "-", line[3:].lower()), title=line[3:], about="", works=[]))
        elif line.startswith("- ") and out:
            m = WORK.fullmatch(line)
            if not m:
                raise ValueError(f"{LIST.name}: not in the form of the other works: {line[:90]}")
            w, first = m.groupdict(), plain(re.split(r",| and ", m["authors"])[0])
            w.update(id=re.sub(r"\W", "", first).lower() + w["year"], kind="related" if w.pop("related") else "used",
                     links=[list(x) for x in re.findall(r"\[([^\]]+)\]\(([^)]+)\)", w["links"])])
            out[-1]["works"].append(w)
            system = re.match(r"([\w-]+)[:,]", plain(w["title"]))                 # ModQuad: The flying ...
            names.append(f"(?P<{w['id']}>" + "|".join([
                rf"\b{re.escape(first)}\b(?: et al\.)?[^.;:()]{{0,40}}?\b{w['year']}\b", *([rf"\b{re.escape(system[1])},? {w['year']}\b"] if system else []),
                *(re.escape(name) for name, _ in w["links"] if name.startswith("doi:"))]) + ")")
        elif line and out and not out[-1]["works"]:
            out[-1]["about"] = line
    return out, re.compile("|".join(names))


def named(text):
    """[(start, end, id)] of the works that a text names."""
    return [(*m.span(), m.lastgroup) for m in _read(LIST.stat().st_mtime_ns)[1].finditer(plain(text))]


def linked(text):
    """The text with a link to its place on the References page at every work it names, as Markdown."""
    out, at = "", 0
    for a, b, work in named(text):
        out, at = f"{out}{text[at:a]}[{text[a:b]}](references.html#{work})", b
    return out + text[at:]


def catalog():
    """GET /api/references: the topics, and for each work the settings whose source names it."""
    return _catalog(LIST.stat().st_mtime_ns)


@functools.lru_cache(maxsize=1)
def _catalog(_changed):
    used = {}
    for f in FIELDS:
        for work in {work for *_, work in named(f.source)}:
            used.setdefault(work, []).append(f.name)
    return dict(topics=[{**t, "works": [{**w, "settings": used.get(w["id"], [])} for w in t["works"]]} for t in topics()])
