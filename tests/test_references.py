"""The list of cited works, docs/references.md: every line can be read and says why it is there, and every work that the code names is in it."""
import re
from pathlib import Path

from modular_uav.config import references
from modular_uav.config.fields import FIELDS

ROOT = Path(__file__).resolve().parents[1]
WORKS = [w for t in references.topics() for w in t["works"]]


def test_every_work_has_a_year_and_a_link():
    """The newest of a topic comes first. A DOI and an arXiv number are written as they are, and lead to their work."""
    assert len({w["id"] for w in WORKS}) == len(WORKS) > 90
    for t in references.topics():
        assert [w["year"] for w in t["works"]] == sorted((w["year"] for w in t["works"]), reverse=True), t["title"]
    for name, address in (link for w in WORKS for link in w["links"]):
        kind, _, number = name.partition(":")
        assert address == {"doi": "https://doi.org/", "arXiv": "https://arxiv.org/abs/"}[kind] + number if kind in ("doi", "arXiv") else address.startswith("https://"), name


def test_every_work_has_a_reason():
    """What the project takes from it, or how a related work touches the project. A work that a setting's source names is used, also
    where the source names a system without its year (AirSim)."""
    assert {w["kind"] for w in WORKS} == {"used", "related"} and all(len(w["note"].split()) > 2 and w["note"].endswith(".") for w in WORKS)
    line = "- Kuhn 1955. *A method.* A journal. [doi:1](https://doi.org/1)."
    assert references.WORK.fullmatch(f"{line} Related: a method.") and not any(references.WORK.fullmatch(line + end) for end in ("", " ", " Related: "))
    used, sources = {work for f in FIELDS for *_, work in references.named(f.source)}, references.plain(" ".join(f.source for f in FIELDS))
    assert "shi2019" in used                                                                        # Shi et al. 2019
    for w in (w for w in WORKS if w["kind"] == "related"):
        system = re.match(r"([\w-]+)[:,]", w["title"])
        assert w["id"] not in used and not (system and re.search(rf"\b{re.escape(system[1])}\b", sources)), w["id"]


def test_every_work_that_is_named_is_in_the_list():
    """By its number in the code and the documents, and by name and year where a setting or a drone says where a value comes from."""
    known = {name.partition(":")[2].lower() for w in WORKS for name, _ in w["links"]}
    number = re.compile(r"(?:doi\.org/|doi:)(10\.\d{4,9}/[^\s)\]\"'>,]+)|arxiv(?:\.org/(?:abs|html|pdf)/|[: ]+)(\d{4}\.\d{4,5})", re.I)
    files = [ROOT / "README.md", *(p for d in ("modular_uav", "docs", "scenarios") for p in (ROOT / d).rglob("*") if p.suffix in (".py", ".md", ".yaml", ".json", ".js"))]
    found = {(p.name, (m[1] or m[2]).lower().rstrip(".")) for p in files for m in number.finditer(p.read_text(encoding="utf-8"))}
    assert found and not {f for f in found if f[1] not in known}
    texts = [f.source for f in FIELDS] + [p.read_text(encoding="utf-8") for p in (ROOT / "modular_uav" / "drones").glob("*.yaml")]
    for text in map(references.plain, texts):
        places = references.named(text)
        assert not [m[0] for m in re.finditer(r"\b[A-Z][a-z][\w-]+ (?:19|20)\d\d\b(?!-)", text) if not any(a <= m.start() and m.end() <= b for a, b, _ in places)]


def test_a_named_work_becomes_a_link():
    linked = references.linked("Luis and Le Ny 2016, Table 2; Crazyflow 2026 (arXiv 2606.01478); magnetic faces, Saldana 2018; MIL-F-8785C, 1980; until 2026.")
    assert linked == ("[Luis and Le Ny 2016](references.html#luis2016), Table 2; [Crazyflow 2026](references.html#schuck2026) (arXiv 2606.01478); magnetic faces, "
                      "[Saldana 2018](references.html#saldana2018); [MIL-F-8785C, 1980](references.html#usdepartmentofdefense1980); until 2026.")
    works = [w for t in references.catalog()["topics"] for w in t["works"]]
    assert next(w for w in works if w["id"] == "kiran2025")["settings"].count("jet_length") == 1
    assert not [w["id"] for w in works if w["settings"] and w["kind"] == "related"]
