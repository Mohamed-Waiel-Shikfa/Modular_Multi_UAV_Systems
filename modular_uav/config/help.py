"""Help screens of the master script, built from the field registry.

    python simulate.py -h               one screen: how to run, the essential settings, the groups
    python simulate.py --help GROUP     every setting of one group, essential ones first
    python simulate.py --help WORD      settings whose name, explanation or choices contain WORD
    python simulate.py --help all       every setting

The Settings page of `--task replay` is the same reference in the browser.
"""
import shutil
import sys
import textwrap

from modular_uav.config import rules
from modular_uav.config.fields import BY_NAME, FIELDS, GROUPS, LEVELS
from modular_uav.config.rules import value_text

USAGE = "python simulate.py [--scenario FILE] [--SETTING VALUE ...] [--print_config]"
SCREEN = 100                                          # columns of the -h screen


def _style():
    tty = sys.stdout.isatty()
    return (lambda s: f"\033[1m{s}\033[0m" if tty else s), (lambda s: f"\033[2m{s}\033[0m" if tty else s)


def _kind(f):
    if f.kind == "bool":
        return "[BOOL]"
    if f.choices:
        return "{" + "|".join(f.choices) + "}"
    return f.elem_type.__name__.upper() + ("[,...]" if f.kind == "list" else "")


def default_text(f):
    return value_text(f.default) + (f" {f.unit}" if f.unit and f.default is not None else "")


def short():
    bold, dim = _style()
    out = [f"usage: {USAGE}",
           "  python simulate.py --scenario scenarios/box/3x3.yaml              fly a scenario file",
           "  python simulate.py --scenario scenarios/box/3x3.yaml --size 4     change a setting of it",
           "A setting has the same name in a file (size: 4) and as a flag (--size 4). The flag wins.",
           bold("Essential settings") + "  (default)"]
    for f in (f for f in FIELDS if f.level == "essential"):
        default = f"({value_text(f.default)})"
        first = f.help.split(". ")[0].rstrip(".") + (": " + ", ".join(f.choices) if f.choices else "")
        first = textwrap.shorten(first, SCREEN - 21 - len(default), placeholder=" ...").removesuffix(": ...")
        out.append(f"  {'--' + f.name:18}{first} {dim(default)}")
    out += ["", bold("All settings, by group") + "  (number of settings)"]
    cells = [f"{g:12}{title} ({sum(f.group == g for f in FIELDS)})" for g, (title, _) in GROUPS.items()]
    half = (len(cells) + 1) // 2
    wide = max(map(len, cells[:half])) + 3
    out += [f"  {a:{wide}}{b}".rstrip() for a, b in zip(cells[:half], cells[half:] + [""])]
    return "\n".join([*out, "",
                      f"  {'--help GROUP':18}explain the settings of one group, for example --help mission",
                      f"  {'--help WORD':18}find settings by word, for example --help battery",
                      f"  {'--help all':18}explain every setting; --task replay has a page to search them",
                      f"  {'--print_config':18}show the settings a run would use, without running it"])


def _entry(f, width, known=()):
    """One setting: flag, type and default, then the explanation and when it has an effect. known: conditions already
    said for the whole group."""
    bold, dim = _style()
    out = textwrap.wrap(f"--{f.name} {_kind(f)}  default {default_text(f)}", width - 2, initial_indent="  ",
                        subsequent_indent="      ", break_long_words=False, break_on_hyphens=False)
    out[0] = out[0].replace(f"--{f.name}", bold(f"--{f.name}"), 1)
    out += textwrap.wrap(f.help, width - 6, initial_indent="      ", subsequent_indent="      ")
    if when := [p for p in rules.parts(f.when) if p not in known]:
        out += [dim(x) for x in textwrap.wrap(f"Used only with {rules.text({'all': when})}.", width - 6,
                                              initial_indent="      ", subsequent_indent="      ")]
    return out


def full(fields=None):
    """Every setting (or the given ones) by group, essential ones first."""
    bold, _ = _style()
    width = min(shutil.get_terminal_size((100, 24)).columns, 110)
    fields = FIELDS if fields is None else fields
    out = []
    for g, (title, about) in GROUPS.items():
        fs = [f for f in fields if f.group == g]
        if not fs:
            continue
        out += ["", bold(f"{g}: {title}")]
        known = []
        if len(fs) == sum(f.group == g for f in FIELDS):          # the whole group: introduce it
            first, *rest = (rules.parts(f.when) for f in fs)
            known = [p for p in first if all(p in r for r in rest)]
            out += textwrap.wrap(about, width - 2, initial_indent="  ", subsequent_indent="  ")
            if known:
                out.append(f"  Used only with {rules.text({'all': known})}.")
        for level in LEVELS:
            here = [f for f in fs if f.level == level]
            if here:
                out += ["", f" {level.capitalize()}"]
            for f in here:
                out += _entry(f, width, known)
    return "\n".join(out[1:])


def search(word):
    w = word.lower().removeprefix("--")
    if w in GROUPS:
        extra = [f for f in FIELDS if f.name == w and f.group != w]      # `wind` is a group and a setting
        return full([f for f in FIELDS if f.group == w or f in extra])
    hits = [f for f in FIELDS if w in " ".join([f.name, f.help, *f.choices, *f.cages]).lower()]
    if w in BY_NAME:
        others = ", ".join(f.name for f in hits if f.name != w)
        more = textwrap.wrap(f"Also about {w}: {others}.", SCREEN - 2, break_on_hyphens=False) if others else []
        source = textwrap.wrap("Details: " + BY_NAME[w].source.replace("*", "").replace("`", ""), SCREEN - 2, break_on_hyphens=False) if BY_NAME[w].source else []
        return "\n".join([full([BY_NAME[w]]), "", *source, *more])
    if not hits:
        return f"No setting matches {word!r}. Try another word, --help all, or a group: {', '.join(GROUPS)}."
    return f"{len(hits)} setting(s) match {word!r}\n\n" + full(hits)


def show(argv):
    """Handle -h / --help [all | WORD] in argv: print and return True, else return False."""
    for k, a in enumerate(argv):
        if a in ("-h", "--help"):
            topic = argv[k + 1] if k + 1 < len(argv) and not argv[k + 1].startswith("-") else None
            print(short() if topic is None else full() if topic == "all" else search(topic))
            return True
    return False

