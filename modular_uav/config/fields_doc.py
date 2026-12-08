"""Body of docs/fields.html: the Simulate form as a reference page (config/help.py writes the file).

Same sections and sub-groups as the Simulate form (config/ui.py SECTIONS), each with its about text and governing
equations (ui.EQUATIONS), then every field with an anchor id = its name. Fields the form does not offer follow in
their own section, with the reason (ui.HIDDEN). Pure functions of the registry: the page is static HTML, the
equations are typeset in the browser by the vendored KaTeX (template: fields_page.html).
"""
import html
import re

from modular_uav.config import ui
from modular_uav.config.fields import BY_NAME, FIELDS

e = html.escape


def _val(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if v is None:
        return "null"
    if isinstance(v, (list, tuple)):
        return ",".join(str(x) for x in v)
    return str(v)


def rule_text(r):
    """A show-if rule (ui.SHOW) in plain words."""
    if "all" in r:
        return " and ".join(rule_text(x) for x in r["all"])
    if "any" in r:
        return " or ".join(rule_text(x) for x in r["any"])
    f = r["field"]
    if "includes" in r:
        return f"{f} includes {r['includes']}"
    if "eq" in r:
        return f"{f} is {_val(r['eq'])}"
    if "neq" in r:
        return f"{f} is not {_val(r['neq'])}"
    if "in" in r:
        return f"{f} is one of {', '.join(map(str, r['in']))}"
    return f"{f} is set"


def _help(text):
    return re.sub(r"`([^`]+)`", r"<code>\1</code>", e(text))


def _kind(f):
    if f.kind == "bool":
        return "true | false"
    if f.choices:
        return " | ".join(f.choices)
    return f.elem_type.__name__ + (" list" if f.kind == "list" else "")


def _uses():
    """field -> [(section id, equation index, equation)] it enters."""
    out = {}
    for sid, eqs in ui.EQUATIONS.items():
        for i, q in enumerate(eqs):
            for n in q["fields"]:
                out.setdefault(n, []).append((sid, i, q))
    return out


def field_html(name, when, uses):
    f = BY_NAME[name]
    sym = ui.SYMBOLS.get(name)
    meta = [f"<span>default <code>{e(_val(f.default))}</code></span>", f"<span>type <code>{e(_kind(f))}</code></span>"]
    if (u := ui.unit(f)):
        meta.append(f"<span>unit <code>{e(u)}</code></span>")
    if f.cages:
        meta.append(f"<span>only for cage {e(', '.join(f.cages))}</span>")
    if name in ui.MODEL_DEFAULTS:
        ideal, full = ui.MODEL_DEFAULTS[name]
        meta.append(f"<span>preset ideal: <code>{e(_val(ideal))}</code>, full: <code>{e(_val(full))}</code></span>")
    rows = [f'<div class="meta">{"".join(meta)}</div>']
    if when:
        rows.append(f'<p class="when">Active when {e(when)}.</p>')
    if uses.get(name):
        links = "; ".join(f'<a href="#eq-{sid}-{i}">{e(re.split(r"[.:;(]", q["note"], 1)[0])}</a>' for sid, i, q in uses[name])
        rows.append(f'<p class="uses">Enters: {links}.</p>')
    sym_html = f'<span class="sym" data-tex="{e(sym)}"></span>' if sym else ""
    return (f'<article class="fld" id="{name}" data-q="{e(name + " " + ui.label(name) + " " + f.help).lower()}">'
            f'<h4><a href="#{name}" class="name">{name}</a>{sym_html}<span class="lab">{e(ui.label(name))}</span></h4>'
            f'<p class="help">{_help(f.help)}</p>{"".join(rows)}</article>')


def section_html(s, uses):
    out = [f'<section class="sec" id="sec-{s["id"]}"><h2>{e(s["title"])}</h2><p class="about">{e(s["about"])}</p>']
    if s["show"]:
        out.append(f'<p class="when">Section shown when {e(rule_text(s["show"]))}.</p>')
    eqs = ui.EQUATIONS.get(s["id"], [])
    if eqs:
        out.append('<div class="eqs"><h3>Governing equations</h3>')
        for i, q in enumerate(eqs):
            cond = f'<p class="when">Applies when {e(rule_text(q["show"]))}.</p>' if q["show"] else ""
            syms = ", ".join(f'<a href="#{n}">{n}</a>' for n in q["fields"])
            out.append(f'<div class="eq" id="eq-{s["id"]}-{i}"><div class="tex" data-tex="{e(q["tex"])}"></div>'
                       f'<p class="note">{e(q["note"])}</p>{cond}'
                       + (f'<p class="uses">Settings: {syms}.</p>' if syms else "") + "</div>")
        out.append("</div>")
    when = lambda extra=None: rule_text({"all": [r for r in (s["show"], extra) if r]}) if (s["show"] or extra) else ""   # noqa: E731
    seen = set()

    def block(names, sub_rule, title=None):
        names = [n for n in names if n not in seen]
        seen.update(names)
        if not names:
            return
        out.append(f'<div class="group"><h3>{e(title)}</h3>' if title else '<div class="group">')
        for n in names:
            rules = [r for r in (s["show"], sub_rule, ui.SHOW.get(n)) if r]
            out.append(field_html(n, rule_text({"all": rules}) if rules else "", uses))
        out.append("</div>")
    block(s["fields"], None)
    for b in s["subs"]:
        block(b["fields"], b["show"], b["title"])
    out.append("</section>")
    return "".join(out)


def body():
    uses = _uses()
    placed = set(ui.placed())
    parts, nav = [], []
    for s in ui.SECTIONS:
        parts.append(section_html(s, uses))
        nav.append((f"sec-{s['id']}", s["title"]))
    rest = [f.name for f in FIELDS if f.name not in placed]
    if rest:
        out = ['<section class="sec" id="sec-other"><h2>Not on the Simulate page</h2><p class="about">Valid scenario YAML keys '
               'and flags that the form does not offer, with the reason. Studies are run with simulate.py.</p><div class="group">']
        for n in rest:
            why = ui.hidden_reason(n) or "not part of a single flight"
            f = BY_NAME[n]
            out.append(f'<article class="fld" id="{n}" data-q="{e(n + " " + f.help).lower()}"><h4><a href="#{n}" class="name">{n}</a></h4>'
                       f'<p class="help">{_help(f.help)}</p><div class="meta"><span>default <code>{e(_val(f.default))}</code></span>'
                       f'<span>type <code>{e(_kind(f))}</code></span></div><p class="when">Not on the form: {e(why)}.</p></article>')
        out.append("</div></section>")
        parts.append("".join(out))
        nav.append(("sec-other", "Not on the Simulate page"))
    links = "".join(f'<li><a href="#{i}">{e(t)}</a></li>' for i, t in nav)
    return links, "".join(parts)
