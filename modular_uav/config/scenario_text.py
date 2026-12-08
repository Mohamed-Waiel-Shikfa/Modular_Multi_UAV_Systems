"""Scenario YAML text <-> field values, for the Simulate page (POST /api/parse and /api/yaml).

parse(text) runs the real loader (config/loader.py: read_yaml + load, the same checks as the command line) on the
text and returns the fields it sets, the merged config and its leading comment; errors come back as the loader's
message. write(values, comment) renders a scenario file the way one is written by hand: the explainer comment,
then only the fields that differ from their default, in fields.py order, each value formatted as in master.yaml.
Paths inside the text (include) are relative to the working directory, the codebase root, as on the command line.
"""
import os
import re
import tempfile

import yaml

from modular_uav.config.fields import BY_NAME, FIELDS
from modular_uav.config.loader import ConfigError, _convert, load, read_yaml
from modular_uav.config.master import _value


def comment_of(text):
    """The leading comment block of a YAML text, without its '# ' prefixes ('' if none)."""
    out = []
    for line in text.splitlines():
        if not line.startswith("#"):
            break
        out.append(line[2:] if line.startswith("# ") else line[1:])
    return "\n".join(out)


def _clean(msg, path):
    msg = str(msg).replace(path, "scenario")
    return re.sub(r"^config error: ", "", msg).strip()


def load_text(text):
    """(cfg, values set by the text, None) or (None, None, error message): the loader on a temporary file."""
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        mark = getattr(e, "problem_mark", None)
        where = f"line {mark.line + 1}, column {mark.column + 1}: " if mark else ""
        return None, None, f"YAML {where}{getattr(e, 'problem', None) or e}"
    if data is not None and not isinstance(data, dict):
        return None, None, "expected a mapping of field: value"
    fd, path = tempfile.mkstemp(suffix=".yaml", prefix="simulate-")
    try:
        with os.fdopen(fd, "w") as fh:
            fh.write(text)
        values = read_yaml(path)
        cfg = load(["--scenario", path])
        cfg.scenario = None
    except ConfigError as e:
        return None, None, _clean(e, path)
    except SystemExit as e:                                # load() exits with "config error: ..."
        return None, None, _clean(e.code, path)
    finally:
        os.unlink(path)
    return cfg, values, None


def parse(text):
    """POST /api/parse."""
    cfg, values, err = load_text(text)
    if err:
        return dict(ok=False, error=err)
    return dict(ok=True, values=values, comment=comment_of(text),
                config={f.name: getattr(cfg, f.name) for f in FIELDS})


def same(a, b):
    """Value equality as the YAML sees it: lists by items, 1 == 1.0, but true is not 1."""
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return list(a) == list(b)
    if isinstance(a, bool) or isinstance(b, bool):
        return a is b
    return a == b


def _line(name, v):
    if name == "include" and len(v) > 1:                   # one file per line, as the library writes them
        return f"{name}:\n" + "".join(f"  - {_value(x)}\n" for x in v)
    return f"{name}: {_value(v)}\n"


def write(values, comment=""):
    """POST /api/yaml: {"yaml", "errors": {field: message}}. Values that do not convert are left out."""
    errors, keep = {}, {}
    for name, v in (values or {}).items():
        f = BY_NAME.get(name)
        if f is None:
            errors[name] = f"unknown field {name}"
            continue
        try:
            cv = _convert(f, v, "form")
        except ConfigError as e:
            errors[name] = re.sub(r"^form: ", "", str(e))
            continue
        if not same(cv, f.default):
            keep[name] = cv
    head = "".join(f"# {line}".rstrip() + "\n" for line in (comment or "").splitlines())
    body = "".join(_line(f.name, keep[f.name]) for f in FIELDS if f.name in keep)
    return dict(yaml=head + ("\n" if head and body else "") + body, errors=errors)
