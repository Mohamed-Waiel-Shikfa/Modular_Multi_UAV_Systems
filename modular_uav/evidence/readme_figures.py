"""The two result figures of README.md, drawn from the accepted state of the test bench. A new accepted state redraws them.

    python -m modular_uav.evidence.readme_figures

structures: every layout seen from above, grouped by how many of its flights pass with full physics.
models: every measurement that has a published range, placed in that range.
Each is written twice into .github/, for GitHub's light and dark theme.
"""
import json
from html import escape
from pathlib import Path

from modular_uav.config import load
from modular_uav.dock.mission import Mission
from modular_uav.viz import preview

ROOT = Path(__file__).resolve().parents[2]
ACCEPTED, FOLDER = ROOT / "docs/dev/realism/accepted.json", ROOT / ".github"
THEMES = {"light": dict(paper="#ffffff", ink="#1b1f24", muted="#57606a", some="#98a1ab", bad="#c4122b", band="#e6e9ed"),
          "dark": dict(paper="#0d1117", ink="#e9eef3", muted="#9aa4af", some="#66707b", bad="#ff7b72", band="#262d36")}
WIDTH = 880
# name in the scorecard -> what it means, the factor and unit it is shown in, and decimals
MODELS = {
    "motor_step": ("Time a motor needs to react", 1000, " ms", 0),
    "pwm_curve": ("Thrust for a motor command, largest error", 100, "%", 1),
    "battery": ("Battery voltage in hover", 1, " V", 2),
    "imu_static": ("Gyro noise at rest, per √Hz", 1000, " mrad/s", 2),
    "imu_hover": ("Accelerometer noise in hover", 1, " m/s²", 1),
    "estimate_jitter": ("Jitter of the position estimate", 1, " mm", 1),
    "stacked_pair": ("Thrust left close below another drone", 100, "%", 0),
    "far_pair": ("Thrust left 62 cm below another drone", 100, "%", 1),
    "offset_decay": ("Thrust left beside another drone's jet", 100, "%", 0),
    "fluctuation_ratio": ("Unsteadiness of the lower drone over the upper", 1, " times", 0),
    "ground_effect": ("Extra thrust close to the ground", 100, "%", 0),
    "drag_decel": ("Slowing down in the air, error", 100, "%", 1),
    "tracking_rmse": ("Distance from the planned path", 1, " mm", 0),
}


def counts(state):
    """{layout: (passed, flown)} with full physics, over missions, engines and seeds. Layouts only: no hover, no world."""
    out = {}
    for label, engines in state["flights"].items():
        layout = label.split(" ")[0]
        if not label.endswith(", ideal") and not layout.startswith(("hover/", "world/")):
            passed, flown = out.get(layout, (0, 0))
            runs = [run["pass"] for seeds in engines.values() for run in seeds.values()]
            out[layout] = passed + sum(runs), flown + len(runs)
    return out


def text(x, y, words, colour, size=13, weight=400, anchor="start"):
    return f'<text x="{x:g}" y="{y:g}" fill="{colour}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}">{escape(words)}</text>'


def document(height, colours, title, body):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {height}" role="img" aria-label="{escape(title)}" '
            'font-family="-apple-system, BlinkMacSystemFont, Segoe UI, Noto Sans, Helvetica, Arial, sans-serif">\n'
            f'<rect width="{WIDTH}" height="{height}" fill="{colours["paper"]}"/>\n' + "\n".join(body) + "\n</svg>\n")


def outline(layout):
    return preview.outline(Mission(load(["--scenario", f"scenarios/{layout}.yaml"])))


def structures(state, colours, outlines):
    found = counts(state)
    groups = [("Pass every flight", [k for k, (p, n) in found.items() if p == n], colours["ink"]),
              ("Pass some", [k for k, (p, n) in found.items() if 0 < p < n], colours["some"]),
              ("Pass none", [k for k, (p, n) in found.items() if p == 0], colours["bad"])]
    each, title = max(n for _, n in found.values()), f"With real physics, {len(groups[0][1])} of {len(found)} structures pass every flight"
    body = [text(0, 24, title, colours["ink"], 19, 650),
            text(0, 46, f"Each one flew {each} times: three missions, three physics engines, three seeds. With ideal physics all of them pass.",
                 colours["muted"])]
    across, cell, high, x, y = 9, WIDTH / 9, 128, 0, 92
    for name, layouts, colour in groups:
        if x + len(layouts) > across and x:
            x, y = 0, y + high + 34
        body.append(text(x * cell, y, name, colour if colour != colours["some"] else colours["muted"], 14, 650))
        for k in layouts:
            if x == across:
                x, y = 0, y + high
            cx, cy = (x + 0.5) * cell, y + 52
            style = (f'fill="none" stroke="{colour}" stroke-width="1.6"' if colour == colours["bad"]
                     else f'fill="{colour}" stroke="{colours["paper"]}" stroke-width="1.4"')
            path = "".join("M" + "L".join(f"{cx + 70 * a:.1f} {cy - 70 * b:.1f}" for a, b in cage) + "Z" for cage in outlines[k])
            body.append(f'<path d="{path}" {style} stroke-linejoin="round"/>')
            family, _, short = k.partition("/")
            body.append(text(cx, y + 103, short.replace("3x3", "3 × 3"), colours["ink"], 12, 600, "middle"))
            passed, flown = found[k]
            body.append(text(cx, y + 118, f"{passed} of {flown}" if 0 < passed < flown else family, colours["muted"], 11.5, 400, "middle"))
            x += 1
        if x == across:
            x, y = 0, y + high + 34
    return document(round(y + (high if x else -20) + 6), colours, title, body)


def models(state, colours):
    rows = [(k, state["measurements"][k]) for k in MODELS if k in state["measurements"]]
    title = f"{sum(m['pass'] for _, m in rows)} of {len(rows)} measurements fall inside their published range"
    left, wide, top = 400, 180, 104
    body = [text(0, 24, title, colours["ink"], 19, 650),
            text(0, 46, "The dot is the simulator, with the spread over three seeds. The grey band is the published range.", colours["muted"]),
            f'<rect x="{left}" y="{top - 22}" width="{wide}" height="{31 * len(rows) + 8}" rx="6" fill="{colours["band"]}"/>',
            text(left, top - 30, "lowest", colours["muted"], 12), text(left + wide, top - 30, "highest", colours["muted"], 12, 400, "end")]
    for i, (key, m) in enumerate(rows):
        name, factor, unit, digits = MODELS[key]
        y, (lo, hi), colour = top + 31 * i, m["band"], colours["ink"] if m["pass"] else colours["bad"]
        place = lambda v: left + wide * min(max((v - lo) / (hi - lo), -0.3), 1.3)                    # noqa: E731,B023
        show = lambda v: f"{factor * v:.{digits}f}"                                                  # noqa: E731,B023
        body.append(text(0, y, name, colours["ink"], 14))
        if m["high"] > m["low"]:
            body.append(f'<path d="M{place(m["low"]):.1f} {y - 5}H{place(m["high"]):.1f}" stroke="{colour}" stroke-width="3" stroke-linecap="round" opacity=".45"/>')
        body.append(f'<circle cx="{place(m["value"]):.1f}" cy="{y - 5}" r="6" fill="{colour}"/>')
        limits = f"up to {show(hi)}" if lo == 0 else f"{show(lo)} to {show(hi)}"
        body.append(text(left + wide + 62, y, show(m["value"]) + unit, colour, 14, 650))
        body.append(text(WIDTH, y, limits + ("" if m["pass"] else ", just outside"), colours["muted"], 13, 400, "end"))
    return document(top + 31 * len(rows), colours, title, body)


def draw(state, folder=FOLDER):
    outlines = {layout: outline(layout) for layout in counts(state)}
    for theme, colours in THEMES.items():
        (Path(folder) / f"structures-{theme}.svg").write_text(structures(state, colours, outlines))
        (Path(folder) / f"models-{theme}.svg").write_text(models(state, colours))


if __name__ == "__main__":
    draw(json.loads(ACCEPTED.read_text()))
    print(f"wrote {FOLDER.name}/structures-*.svg and models-*.svg")
