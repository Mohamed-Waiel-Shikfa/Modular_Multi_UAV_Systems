// Simulate page: compose a scenario from fields, preview it, run it (task: replay; API in viz/api.py).
// The YAML text is the one source of truth sent to the server: form edits regenerate it (POST /api/yaml, only the
// fields that differ from their defaults), YAML edits are parsed by the real loader (POST /api/parse) and fill the
// form. The preview (POST /api/preview, viz/preview.py) is the planned geometry and timeline, never a simulation.
// The field catalog (sections, show-if rules, hidden fields) is config/ui.py, served by GET /api/fields.
// ?s=scenarios/<file>.yaml imports a library scenario on load; ?theme=light|dark as in the viewer.
import { Scene } from "./simulate-scene.js";

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const debounce = (fn, ms) => { let t; const d = (...a) => { clearTimeout(t); t = setTimeout(() => fn(...a), ms); }; d.now = (...a) => { clearTimeout(t); fn(...a); }; return d; };
const tex = (el, src) => {
  if (!window.katex) { el.textContent = src; return; }
  try { window.katex.render(src, el, { output: "mathml", throwOnError: false }); } catch { el.textContent = src; }
};
// Plain-text equation notes -> HTML: Greek names, name_sub subscripts and x^2 superscripts.
const GREEK = { tau: "τ", omega: "ω", lambda: "λ", mu: "μ", rho: "ρ", zeta: "ζ", theta: "θ", alpha: "α", psi: "ψ", sigma: "σ", eta: "η", pi: "π" };
const noteHtml = (t) => esc(t).replace(/\b(tau|omega|lambda|mu|rho|zeta|theta|alpha|psi|sigma|eta|pi)(?![A-Za-z0-9])/g, (_, g) => GREEK[g])
  .replace(/(?<![A-Za-z0-9_])([A-Za-zτωλμρζθαψση]+)_([A-Za-z0-9]+)\b(?!_)/g, "$1<sub>$2</sub>").replace(/\^(-?\d+)/g, "<sup>$1</sup>");
const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
const secs = (s) => (s == null ? "–" : s >= 100 ? `${Math.round(s)} s` : `${(+s).toFixed(1)} s`);
const UNIT = { "m^2": "m²", "m/s^2": "m/s²", "m/s^3": "m/s³", "kg/m^3": "kg/m³", "rad/s^2": "rad/s²", "m^2/s": "m²/s", "kg m^2": "kg m²", "s^-1": "s⁻¹", "s^-2": "s⁻²", "s^-3": "s⁻³" };
const DRAFT = "simulate-draft";
const NAME_KEY = "simulate-run-name", DRAWER_KEY = "simulate-fields-open";
const NEW = "";
const ICON = {
  info: '<svg viewBox="0 0 20 20" aria-hidden="true"><circle cx="10" cy="10" r="7"/><path d="M10 9v5M10 6.2v.1"/></svg>',
  reset: '<svg viewBox="0 0 20 20" aria-hidden="true"><path d="M5 8.5A5.5 5.5 0 1 1 6.6 14"/><path d="M4.5 4.5v4h4"/></svg>',
  x: '<svg viewBox="0 0 20 20" aria-hidden="true"><path d="m6 6 8 8m0-8-8 8"/></svg>',
};
// top views of each cage (stroke only), for the cage picker
const CAGE_ICON = {
  box: '<rect x="6" y="6" width="14" height="14" rx="1"/><path d="M6 6l3-3h14v14l-3 3M20 6l3-3"/>',
  tetra: '<path d="M13 3 4 21h18z"/><path d="M13 3l1.5 12L22 21M14.5 15 4 21"/>',
  triangle: '<path d="M13 4 4 20h18z"/><path d="M13 4v3M4 20l2.5-1.5M22 20l-2.5-1.5"/>',
  hex: '<path d="M8 4h10l5 9-5 9H8l-5-9z"/>',
  dodeca: '<path d="M13 3l9 6.5-3.4 10.5H7.4L4 9.5z"/><path d="M13 7.5l5 3.6-1.9 5.9H9.9L8 11.1z"/>',
  tiling: '<path d="M9 4h8l4 7-4 7H9l-4-7z"/><path d="M5 11H1l2-4zM21 11h4l-2 4zM9 18l-2 4h4z" />',
  none: '<path d="M7 13h12M13 9v8" opacity=".55"/><circle cx="8" cy="8" r="2"/><circle cx="18" cy="8" r="2"/><circle cx="8" cy="18" r="2"/><circle cx="18" cy="18" r="2"/>',
};

const S = {
  F: new Map(), ui: null, order: [], values: {}, comment: "", yaml: "", fieldErr: {}, markErr: {}, yamlErr: null,
  q: "", changedOnly: false, open: {}, rows: new Map(), secs: [], pv: null, lib: null, jobs: [], seq: { yaml: 0, parse: 0, pv: 0, match: 0 },
  kf: -1, scene: null, runBusy: false, match: null, eqOf: new Map(), eqCards: [],
};

// ------------------------------------------------------------------ theme (shared with the viewer and gallery)
function initTheme() {
  let t = params.get("theme");
  if (!t) { try { t = localStorage.getItem("replay-theme"); } catch { /* storage off */ } }
  if (!t) t = matchMedia("(prefers-color-scheme: light)").matches ? "light" : "dark";
  document.documentElement.dataset.theme = t;
}
function toggleTheme() {
  const next = document.documentElement.dataset.theme === "light" ? "dark" : "light";
  document.documentElement.dataset.theme = next;
  try { localStorage.setItem("replay-theme", next); } catch { /* storage off */ }
  S.scene?.retheme();
}

// ------------------------------------------------------------------ API
async function api(path, body) {
  const r = await fetch(`api/${path}`, body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  const out = await r.json().catch(() => ({ error: `HTTP ${r.status}` }));
  if (!r.ok) throw new Error(out.error || `HTTP ${r.status}`);
  return out;
}

// ------------------------------------------------------------------ values
const eff = (n) => (n in S.values ? S.values[n] : S.F.get(n)?.default);
const model = (n) => eff(n) === "auto" && S.F.get(n)?.auto ? S.F.get(n).auto[eff("realism")] : eff(n);
const choiceLabel = (value) => ({
  auto: "Auto", navier_stokes: "Navier–Stokes", crazyflie: "Crazyflie", mocap: "Mocap", uwb: "UWB",
  mujoco: "MuJoCo", pybullet: "PyBullet", ou: "OU", imu_noise: "IMU noise", imu_bias: "IMU bias",
  imu_scale: "IMU scale", imu_filters: "IMU filters", imu_quantisation: "IMU quantisation",
  imu_vibration: "IMU vibration", pwm: "PWM", pos_noise: "Position noise", pos_bias: "Position bias",
  pos_latency: "Position latency", pos_dropouts: "Position dropouts", vrs: "Vortex ring state",
})[value] ?? String(value).replaceAll("_", " ").replace(/^./, (c) => c.toUpperCase());

function selection(f, values) {
  const words = Array.isArray(values) ? values : String(values).split(/[\s,]+/);
  if (words.includes("all")) return new Set(f.selection);
  if (words.includes("none")) return new Set();
  if (words.some((v) => v.startsWith("-"))) return new Set(f.selection.filter((v) => !words.includes(`-${v}`)));
  return new Set(f.name === "layers" ? ["core", ...words] : words);
}

function shortestSelection(f, enabled) {
  if (!enabled.size) return ["none"];
  if (enabled.size === f.selection.length) return ["all"];
  const only = f.selection.filter((v) => enabled.has(v));
  const included = only.filter((v) => v !== "core" || only.length === 1);
  const exclude = f.selection.filter((v) => !enabled.has(v)).map((v) => `-${v}`);
  return included.join(",").length <= exclude.join(",").length ? included : exclude;
}

const changed = (n) => n in S.values && !same(norm(n, S.values[n]), norm(n, S.F.get(n).default));
function norm(n, v) {                         // compare as the YAML would: 1 == 1.0, lists by items
  const f = S.F.get(n);
  if (v == null) return null;
  if (n === "fail_modules") return Array.isArray(v) ? [...v].sort((a, b) => a - b) : v;
  if (f.kind === "list") return (Array.isArray(v) ? v : String(v).split(/[\s,]+/).filter(Boolean)).map((x) => (f.type === "str" ? String(x) : +x));
  if (f.kind === "bool") return v === true || v === "true";
  if (f.type === "float" || f.type === "int") return +v;
  return String(v);
}
function rule(r) {
  if (!r) return true;
  if (r.all) return r.all.every(rule);
  if (r.any) return r.any.some(rule);
  const v = model(r.field);
  if ("includes" in r) return selection(S.F.get(r.field), v).has(r.includes);
  if ("eq" in r) return same(norm(r.field, v), norm(r.field, r.eq));
  if ("neq" in r) return !same(norm(r.field, v), norm(r.field, r.neq));
  if ("in" in r) return r.in.includes(v);
  if ("set" in r) return v != null && !(Array.isArray(v) && !v.length);
  return true;
}
function ruleText(r) {
  if (r.all) return r.all.map(ruleText).join(" and ");
  if (r.any) return `${r.any.map(ruleText).join(" or ")}`;
  const v = (x) => (typeof x === "boolean" ? String(x) : Array.isArray(x) ? x.join(", ") : x);
  if ("includes" in r) return `${choiceLabel(r.includes)} enabled`;
  if ("eq" in r) return `${r.field} = ${v(r.eq)}`;
  if ("neq" in r) return `${r.field} not ${v(r.neq)}`;
  if ("in" in r) return `${r.field}: ${r.in.join(" | ")}`;
  return `${r.field} set`;
}
function fmt(f, v) {
  if (v == null) return "null";
  if (f.kind === "bool") return v ? "on" : "off";
  if (Array.isArray(v)) return `[${v.join(", ")}]`;
  return String(v);
}

function setValue(n, v, { silent = false } = {}) {
  const f = S.F.get(n);
  if (same(norm(n, v), norm(n, f.default))) delete S.values[n]; else S.values[n] = v;
  delete S.fieldErr[n];
  if (n === "cage") followCage(v);
  if (!silent) {
    if (n !== "fail_modules" && n !== "outage" && n !== "outage_t" && S.picking) setPicking(false);
    syncControl(n);
    if (n === "realism") for (const f of S.F.values()) if (f.auto) syncControl(f.name);
    refresh();
    scheduleYaml();
  }
}
function followCage(cage) {
  // keep the layout valid for the new cage (its first layout, as scenarios/<cage>/master.yaml), tilings fit drones
  const ok = S.ui.cage_layouts[cage] || [];
  if (ok.length && !ok.includes(eff("layout"))) { setValue("layout", ok[0], { silent: true }); flash("layout"); syncControl("layout"); }
  if (cage === "tiling" && !("drone_scale" in S.values)) { setValue("drone_scale", "fit", { silent: true }); syncControl("drone_scale"); }
  if (cage !== "tiling" && S.values.drone_scale === "fit") { setValue("drone_scale", "1", { silent: true }); syncControl("drone_scale"); }
}
function flash(n) {
  const el = S.rows.get(n)?.el; if (!el) return;
  el.dataset.flash = "false"; void el.offsetWidth; el.dataset.flash = "true";
}

// ------------------------------------------------------------------ controls
function parseNum(f, text) {
  const s = String(text).trim();
  if (s === "") return f.nullable ? { v: null } : { err: "a number is needed" };
  if (f.nullable && /^(null|none|~)$/i.test(s)) return { v: null };
  const x = Number(s);
  if (!Number.isFinite(x)) return { err: `${s} is not a number` };
  if (f.type === "int" && !Number.isInteger(x)) return { err: `${s} is not a whole number` };
  if (f.min != null && x < f.min) return { err: `Enter ${f.min} or more.` };
  if (f.max != null && x > f.max) return { err: `Enter ${f.max} or less.` };
  return { v: x };
}
function parseList(f, text) {
  const items = String(text).split(/[\s,]+/).filter(Boolean);
  if (f.type === "str") return { v: items };
  const out = [];
  for (const s of items) { const r = parseNum({ ...f, nullable: false }, s); if (r.err) return r; out.push(r.v); }
  return { v: out };
}

function control(f) {
  const id = `f-${f.name}`, n = f.name, w = f.widget;
  const wrap = document.createElement("div"); wrap.className = "ctl";
  const commit = (r) => {
    if (r.err) {
      S.fieldErr[n] = r.err;
      refreshRow(n);
      runDisabled(true);
    } else setValue(n, r.v);
  };
  if (w === "cage") {
    wrap.innerHTML = `<div class="cages" role="radiogroup" aria-label="Cage">${f.choices.map((c) => `<button type="button" class="cage-opt" role="radio" data-v="${c}" title="${c}">
      <svg viewBox="0 0 26 26" aria-hidden="true">${CAGE_ICON[c] || ""}</svg><span>${c}</span></button>`).join("")}</div>`;
    wrap.addEventListener("click", (e) => { const b = e.target.closest("button"); if (b) setValue(n, b.dataset.v); });
    return { el: wrap, set: (v) => wrap.querySelectorAll("button").forEach((b) => {
      b.setAttribute("aria-checked", String(b.dataset.v === v));
      // a dock run needs a cage; "none" is a bare module, for hover runs only
      const off = b.dataset.v === "none" && b.dataset.v !== v && eff("task") === "dock";
      b.disabled = off;
      b.title = off ? "A bare module cannot dock. Set task to hover to fly one." : b.dataset.v;
    }) };
  }
  if (w === "switch") {
    wrap.innerHTML = `<button type="button" class="switch" role="switch" id="${id}"></button>`;
    const b = wrap.firstChild;
    b.addEventListener("click", () => setValue(n, b.getAttribute("aria-checked") !== "true"));
    return { el: wrap, set: (v) => b.setAttribute("aria-checked", String(!!v)) };
  }
  if (w === "checklist") {
    const opts = ["all", "none", ...f.selection];
    wrap.innerHTML = `<div class="chipset" role="group" aria-label="${esc(f.label)}">${opts.map((o) =>
      `<button type="button" class="chip" data-v="${o}">${esc(choiceLabel(o))}</button>`).join("")}</div>`;
    wrap.addEventListener("click", (e) => {
      const b = e.target.closest("button");
      if (!b) return;
      const v = b.dataset.v;
      if (v === "all" || v === "none") return setValue(n, [v]);
      const enabled = selection(f, eff(n));
      if (enabled.has(v)) enabled.delete(v); else enabled.add(v);
      if (n === "layers" && enabled.size) enabled.add("core");
      setValue(n, shortestSelection(f, enabled));
    });
    return { el: wrap, set: (v) => {
      const on = selection(f, v);
      for (const b of wrap.querySelectorAll("button")) {
        const name = b.dataset.v;
        const pressed = name === "all" ? on.size === f.selection.length : name === "none" ? !on.size : on.has(name);
        b.setAttribute("aria-pressed", String(pressed));
        b.disabled = name === "core" && on.has("core") && on.size > 1;
      }
    } };
  }
  if (w === "failure") return failureControl(wrap);
  if (w === "rows") return rowCounts(f, wrap, commit);
  if (w === "color") return colorControl(f, wrap, commit);
  if (w === "files") {
    wrap.className = "ctl wide";
    wrap.innerHTML = `<div class="files"></div>`;
    const box = wrap.firstChild;
    const draw = (v) => {
      box.innerHTML = (v || []).map((p, i) => `<div class="file"><code title="${esc(p)}">${esc(p)}</code><button type="button" data-rm="${i}" aria-label="Remove ${esc(p)}">${ICON.x}</button></div>`).join("")
        + `<select aria-label="Add a scenario to include"><option value="">${v?.length ? "Add another scenario…" : "Add scenarios to fly side by side…"}</option>${(S.lib || [])
          .filter((s) => s.folder.split("/").length === 2).map((s) => `<option value="${esc(s.path)}">${esc(s.folder)}/${esc(s.name)}</option>`).join("")}</select>`;
    };
    box.addEventListener("click", (e) => { const b = e.target.closest("[data-rm]"); if (b) setValue(n, eff(n).filter((_, i) => i !== +b.dataset.rm)); });
    box.addEventListener("change", (e) => { if (e.target.tagName === "SELECT" && e.target.value) setValue(n, [...eff(n), e.target.value]); });
    return { el: wrap, set: draw };
  }
  if (w === "segments" || w === "select") {
    const options = () => n === "layout" ? S.ui.cage_layouts[eff("cage")] || f.choices
      : f.kind === "bool" ? [true, false] : S.ui.choices[n] || f.choices;
    const encode = (v) => v == null ? "" : String(v);
    const decode = (s) => s === "" ? null : f.kind === "bool" ? s === "true" : f.type === "int" ? +s : s;
    const label = (v) => {
      if (v === "auto" && f.auto) return `Auto · ${choiceLabel(f.auto[eff("realism")])}`;
      if (v === null) return "Auto";
      if (typeof v === "boolean") return v ? "On" : "Off";
      return choiceLabel(v);
    };
    // triangle cages docked face to face never build hollow or frame (the outline of a face-docked shape is not connected)
    const why = (c) => n === "fill" && c !== "solid" && eff("cage") === "triangle" && eff("triangle_connect") === "face"
      ? "Does not build with face-docked triangles: the outline is not connected. Use edge docking, or solid." : "";
    const draw = (v) => {
      const list = [...options()];
      if (v != null && !list.includes(v)) list.push(v);
      if (f.nullable) list.unshift(null);
      const seg = w === "segments" || (n === "layout" && list.length <= 4);
      const focus = wrap.contains(document.activeElement) ? document.activeElement : null;
      if (list.length === 1) {
        wrap.innerHTML = `<span class="only">${esc(label(list[0]))}</span>`;
      } else if (seg) {
        wrap.innerHTML = `<div class="seg" id="${id}" role="radiogroup" aria-label="${esc(f.label)}">${list.map((c) =>
          `<button type="button" role="radio" data-v="${esc(encode(c))}" aria-checked="${c === v}" tabindex="${c === v ? 0 : -1}"${c !== v && why(c) ? ` disabled title="${esc(why(c))}"` : ""}>${esc(label(c))}</button>`).join("")}</div>`;
        if (focus) wrap.querySelector('[aria-checked="true"]')?.focus({ preventScroll: true });
      } else {
        wrap.innerHTML = `<select id="${id}">${list.map((c) =>
          `<option value="${esc(encode(c))}" ${c === v ? "selected" : ""}>${esc(label(c))}</option>`).join("")}</select>`;
        if (focus) wrap.firstChild.focus({ preventScroll: true });
      }
    };
    wrap.addEventListener("click", (e) => { const b = e.target.closest(".seg button"); if (b) setValue(n, decode(b.dataset.v)); });
    wrap.addEventListener("change", (e) => { if (e.target.tagName === "SELECT") setValue(n, decode(e.target.value)); });
    wrap.addEventListener("keydown", (e) => {
      const b = e.target.closest(".seg button");
      const delta = { ArrowLeft: -1, ArrowUp: -1, ArrowRight: 1, ArrowDown: 1 }[e.key];
      if (!b || !delta) return;
      e.preventDefault();
      const step = (x) => delta > 0 ? x.nextElementSibling || x.parentNode.firstElementChild
        : x.previousElementSibling || x.parentNode.lastElementChild;
      let to = step(b);
      while (to.disabled && to !== b) to = step(to);   // skip choices that cannot build
      if (to !== b) { to.click(); to.focus?.({ preventScroll: true }); }
    });
    return { el: wrap, set: draw };
  }
  const unit = f.unit ? UNIT[f.unit] || f.unit : "";
  const numeric = f.type === "int" || f.type === "float" || w === "scale";
  if (w === "vector") {
    wrap.innerHTML = `<div class="vec">${["x", "y", "z"].map((a, i) => `<label class="num" data-axis="${a}" ${unit ? `data-unit="${esc(unit)}"` : ""} style="--uw:${unit.length}ch"><input type="text" inputmode="decimal" aria-label="${esc(f.label)} ${a}" data-i="${i}"></label>`).join("")}</div>`;
    const ins = [...wrap.querySelectorAll("input")];
    const read = debounce(() => commit(parseList(f, ins.map((x) => x.value || "0").join(","))), 350);
    ins.forEach((x) => { x.addEventListener("input", read); x.addEventListener("change", () => read.now()); });
    return { el: wrap, set: (v) => ins.forEach((x, i) => { if (document.activeElement !== x) x.value = v?.[i] ?? ""; }) };
  }
  const isList = f.kind === "list";
  const wide = isList || w === "text" || !numeric;
  wrap.className = `ctl${wide && isList ? " wide" : ""}`;
  const ph = f.nullable ? (w === "seed" ? "Random" : "Auto") : "";
  wrap.innerHTML = numeric && !isList
    ? `<label class="num" ${unit ? `data-unit="${esc(unit)}"` : ""} style="--uw:${unit.length}ch"><input type="text" inputmode="decimal" id="${id}" placeholder="${ph}" autocomplete="off" spellcheck="false"></label>`
    : `<label class="num${isList ? "" : ""}" ${unit ? `data-unit="${esc(unit)}"` : ""} style="--uw:${unit.length}ch;${isList ? "width:100%" : ""}"><input type="text" id="${id}" placeholder="${isList ? "comma-separated" : ph}" autocomplete="off" spellcheck="false" style="text-align:left"></label>`;
  const input = wrap.querySelector("input");
  const read = () => {
    let result = isList ? parseList(f, input.value) : numeric ? parseNum(f, input.value)
      : { v: input.value === "" && f.nullable ? null : input.value };
    if (w === "scale") {
      if (!result.err && result.v > 0) result = { v: String(result.v) };
      else result = { err: "Enter a positive scale or choose Fit." };
    }
    if (!input.disabled) commit(result);
  };
  const later = debounce(read, 450);
  input.addEventListener("input", later);
  input.addEventListener("change", () => later.now());
  input.addEventListener("keydown", (e) => { if (e.key === "Enter") later.now(); });
  const mode = { scale: "Fit", seed: "Random", ceiling: "Off" }[w];
  let toggle, range;
  let lastManual = { scale: "1", seed: 0, ceiling: 2 }[w];
  if (mode) {
    toggle = document.createElement("button");
    toggle.type = "button";
    toggle.className = "chip";
    toggle.textContent = mode;
    wrap.append(toggle);
    toggle.addEventListener("click", () => {
      const on = toggle.getAttribute("aria-pressed") === "true";
      setValue(n, on ? lastManual : w === "scale" ? "fit" : null);
    });
  }
  if (w === "slider") {
    range = document.createElement("input");
    range.type = "range";
    range.min = f.min; range.max = f.max; range.step = f.step;
    range.setAttribute("aria-label", f.label);
    range.addEventListener("input", () => setValue(n, range.valueAsNumber));
    wrap.prepend(range);
  }
  return { el: wrap, set: (v) => {
    const modeOn = w === "scale" ? v === "fit" : v == null;
    if (toggle) {
      if (!modeOn) lastManual = v;
      toggle.setAttribute("aria-pressed", String(modeOn));
    }
    if (w === "ceiling" || w === "scale") input.disabled = modeOn;
    if (range) range.value = v;
    if (document.activeElement !== input) input.value = v == null || v === "fit" ? "" : Array.isArray(v) ? v.join(", ") : String(v);
  } };
}

function layoutSignature() {
  const fields = [...S.F.values()].filter((f) => ["module", "layout"].includes(f.group) || ["task", "include"].includes(f.name));
  return JSON.stringify(fields.map((f) => eff(f.name)));
}

function pickMission() {
  if (eff("task") !== "dock" || eff("include")?.length || S.previewScope !== layoutSignature()) return null;
  return S.pv?.missions[0] || null;
}

function pickedIds(mission) {
  const value = eff("fail_modules");
  if (Array.isArray(value)) return value;
  return mission?.edge || [];
}

function setPicking(on) {
  if (on && (!S.scene || !pickMission())) return;
  if (on === !!S.picking) return;
  S.picking = on;
  $("pv").dataset.picking = String(on);
  $("pv-pick").hidden = !on;
  $("pv-module").hidden = true;
  if (on) {
    S.beforePick = { playing: S.scene.playing, clock: S.scene.clock };
    setPlaying(false);
    S.scene.enterPickView(S.pv.keyframes.findIndex((k) => k.id === "dock"));
    $("pv").scrollIntoView({ block: "nearest", behavior: "instant" });
    $("pv-pick-done").focus({ preventScroll: true });
  } else if (S.beforePick && S.scene) {
    S.scene.leavePickView();
    S.scene.clock = Math.min(S.beforePick.clock, S.scene.total - 0.001);
    setPlaying(S.beforePick.playing);
    S.beforePick = null;
    S.rows.get("fail_modules")?.ctl.el.querySelector('[data-pick="preview"]')?.focus({
      preventScroll: !matchMedia("(max-width: 900px)").matches,
    });
  }
  syncControl("fail_modules");
}

function updateFailure(id) {
  const mission = pickMission();
  if (!mission || id < 0 || id >= mission.N) return;
  const ids = new Set(pickedIds(mission));
  if (ids.has(id)) ids.delete(id); else ids.add(id);
  setValue("fail_modules", [...ids].sort((a, b) => a - b));
}

function failureControl(wrap) {
  wrap.innerHTML = `<div class="failure-controls" id="f-fail_modules">
    <div class="failure-toolbar" aria-label="Failing module selection">
      <button class="btn" type="button" data-pick="preview" aria-pressed="false">Pick in preview</button>
      <div class="failure-presets">
        <button class="chip" type="button" data-pick="edge" title="Select the −x edge of the bottom layer">Edge</button>
        <button class="chip" type="button" data-pick="none">None</button>
        <button class="chip" type="button" data-pick="all">All</button>
        <button class="chip" type="button" data-pick="invert">Invert</button>
      </div>
      <span class="failure-count" aria-live="polite"></span>
    </div>
    <details class="failure-ids"><summary>Module IDs</summary><div class="chipset"></div></details>
  </div>`;
  const list = wrap.querySelector(".failure-ids"), grid = list.querySelector(".chipset");
  wrap.addEventListener("click", (event) => {
    const b = event.target.closest("button");
    if (!b) return;
    if (b.dataset.id != null) return updateFailure(+b.dataset.id);
    const mission = pickMission();
    switch (b.dataset.pick) {
      case "preview": setPicking(!S.picking); break;
      case "edge": setValue("fail_modules", "edge"); break;
      case "none": setValue("fail_modules", []); break;
      case "all": case "invert": {
        if (!mission) break;
        const previous = new Set(pickedIds(mission));
        const ids = Array.from({ length: mission.N }, (_, i) => i);
        setValue("fail_modules", b.dataset.pick === "all" ? ids : ids.filter((i) => !previous.has(i)));
        break;
      }
    }
  });
  const count = wrap.querySelector(".failure-count"), btn = (name) => wrap.querySelector(`[data-pick="${name}"]`);
  return { el: wrap, set: (value) => {
    const mission = pickMission(), ids = new Set(pickedIds(mission));
    const total = mission?.N || 0;
    const included = !!eff("include")?.length;
    const label = mission ? `${ids.size} of ${total} selected` : included
      ? "Choose failures in each included scenario." : "Waiting for the layout.";
    if (count.textContent !== label) count.textContent = label;
    if (S.picking) $("pv-pick-note").textContent = `Select modules · ${label}`;
    btn("preview").disabled = !mission || !S.scene;
    btn("preview").setAttribute("aria-pressed", String(!!S.picking));
    btn("edge").setAttribute("aria-pressed", String(value === "edge"));
    btn("none").setAttribute("aria-pressed", String(Array.isArray(value) && !ids.size));
    btn("all").setAttribute("aria-pressed", String(!!total && ids.size === total));
    for (const name of ["all", "invert"]) btn(name).disabled = !mission;
    for (const name of ["edge", "none"]) btn(name).disabled = included;
    list.hidden = !mission;
    if (grid.children.length !== total) grid.innerHTML = Array.from({ length: total }, (_, i) =>
      `<button class="chip" type="button" data-id="${i}" aria-label="Module ${i}">${i}</button>`).join("");
    for (const b of grid.children) b.setAttribute("aria-pressed", String(ids.has(+b.dataset.id)));
    S.scene?.pick(S.picking ? ids : null);
  } };
}

function rowCounts(f, wrap, commit) {
  wrap.classList.add("row-counts");
  const fields = document.createElement("ol");
  const add = document.createElement("button");
  add.className = "chip"; add.type = "button"; add.textContent = "Add row";
  wrap.append(fields, add);
  const display = (values) => {
    if (fields.children.length !== values.length) {
      fields.innerHTML = values.map((_, i) =>
        `<li><label>Row ${i + 1}<input type="number" min="1" step="1" data-row="${i}"></label>
          <button type="button" class="chip" data-remove="${i}" aria-label="Remove row ${i + 1}" ${values.length === 1 ? "disabled" : ""}>×</button></li>`).join("");
    }
    fields.querySelectorAll("input").forEach((input, i) => { if (document.activeElement !== input) input.value = values[i]; });
  };
  fields.addEventListener("change", () => commit(parseList({ ...f, min: 1 }, [...fields.querySelectorAll("input")].map((x) => x.value || "0").join(","))));
  fields.addEventListener("click", (event) => {
    const button = event.target.closest("[data-remove]");
    if (button) {
      setValue(f.name, eff(f.name).filter((_, i) => i !== +button.dataset.remove));
      fields.querySelector("input")?.focus({ preventScroll: true });
    }
  });
  add.addEventListener("click", () => {
    setValue(f.name, [...eff(f.name), 1]);
    fields.lastElementChild.querySelector("input").focus({ preventScroll: true });
  });
  return { el: wrap, set: display };
}

function colorControl(f, wrap, commit) {
  const channels = ["R", "G", "B", "A"];
  wrap.innerHTML = `<div class="color-input">
    <input type="color" aria-label="Cage color swatch">
    ${channels.map((channel) => `<label>${channel}<input type="number" min="0" max="1" step="0.01"
      aria-label="Cage color ${channel}"></label>`).join("")}
    <button type="button" class="chip">Auto</button></div>`;
  const [swatch, ...inputs] = wrap.querySelectorAll("input"), toggle = wrap.querySelector("button");
  const defaults = [0.54, 0.66, 0.70, 1];
  let custom = defaults;
  const hex = (rgb) => "#" + rgb.slice(0, 3).map((v) => Math.round(255 * v).toString(16).padStart(2, "0")).join("");
  const read = () => inputs.map((input) => parseNum({ ...f, min: 0, max: 1, nullable: false }, input.value));
  const update = (fromSwatch) => {
    const components = read();
    if (fromSwatch) swatch.value.slice(1).match(/../g).forEach((x, i) => { components[i] = { v: parseInt(x, 16) / 255 }; });
    const invalid = components.find((c) => c.err);
    commit(invalid || { v: components.map((c) => c.v) });
  };
  swatch.addEventListener("change", () => update(true));
  for (const input of inputs) input.addEventListener("change", () => update(false));
  toggle.addEventListener("click", () => setValue(f.name, eff(f.name) == null ? custom : null));
  return { el: wrap, set: (v) => {
    if (v) custom = v;
    swatch.value = hex(v ?? defaults);
    inputs.forEach((input, i) => { input.value = v?.[i] ?? defaults[i]; });
    toggle.setAttribute("aria-pressed", String(v == null));
  } };
}

// ------------------------------------------------------------------ form
function row(name) {
  const f = S.F.get(name), el = document.createElement("div");
  el.className = "fld"; el.dataset.name = name; el.dataset.kind = f.kind;
  if (f.widget) el.dataset.widget = f.widget;
  const ctl = control(f);
  el.innerHTML = `<div class="fld-label"><div class="row"><label for="f-${name}" title="${esc(f.label)}">${esc(f.label)}</label>${f.symbol ? '<span class="fld-sym" aria-hidden="true"></span>' : ""}
      <button type="button" class="info" aria-expanded="false" aria-label="About ${esc(f.label)}" title="What it does">${ICON.info}</button>
      <button type="button" class="reset" hidden aria-label="Reset ${esc(name)} to its default" title="Reset to the default">${ICON.reset}</button></div>
    <div class="fld-key"><code>${name}</code><span class="def"></span></div></div>`;
  el.append(ctl.el);
  el.insertAdjacentHTML("beforeend", `<p class="fld-why" hidden></p><p class="fld-err" hidden></p><p class="fld-help" hidden>${esc(f.help).replace(/`([^`]+)`/g, "<code>$1</code>")}</p>`);
  el.querySelector(".fld-help").insertAdjacentHTML("beforeend", ` <a class="fld-more" href="fields.html#${name}" data-more="${name}">More</a>`);
  if (f.symbol) tex(el.querySelector(".fld-sym"), f.symbol);
  const uses = (S.eqOf.get(name) || []).map((q) => q.note.replace(/ \(.*$/, "").replace(/[.:;].*$/, ""));
  if (uses.length) el.querySelector(".fld-help").insertAdjacentHTML("beforeend", `<span class="fld-uses">Enters: ${[...new Set(uses)].map(noteHtml).join("; ")}.</span>`);
  for (const [on, ev] of [[true, "mouseenter"], [true, "focusin"], [false, "mouseleave"], [false, "focusout"]]) el.addEventListener(ev, () => highlight(name, on));
  el.querySelector(".info").addEventListener("click", (e) => {
    const h = el.querySelector(".fld-help"), open = h.hidden; h.hidden = !open; e.currentTarget.setAttribute("aria-expanded", String(open));
  });
  el.querySelector(".reset").addEventListener("click", () => setValue(name, f.default));
  el.querySelector(".def").textContent = `default ${fmt(f, f.default)}`;
  S.rows.set(name, { el, ctl, f });
  return el;
}

// Equations of a section (config/ui.py EQUATIONS): typeset once, shown while their show-if rule holds; hovering or
// focusing a field that enters one highlights it.
function highlight(name, on) {
  for (const q of S.eqOf.get(name) || []) q.el.dataset.hl = String(on);
}

function eqBlock(s) {
  const box = document.createElement("div");
  box.className = "eqs";
  box.innerHTML = '<h3 class="eqs-title">Equations</h3>';
  s.equations.forEach((e, i) => {
    const card = document.createElement("div");
    card.className = "eq"; card.dataset.hl = "false";
    card.innerHTML = '<div class="eq-tex"></div><p class="eq-note"></p>';
    tex(card.querySelector(".eq-tex"), e.tex);
    card.querySelector(".eq-note").innerHTML = noteHtml(e.note);
    box.append(card);
    S.eqCards.push({ ...e, el: card });
    for (const n of e.fields) (S.eqOf.get(n) || S.eqOf.set(n, []).get(n)).push({ note: e.note, el: card });
  });
  return box;
}

function buildForm() {
  const host = $("sections"); host.innerHTML = "";
  S.eqOf = new Map(); S.eqCards = [];
  let tier = 0, eqFrom = 0;
  for (const s of S.ui.sections) {
    if (s.tier !== tier && s.tier > 1 && S.ui.sections.filter((x) => x.tier === s.tier).length > 1) {
      tier = s.tier;
      host.insertAdjacentHTML("beforeend", `<h2 class="tier" data-tier="${tier}">${esc(S.ui.tiers[tier])}</h2>`);
    }
    tier = s.tier;
    const sec = document.createElement("section");
    sec.className = "sec"; sec.dataset.id = s.id; sec.dataset.tier = s.tier;
    S.open[s.id] = s.open;
    sec.innerHTML = `<button type="button" class="sec-head" aria-expanded="${s.open}" ${s.tier === 1 ? 'tabindex="-1"' : ""}>
      <span class="sec-title">${esc(s.title)}</span><span class="sec-about">${esc(s.about)}</span><span class="badge" hidden></span>
      <svg class="chev" viewBox="0 0 20 20" aria-hidden="true"><path d="m6 8 4 4 4-4"/></svg></button><div class="sec-body"></div>`;
    const body = sec.querySelector(".sec-body"), names = [];
    sec.querySelector(".sec-body").id = `body-${s.id}`;
    sec.querySelector(".sec-head").setAttribute("aria-controls", `body-${s.id}`);
    eqFrom = S.eqCards.length;
    const eqBox = s.equations?.length ? eqBlock(s) : null;
    if (eqBox) body.append(eqBox);
    const add = (list, into) => {
      for (const n of list) {
        into.append(row(n)); names.push(n);
      }
    };
    add(s.fields, body);
    const subs = s.subs.map((b) => {
      const el = document.createElement("details");
      el.className = "sub";
      el.innerHTML = `<summary>${esc(b.title)} <span class="badge" hidden></span></summary>`;
      const before = names.length; add(b.fields, el); body.append(el);
      return { ...b, el, names: names.slice(before) };
    });
    sec.querySelector(".sec-head").addEventListener("click", () => {
      if (s.tier === 1 || S.q || S.changedOnly) return;
      S.open[s.id] = !S.open[s.id]; refresh();
    });
    host.append(sec);
    S.secs.push({ ...s, el: sec, names, subs, eqBox, eqs: S.eqCards.slice(eqFrom) });
  }
  host.insertAdjacentHTML("beforeend", `<p class="empty-search" id="no-match" hidden>No field matches. Search looks in names, labels and help.</p>`);
}

function syncControl(n) { const r = S.rows.get(n); if (r) r.ctl.set(eff(n)); }
function syncAll() { for (const n of S.rows.keys()) syncControl(n); $("about").value = S.comment; grow($("about")); }
function grow(ta) { ta.style.height = "auto"; ta.style.height = `${Math.min(ta.scrollHeight + 2, 150)}px`; }

function matchesQuery(n) {
  if (!S.q) return true;
  const f = S.F.get(n), hay = `${n} ${f.label} ${f.help}`.toLowerCase();
  return S.q.toLowerCase().split(/\s+/).filter(Boolean).every((w) => hay.includes(w));
}

function refreshRow(n, ctx = {}) {
  const r = S.rows.get(n); if (!r) return false;
  const ch = changed(n), active = ctx.active ?? true, rl = S.ui.show[n];
  const ok = active && rule(rl);
  const filtering = S.q || S.changedOnly;
  const show = filtering ? (matchesQuery(n) && (!S.changedOnly || ch)) : ok || ch;
  r.el.hidden = !show;
  r.el.dataset.changed = String(ch);
  r.el.dataset.inactive = String(!ok);
  r.el.querySelector(".reset").hidden = !ch;
  const why = r.el.querySelector(".fld-why");
  const reason = !ok ? (ctx.why || (rl ? ruleText(rl) : "")) : "";
  why.hidden = !(show && reason);
  why.textContent = reason ? `Not used now: needs ${reason}.` : "";
  const err = S.fieldErr[n] || S.markErr[n];
  r.el.dataset.error = String(!!err);
  const e = r.el.querySelector(".fld-err"); e.hidden = !err; e.textContent = err || "";
  return show;
}

function refresh() {
  const filtering = S.q || S.changedOnly;
  let any = false, total = 0;
  const tierShown = {};
  for (const s of S.secs) {
    const sOk = rule(s.show);
    let shown = 0, nChanged = 0;
    for (const n of s.fields) { if (refreshRow(n, { active: sOk, why: s.show && ruleText(s.show) })) shown++; if (changed(n)) nChanged++; }
    for (const b of s.subs) {
      const bOk = sOk && rule(b.show);
      let bShown = 0, bChanged = 0;
      for (const n of b.names) {
        if (refreshRow(n, { active: bOk, why: !sOk ? ruleText(s.show) : b.show && ruleText(b.show) })) bShown++;
        if (changed(n)) bChanged++;
      }
      nChanged += bChanged;
      const badge = b.el.querySelector(".badge");
      badge.hidden = !bChanged;
      badge.textContent = `${bChanged} changed`;
      if (filtering && bShown && !b.el.open) { b.el.open = true; b.el.dataset.filtered = "true"; }
      if (!filtering && b.el.dataset.filtered) { b.el.open = false; delete b.el.dataset.filtered; }
      b.el.hidden = !bShown; shown += bShown;
    }
    for (const q of s.eqs) q.el.hidden = !sOk || !rule(q.show);
    if (s.eqBox) s.eqBox.hidden = s.eqs.every((q) => q.el.hidden);
    total += nChanged;
    const visible = filtering ? shown > 0 : s.tier === 1 || sOk || nChanged > 0;
    s.el.hidden = !visible;
    s.el.dataset.open = String(filtering || s.tier === 1 || !!S.open[s.id]);
    s.el.querySelector(".sec-head").setAttribute("aria-expanded", s.el.dataset.open);
    const badge = s.el.querySelector(".badge");
    badge.hidden = !nChanged || s.tier === 1; badge.textContent = `${nChanged} changed`;
    if (visible) { any = true; tierShown[s.tier] = true; }
  }
  for (const h of document.querySelectorAll(".tier")) h.hidden = !tierShown[h.dataset.tier];
  $("no-match").hidden = any;
  $("changed-count").textContent = total ? `${total} changed` : "All defaults";
  // control states that depend on other fields (layout choices follow the cage)
  syncControl("layout");
  syncControl("cage");
  syncControl("fill");
  syncControl("fail_modules");
  hiddenNote();
}

function hiddenNote() {
  const set = Object.keys(S.values).filter((n) => !S.rows.has(n));
  const el = $("yaml-extra");
  el.hidden = !set.length;
  el.innerHTML = set.length ? `Also set in this YAML, not in the form: ${set.map((n) => `<code>${esc(n)}: ${esc(fmt(S.F.get(n), S.values[n]))}</code>`).join(", ")}.
    ${set.some((n) => ["gui", "plot", "live_plot", "plume"].includes(n)) ? "Runs from this page are headless: gui, plot, live_plot and plume are switched off." : ""}` : "";
}

// ------------------------------------------------------------------ YAML <-> form
function scheduleYaml() {
  S.seq.parse++;
  S.seq.pv++;
  S.configPending = true;
  runDisabled(true);
  toYaml(++S.seq.yaml);
}

const toYaml = debounce(async (seq) => {
  if (seq !== S.seq.yaml) return;
  let out;
  try { out = await api("yaml", { values: S.values, comment: S.comment }); } catch (e) { return note(`Could not write the YAML: ${e.message}`); }
  if (seq !== S.seq.yaml) return;
  for (const [n, m] of Object.entries(out.errors || {})) S.fieldErr[n] = m;
  setYamlText(out.yaml);
  S.yamlErr = null; showYamlError();
  refresh();
  schedulePreview();
}, 220);

function setYamlText(text) {
  S.yaml = text;
  const ta = $("yaml");
  if (ta.value !== text) ta.value = text;
  lines();
  try { if (text !== S.fromRun) localStorage.setItem(DRAFT, text); } catch { /* storage off */ }
}
function lines() {
  const ta = $("yaml"), n = Math.max(ta.value.split("\n").length, 1);
  $("yaml-lines").textContent = Array.from({ length: n }, (_, i) => i + 1).join("\n");
  ta.style.height = "auto"; ta.style.height = `${ta.scrollHeight}px`;
}

const fromYaml = debounce(async (text, seq, { flashChanged = false } = {}) => {
  if (seq !== S.seq.parse) return;
  let out;
  try { out = await api("parse", { yaml: text }); } catch (e) { out = { ok: false, error: e.message }; }
  if (seq !== S.seq.parse) return;
  if (S.picking) setPicking(false);
  S.yaml = text;
  try { if (text !== S.fromRun) localStorage.setItem(DRAFT, text); } catch { /* storage off */ }
  if (!out.ok) { S.yamlErr = out.error; showYamlError(); schedulePreview(); return; }
  const before = { ...S.values };
  S.values = out.values; S.comment = out.comment || ""; S.fieldErr = {}; S.yamlErr = null;
  showYamlError(); syncAll(); refresh(); headline();
  if (flashChanged) for (const n of new Set([...Object.keys(before), ...Object.keys(S.values)])) if (!same(before[n], S.values[n])) flash(n);
  schedulePreview();
}, 350);

function showYamlError() {
  const el = $("yaml-error");
  el.hidden = !S.yamlErr; el.textContent = S.yamlErr ? `Not applied: ${S.yamlErr}` : "";
  $("yaml-box").dataset.error = String(!!S.yamlErr);
  if (S.yamlErr) openYaml(true);
}
function openYaml(open) {
  $("yaml-box").dataset.open = String(open); $("yaml-body").hidden = !open; $("yaml-head").setAttribute("aria-expanded", String(open));
  if (open) lines();
}

function loadText(text, how = "") {
  setYamlText(text); S.seq.yaml++; S.seq.pv++;
  S.configPending = true;
  runDisabled(true);
  fromYaml.now(text, ++S.seq.parse, { flashChanged: true });
  if (how) note(how);
}

// ------------------------------------------------------------------ preview
function schedulePreview() {
  preview(++S.seq.pv);
}

// Mark the fields a build error names. A word counts when it is a field name or its plural ("cages" -> cage); the
// "(check rows, frame ...)" hints at the end only suggest where to look, so they mark nothing.
function markErrors(msg) {
  const named = msg.split(/\((?:check|try|see)\b/i)[0].toLowerCase().match(/[a-z][a-z0-9_]*/g) || [];
  const words = new Set(named);
  const short = msg.length > 160 ? `${msg.slice(0, 160)}…` : msg;
  // a field is named by its own word or its plural ("cages" marks cage), never by a stem of another word
  for (const n of S.F.keys()) if (n.length > 2 && (words.has(n) || words.has(`${n}s`) || words.has(`${n}es`))) S.markErr[n] = short;
}

const preview = debounce(async (seq) => {
  if (seq !== S.seq.pv) return;
  const pv = $("pv"), scope = layoutSignature();
  pv.dataset.busy = "true";
  S.match = null; drawRun();
  let out;
  try { out = await api("preview", { yaml: S.yaml }); } catch (e) { out = { ok: false, error: e.message }; }
  if (seq !== S.seq.pv) return;
  pv.dataset.busy = "false";
  S.markErr = {};
  if (!out.ok) {
    S.configPending = false;
    pv.dataset.pv = "error";
    if (S.picking) setPicking(false);
    S.previewScope = null;
    $("pv-error").hidden = false; $("pv-error-text").textContent = out.error;
    markErrors(out.error);
    $("pv-error-hint").hidden = !Object.keys(S.markErr).length;
    refresh(); headline(); runDisabled(true);
    return;
  }
  S.configPending = false;
  $("pv-error").hidden = true; pv.dataset.pv = "ready"; runDisabled(S.runBusy || !!Object.keys(S.fieldErr).length);
  S.pv = out;
  S.previewScope = scope;
  if (S.scene?.set(out) ?? true) { S.kf = -1; chips(); }
  else chipsTimes();
  facts(); headline(); refresh();
  checkMatch(++S.seq.match);
}, 280);

// Has an identical scenario been simulated already? (POST /api/match; the answer turns Run into Open run.)
async function checkMatch(seq) {
  if (!S.gallery) return;
  let out;
  try { out = await api("match", { yaml: S.yaml }); } catch { return; }
  if (seq !== S.seq.match) return;                        // the scenario changed meanwhile
  setMatch(out.match);
}
function setMatch(m) { S.match = m; drawRun(); }
function runDisabled(v) { $("run").disabled = v; $("run-again").disabled = v; }
function drawRun() {
  const m = S.match, note = $("run-exists");
  $("run-label").textContent = m ? "Open run" : "Run";
  $("run-again").hidden = !m;
  $("run").title = m ? "An identical run exists: open it (Ctrl+Enter)" : "Run this scenario (Ctrl+Enter)";
  note.hidden = !m;
  if (m) note.innerHTML = `Already simulated: <b>${esc(m.title)}</b> (${m.passed ? "passed" : "failed"})${m.exact ? "" : " (approximately: rebuilt from an older run)"}`;
}
function suggestName() {                                  // "box/3x3: ..." -> "box 3x3", else cage and layout; plus fail, circle
  const head = S.comment.split("\n")[0].split(":")[0].trim();
  const hover = eff("task") === "hover";
  const base = head && head.length <= 48 && !/\s/.test(head) ? head.replace(/[\/_]+/g, " ") : (hover ? `hover ${eff("cage")}` : `${eff("cage")} ${eff("layout")}`);
  const more = hover ? [] : [eff("failure") === true && "fail", eff("circle") === true && "circle"].filter(Boolean);
  return [base, ...more.filter((x) => !base.split(" ").includes(x))].join(" ");
}
function drawNamePlaceholder() { if (S.F.size) $("run-name").placeholder = suggestName() || "box 3x3 circle"; }

function facts() {
  const s = S.pv.summary, m = S.pv.missions;
  const what = m.length > 1 ? `${m.length} scenarios side by side` : s.task === "hover" ? `hover · ${m[0].what} cage` : `${m[0].layout} of ${m[0].what}${m[0].what.includes("tiling") ? "" : " cages"}`;
  const item = (dt, dd, cls = "") => `<div><dt>${dt}</dt><dd class="${cls}">${dd}</dd></div>`;
  $("pv-facts").innerHTML = `<div class="pv-name">${esc(what)}</div><dl class="pv-stats">${item("Modules", s.modules)}${s.task === "dock" ? item("Docked pairs", s.pairs) : ""}${s.failing ? item("Failing", s.failing, "fail") : ""}${item("Planned", secs(s.planned_s))}${item("Simulator", esc(eff("sim")))}${item("Realism", esc(eff("realism")))}</dl>`;
}
function headline() {
  drawNamePlaceholder();
  const s = S.pv?.summary, title = S.comment.split("\n")[0]?.trim();
  $("headline").textContent = [title || "Untitled scenario", s ? `${s.modules} module${s.modules === 1 ? "" : "s"} · ${secs(s.planned_s)} planned` : ""].filter(Boolean).join("  ·  ");
}

function chips() {
  $("kf-chips").innerHTML = S.pv.keyframes.map((k, i) => `<li><button type="button" class="kf-chip" data-k="${i}" data-kind="${k.id}" title="${esc(k.detail || k.label)}">
    <span class="n">${i + 1}</span><span class="l">${esc(k.label)}</span><span class="t">${k.t == null ? "–" : `${secs(k.t)}`}</span></button></li>`).join("");
}
function chipsTimes() {
  const bs = document.querySelectorAll(".kf-chip");
  S.pv.keyframes.forEach((k, i) => { const t = bs[i]?.querySelector(".t"); if (t) t.textContent = k.t == null ? "–" : secs(k.t); bs[i].title = k.detail || k.label; });
}
function onTick(w) {
  const bs = document.querySelectorAll(".kf-chip");
  if (w.k !== S.kf) {
    bs.forEach((b, i) => (i === w.k ? b.setAttribute("aria-current", "step") : b.removeAttribute("aria-current")));
    S.kf = w.k;
    const k = S.pv.keyframes[w.k];
    $("pv-note").innerHTML = k ? `<b>${esc(k.label)}</b>${k.t != null ? ` at ${secs(k.t)}` : ""}${k.detail ? ` · ${esc(k.detail)}` : ""}` : "";
    const b = bs[w.k]; if (b) { const strip = $("kf-chips"); const l = b.offsetLeft - strip.offsetLeft; if (l < strip.scrollLeft || l + b.offsetWidth > strip.scrollLeft + strip.clientWidth) strip.scrollLeft = l - 8; }
  }
  bs[w.k]?.style.setProperty("--p", w.frac.toFixed(3));
}

// ------------------------------------------------------------------ library and files
async function library() {
  if (!S.lib) S.lib = (await api("scenarios")).scenarios;
  return S.lib;
}
function strip(about, s) { return about.replace(new RegExp(`^${(s.folder ? `${s.folder}/` : "") + s.name}:\\s*`), ""); }
async function openLibrary() {
  closeMenu();
  const dlg = $("lib");
  dlg.showModal();
  $("lib-q").value = ""; drawLibrary("");
  $("lib-q").focus();
}
async function drawLibrary(q) {
  const lib = await library(), words = q.toLowerCase().split(/\s+/).filter(Boolean);
  const hit = lib.filter((s) => words.every((w) => `${s.path} ${s.about}`.toLowerCase().includes(w)));
  const groups = new Map();
  for (const s of hit) { const g = s.folder || "scenarios"; if (!groups.has(g)) groups.set(g, []); groups.get(g).push(s); }
  const study = (s) => /^(studies|physics|realism)/.test(s.folder) && !/hover|pair|sweep|step|static|jitter/.test(s.name);
  $("lib-list").innerHTML = groups.size ? [...groups].map(([g, ss]) => `<h2>${esc(g)}</h2>${ss.map((s) => `<button type="button" class="lib-item" data-path="${esc(s.path)}" data-study="${study(s)}">
    <b>${esc(s.name)}</b><span title="${esc(s.about)}">${esc(strip(s.about, s))}</span></button>`).join("")}`).join("")
    : `<p class="empty-search">Nothing in the library matches “${esc(q)}”.</p>`;
}
async function importPath(path) {
  try {
    const { yaml } = await api(`scenario?path=${encodeURIComponent(path)}`);
    loadText(yaml);
    S.importedFrom = path;
  } catch (e) { note(`Could not import ${path}: ${e.message}`); }
}
async function importRun(id) {                  // ?run=<id>: the scenario a gallery run was recorded from
  try {
    const out = await api(`run-scenario?id=${encodeURIComponent(id)}`);
    S.fromRun = out.yaml;                         // the draft in localStorage is kept until the text is edited
    loadText(out.yaml, `Loaded from run ${id}` + (out.exact ? "" : `; approximate: rebuilt from ${out.source}`));
  } catch (e) { note(`Could not load run ${id}: ${e.message}`); loadText(S.draft0); }
}
function closeMenu() { $("import-menu").hidden = true; $("import").setAttribute("aria-expanded", "false"); }

function exportYaml() {
  const head = S.comment.split("\n")[0].split(":")[0].trim();
  const name = (head && head.length < 60 ? head : "scenario").replace(/[^A-Za-z0-9._-]+/g, "-").replace(/^-+|-+$/g, "") || "scenario";
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([S.yaml], { type: "text/yaml" }));
  a.download = `${name}.yaml`; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

function note(text) { $("pv-note").textContent = text; }

// ------------------------------------------------------------------ runs
async function run({ force = false } = {}) {
  if (S.runBusy || $("run").disabled) return;
  if (S.match && !force) { location.href = `index.html?r=${encodeURIComponent(S.match.id)}`; return; }
  S.runBusy = true; runDisabled(true);
  try {
    const out = await api("run", { yaml: S.yaml, name: $("run-name").value.trim() || suggestName(), ...(force ? { force: true } : {}) });
    if (out.existing) { setMatch(out.existing); return; }   // simulated since the last check
    const { job } = out;
    S.jobs = [job, ...S.jobs.filter((j) => j.id !== job.id)];
    S.jobsOpen = true; drawJobs(); pollJobs();
  } catch (e) {
    S.jobs = [{ id: `err-${Date.now()}`, name: "Could not start", status: "error", wall_s: 0, log_tail: [e.message], started: Date.now() / 1000 }, ...S.jobs];
    drawJobs();
  } finally { S.runBusy = false; runDisabled(S.configPending || $("pv").dataset.pv !== "ready" || !!Object.keys(S.fieldErr).length); }
}
let pollTimer = null;
async function pollJobs() {
  clearTimeout(pollTimer);
  try {
    const { jobs } = await api("jobs");
    const local = S.jobs.filter((j) => j.status === "error" && String(j.id).startsWith("err-"));
    S.jobs = [...local, ...jobs].sort((a, b) => b.started - a.started);
    drawJobs();
  } catch { /* server gone: keep the last state */ }
  if (S.jobs.some((j) => j.status === "running")) pollTimer = setTimeout(pollJobs, 1000);
}
const STATUS = { running: "Running", passed: "Passed", failed: "Failed", cancelled: "Cancelled", error: "Error" };
function drawJobs() {
  const box = $("jobs"), list = $("jobs-list");
  box.hidden = !S.jobs.length;
  box.dataset.open = String(S.jobsOpen !== false);
  const running = S.jobs.filter((j) => j.status === "running").length;
  $("jobs-title").textContent = running ? `Runs · ${running} running` : `Runs · ${S.jobs.length}`;
  const openLogs = new Set([...list.querySelectorAll(".job-log:not([hidden])")].map((x) => x.dataset.id));
  const logScroll = new Map([...list.querySelectorAll(".job-log")].map((x) => [x.dataset.id, x.scrollTop]));
  const gallery = S.gallery;
  list.innerHTML = S.jobs.map((j) => {
    const p = j.progress, sim = j.sim_t != null ? `sim ${secs(j.sim_t)}${j.planned_s ? ` of ~${secs(j.planned_s)}` : ""}` : "";
    const done = j.status !== "running";
    const open = j.run_id != null && gallery ? `<a class="btn primary" href="index.html?r=${encodeURIComponent(j.run_id)}">Open replay</a>` : "";
    const where = !done || open || !j.folder ? "" : gallery || j.status !== "passed"
      ? `<span class="job-path">${j.status === "passed" ? "Run folder" : "No replay; run folder"}: <code>${esc(j.folder)}</code></span>`
      : `<span class="job-path">This server shows one run, not a gallery. Open it with <code>python simulate.py --task replay --replay_dir ${esc(j.folder)}</code></span>`;
    return `<li class="job" data-status="${j.status}" data-id="${esc(j.id)}">
      <div class="job-top"><span class="job-name" title="${esc(j.folder || "")}">${esc(j.name)}</span><span class="job-status">${STATUS[j.status] || j.status}${j.exit_code != null && j.status === "failed" ? ` (exit ${j.exit_code})` : ""}</span></div>
      ${j.status === "running" || p != null ? `<div class="bar" ${p == null ? 'data-indeterminate="true"' : ""} role="progressbar" aria-valuemin="0" aria-valuemax="1" ${p != null ? `aria-valuenow="${p}"` : ""} style="--p:${p ?? 0}"><i></i></div>` : ""}
      <div class="job-meta"><span>${secs(j.wall_s)} wall</span>${sim ? `<span>${sim}</span>` : ""}${p != null && !done ? `<span>${Math.round(100 * p)} % (estimate)</span>` : ""}</div>
      <div class="job-actions">${open}${done && gallery ? `<a class="btn" href="./">Open gallery</a>` : ""}${j.status === "running" ? `<button type="button" class="btn" data-cancel="${esc(j.id)}">Cancel</button>` : ""}
        ${j.log_tail?.length ? `<button type="button" class="btn" data-log="${esc(j.id)}" aria-expanded="${openLogs.has(j.id)}">Log</button>` : ""}</div>
      ${where}
      <pre class="job-log" data-id="${esc(j.id)}" ${openLogs.has(j.id) || j.status === "error" ? "" : "hidden"}>${esc((j.log_tail || []).join("\n"))}</pre></li>`;
  }).join("");
  for (const x of list.querySelectorAll(".job-log")) { const s = logScroll.get(x.dataset.id); x.scrollTop = s ?? x.scrollHeight; }
}

// ------------------------------------------------------------------ fields reference drawer
// /fields.html (docs/fields.html, same sections as the form) in an iframe; "More" in a field's info panel jumps to it.
function openFields(anchor, { focus = true } = {}) {
  const d = $("drawer"), frame = $("drawer-frame");
  S.drawerOpener = document.activeElement;
  d.hidden = false; $("fields-btn").setAttribute("aria-expanded", "true");
  const url = "fields.html?embed=1";
  if (!frame.dataset.loaded) {                       // not loaded yet: a hash set now would land on about:blank
    frame.addEventListener("load", () => { frame.dataset.loaded = "1"; }, { once: true });
    frame.src = anchor ? `${url}#${anchor}` : url;
  } else if (anchor) {
    try { const w = frame.contentWindow; w.location.hash = ""; w.location.hash = anchor; } catch { frame.src = `${url}#${anchor}`; }
  }
  try { localStorage.setItem(DRAWER_KEY, "1"); } catch { /* storage off */ }
  if (focus) {
    $("drawer-close").focus();
    frame.addEventListener("load", () => { try { frame.contentWindow.focus(); } catch { /* keep the close button */ } }, { once: true });
  }
}
function closeFields() {
  $("drawer").hidden = true; $("fields-btn").setAttribute("aria-expanded", "false");
  try { localStorage.setItem(DRAWER_KEY, "0"); } catch { /* storage off */ }
  const back = S.drawerOpener && document.contains(S.drawerOpener) && S.drawerOpener !== document.body ? S.drawerOpener : $("fields-btn");
  back.focus(); S.drawerOpener = null;
}
function wireDrawer() {
  $("fields-btn").addEventListener("click", () => ($("drawer").hidden ? openFields() : closeFields()));
  $("drawer-close").addEventListener("click", closeFields);
  addEventListener("message", (e) => { if (e.origin === location.origin && e.data === "close-fields" && !$("drawer").hidden) closeFields(); });
  $("sections").addEventListener("click", (e) => {
    const a = e.target.closest("[data-more]");
    if (a) { e.preventDefault(); openFields(a.dataset.more); }
  });
  try { if (localStorage.getItem(DRAWER_KEY) === "1") openFields(null, { focus: false }); } catch { /* storage off */ }
}

// ------------------------------------------------------------------ wiring
function wire() {
  const canvas = $("pv-canvas"), tag = $("pv-module");
  let pointer = null;
  canvas.addEventListener("pointerdown", (e) => {
    if (e.isPrimary && e.button === 0) pointer = [e.pointerId, e.clientX, e.clientY];
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!S.picking) return;
    const hit = S.scene.moduleAt(e.clientX, e.clientY);
    S.scene.hoverModule(hit?.i);
    tag.hidden = !hit;
    if (hit) {
      const rect = $("pv-view").getBoundingClientRect();
      tag.textContent = `Module ${hit.i}`;
      tag.style.left = `${Math.min(e.clientX - rect.left + 12, rect.width - 84)}px`;
      tag.style.top = `${Math.min(e.clientY - rect.top + 12, rect.height - 30)}px`;
    }
  });
  canvas.addEventListener("pointerleave", () => { tag.hidden = true; S.scene?.hoverModule(null); });
  canvas.addEventListener("pointercancel", () => { pointer = null; });
  canvas.addEventListener("pointerup", (e) => {
    if (!pointer || pointer[0] !== e.pointerId) return;
    const moved = Math.hypot(pointer[1] - e.clientX, pointer[2] - e.clientY);
    pointer = null;
    if (!S.picking || moved > 6) return;
    const hit = S.scene.moduleAt(e.clientX, e.clientY);
    if (hit) updateFailure(hit.i);
  });
  $("pv-pick-done").addEventListener("click", () => setPicking(false));
  $("theme").addEventListener("click", toggleTheme);
  $("q").addEventListener("input", () => { S.q = $("q").value.trim(); refresh(); });
  $("changed-only").addEventListener("click", (e) => { S.changedOnly = !S.changedOnly; e.currentTarget.setAttribute("aria-pressed", String(S.changedOnly)); refresh(); });
  $("about").addEventListener("input", () => { S.comment = $("about").value; grow($("about")); headline(); scheduleYaml(); });
  $("yaml-head").addEventListener("click", () => openYaml($("yaml-box").dataset.open !== "true"));
  const ta = $("yaml");
  ta.addEventListener("input", () => {
    lines(); S.seq.yaml++; S.seq.pv++;
    S.configPending = true;
    runDisabled(true);
    fromYaml(ta.value, ++S.seq.parse);
  });
  ta.addEventListener("keydown", (e) => {
    if (e.key !== "Tab" || e.shiftKey) return;
    e.preventDefault();
    const a = ta.selectionStart; ta.setRangeText("  ", a, ta.selectionEnd, "end");
    ta.dispatchEvent(new Event("input"));
  });
  $("import").addEventListener("click", (e) => {
    e.stopPropagation();
    const open = $("import-menu").hidden; $("import-menu").hidden = !open; $("import").setAttribute("aria-expanded", String(open));
    if (open) $("import-library").focus();
  });
  document.addEventListener("click", (e) => { if (!e.target.closest(".menu-wrap")) closeMenu(); });
  $("import-library").addEventListener("click", openLibrary);
  $("import-file").addEventListener("click", () => { closeMenu(); $("file").click(); });
  $("file").addEventListener("change", async (e) => {
    const f = e.target.files[0]; if (!f) return;
    loadText(await f.text(), `Imported ${f.name}. Its include paths are read relative to the codebase folder.`);
    e.target.value = "";
  });
  $("lib-q").addEventListener("input", () => drawLibrary($("lib-q").value));
  $("lib-q").addEventListener("keydown", (e) => { if (e.key === "Enter") { e.preventDefault(); $("lib-list").querySelector(".lib-item")?.click(); } });
  $("lib-list").addEventListener("click", (e) => { const b = e.target.closest(".lib-item"); if (b) { $("lib").close(); importPath(b.dataset.path); } });
  $("lib").addEventListener("click", (e) => { if (e.target === $("lib")) $("lib").close(); });
  $("export").addEventListener("click", exportYaml);
  $("run").addEventListener("click", () => run());
  $("run-again").addEventListener("click", () => run({ force: true }));
  $("run-name").addEventListener("input", () => { try { localStorage.setItem(NAME_KEY, $("run-name").value); } catch { /* storage off */ } });
  wireDrawer();
  $("kf-play").addEventListener("click", () => { if (S.scene && !S.picking) setPlaying(!S.scene.playing); });
  $("kf-chips").addEventListener("click", (e) => { const b = e.target.closest(".kf-chip"); if (b) { S.scene?.goto(+b.dataset.k); } });
  $("jobs-head").addEventListener("click", () => { S.jobsOpen = S.jobsOpen === false; drawJobs(); });
  $("jobs-list").addEventListener("click", async (e) => {
    const c = e.target.closest("[data-cancel]"), l = e.target.closest("[data-log]");
    if (c) { c.disabled = true; try { await api(`jobs/${c.dataset.cancel}/cancel`, {}); } catch (err) { note(err.message); } pollJobs(); }
    if (l) { const pre = $("jobs-list").querySelector(`.job-log[data-id="${l.dataset.log}"]`); pre.hidden = !pre.hidden; l.setAttribute("aria-expanded", String(!pre.hidden)); if (!pre.hidden) pre.scrollTop = pre.scrollHeight; }
  });
  addEventListener("keydown", (e) => {
    if (e.key === "Escape" && !$("drawer").hidden) { e.preventDefault(); closeFields(); return; }
    if (e.key === "Escape" && S.picking) { e.preventDefault(); setPicking(false); return; }
    const typing = e.target.closest("input, textarea, select, [contenteditable]");
    if ((e.ctrlKey || e.metaKey) && e.key === "Enter") { e.preventDefault(); run(); return; }
    if (typing) { if (e.key === "Escape" && e.target === $("q")) { $("q").value = ""; S.q = ""; refresh(); $("q").blur(); } return; }
    if (e.key === "/") { e.preventDefault(); $("q").focus(); }
    else if (e.key === "l" || e.key === "L") { e.preventDefault(); openLibrary(); }
    else if (e.key === " " && S.scene && !S.picking && !e.target.closest("button, a")) { e.preventDefault(); setPlaying(!S.scene.playing); }
    else if (e.key === "Escape") closeMenu();
  });
}
function setPlaying(on) {
  S.scene?.setPlaying(on);
  $("kf-play").dataset.playing = String(on); $("kf-play").setAttribute("aria-label", on ? "Pause" : "Play");
}

async function main() {
  initTheme();
  try {
    S.scene = new Scene($("pv-canvas"), $("pv-view"), onTick);
  } catch (error) {
    console.warn("3-D preview is unavailable", error);
    $("pv-note").textContent = "3-D preview unavailable in this browser. Use the module ID list to select failures.";
    $("kf-play").disabled = true;
  }
  setPlaying(!matchMedia("(prefers-reduced-motion: reduce)").matches);
  try {
    const [fields, g] = await Promise.all([api("fields"), fetch("gallery.json").then((r) => r.json()).catch(() => ({}))]);
    for (const f of fields.fields) S.F.set(f.name, f);
    S.ui = fields.ui; S.gallery = !!g.gallery;
  } catch (e) {
    $("headline").textContent = `Could not read the fields (${e.message}).`; $("sim").dataset.state = "error"; throw e;
  }
  if (!S.gallery) { $("back").hidden = true; }
  await library().catch(() => null);
  buildForm(); wire();
  let start = NEW;
  try { start = localStorage.getItem(DRAFT) || NEW; } catch { /* storage off */ }
  S.draft0 = start;
  if (!params.get("run") && !params.get("s")) { try { $("run-name").value = localStorage.getItem(NAME_KEY) || ""; } catch { /* storage off */ } }
  if (params.get("run")) await importRun(params.get("run"));
  else if (params.get("s")) await importPath(params.get("s"));
  else loadText(start);
  pollJobs();
  $("sim").dataset.state = "ready";
}
main();
