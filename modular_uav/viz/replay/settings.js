// Every setting of a scenario as a control (config/ui.py: GET api/fields), the rules between them, and the settings file they
// stand for. The Fly page (simulate.js) decides where a setting is shown; `page` is how this module calls back.
import { $, api, esc, simName } from "./shared.js";
import { sound } from "./sound.js";
import { pathControl } from "./waypoints.js";

export const page = { preview() {}, drone() {}, loaded() {}, note() {}, ready() {}, playing() {}, refreshed() {}, wrong() {}, often() {} };
export const debounce = (fn, ms) => { let t; const d = (...a) => { clearTimeout(t); t = setTimeout(() => fn(...a), ms); }; d.now = (...a) => { clearTimeout(t); return fn(...a); }; return d; };
export const tex = (el, src) => {
  if (!window.katex) { el.textContent = src; return; }
  try { window.katex.render(src, el, { output: "mathml", throwOnError: false }); } catch { el.textContent = src; }
};
// Plain-text equation notes -> HTML: Greek names, name_sub subscripts and x^2 superscripts.
const GREEK = { tau: "τ", omega: "ω", lambda: "λ", mu: "μ", rho: "ρ", zeta: "ζ", theta: "θ", alpha: "α", psi: "ψ", sigma: "σ", eta: "η", pi: "π" };
export const noteHtml = (t) => esc(t).replace(/\b(tau|omega|lambda|mu|rho|zeta|theta|alpha|psi|sigma|eta|pi)(?![A-Za-z0-9])/g, (_, g) => GREEK[g])
  .replace(/(?<![A-Za-z0-9_])([A-Za-zτωλμρζθαψση]+)_([A-Za-z0-9]+)\b(?!_)/g, "$1<sub>$2</sub>").replace(/\^(-?\d+)/g, "<sup>$1</sup>");
export const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
export const secs = (s) => (s == null ? "–" : s >= 100 ? `${Math.round(s)} s` : `${(+s).toFixed(1)} s`);
export const UNIT = { "m^2": "m²", "m/s^2": "m/s²", "m/s^3": "m/s³", "kg/m^3": "kg/m³", "rad/s^2": "rad/s²", "m^2/s": "m²/s", "kg m^2": "kg m²", "s^-1": "s⁻¹", "s^-2": "s⁻²", "s^-3": "s⁻³", "rad/s/sqrt(Hz)": "rad/s/√Hz", "m/s^2/sqrt(Hz)": "m/s²/√Hz", "rad/s^2/sqrt(Hz)": "rad/s²/√Hz", "m/s^3/sqrt(Hz)": "m/s³/√Hz", "N/RPM^2": "N/RPM²", "N m/RPM^2": "N m/RPM²", ohm: "Ω" };
export const DRAFT = "simulate-draft";
const ICON = {
  info: '<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><circle cx="10" cy="10" r="7.5"/><path d="M10 9v5M10 6v.2"/></svg>',
  reset: '<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="M5 8.5A5.5 5.5 0 1 1 6.6 14"/><path d="M4.5 4.5v4h4"/></svg>',
  x: '<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="m6 6 8 8m0-8-8 8"/></svg>',
};
export const S = {
  F: new Map(), ui: null, order: [], values: {}, comment: "", yaml: "", fieldErr: {}, markErr: {}, yamlErr: null,
  drone: null, of: {}, usual: {}, drones: [],      // the report on the drone that flies, its numbers by name, and what is usual with it
  base: {}, exp: null,                             // the settings that the structure brought, and the experiment {key, values, under}
  q: "", only: null, count: {}, total: 0, rows: new Map(), secs: [], pv: null, lib: null, seq: { yaml: 0, parse: 0, pv: 0, match: 0 },
  scene: null, runBusy: false, match: null, layouts: {}, eqOf: new Map(), eqCards: [],
};

// ------------------------------------------------------------------ values
// What a setting is when nobody sets it depends on the drone: its own number, or what follows from its size
export const usual = (n) => (n in S.usual ? S.usual[n] : S.F.get(n)?.default);
export const eff = (n) => (n in S.values ? S.values[n] : usual(n));
// What it goes back to: what the experiment or the structure brought, else the usual
export const home = (n) => (S.exp && n in S.exp.values ? S.exp.values[n] : n in S.base ? S.base[n] : usual(n));
export function flies(report) {                                            // this drone from now on, and with it what is usual
  S.drone = report; S.of = Object.fromEntries(report.values.map((v) => [v.name, v]));
  S.usual = report.key === S.F.get("drone").default ? {} : { ...report.around, ...Object.fromEntries(report.values.map((v) => [v.name, v.value])) };
}
export const droneName = (key) => S.drones.find((d) => d.key === key)?.name ?? (S.drone?.key === key ? S.drone.name : key);
function auto(n) {                                                         // the model that Auto stands for (config/resolve.py)
  const v = S.F.get(n).auto[eff("realism")];
  if (n === "wind" && model("aero") === "none") return "off";              // thrust only: nothing for the wind to act on
  return n === "structure" && v === "elastic" && (eff("tilt") !== "none" || eff("cage") === "tiling" || eff("include")?.length) ? "compliant" : v;
}
export const model = (n) => (eff(n) === "auto" && S.F.get(n)?.auto ? auto(n) : eff(n));
export const engines = () => [eff("sim") ?? "mujoco"].flat();                          // one simulator is a word, several are a list
export const missingEngine = () => engines().map((e) => S.ui.engines_missing[e]).find(Boolean);
export const blocked = () => !!Object.keys(S.fieldErr).length || !!missingEngine();
// The choices of the models in plain words. The help and the settings file have their names.
const MODELS = {
  aero: { none: "None: only thrust", upstream: "As first published", regularised: "Simple formulas", analytic: "Measured jets", navier_stokes: "Computed on a grid" },
  wind: { off: "None", mean: "Steady", ou: "Random drafts", dryden: "Outdoor gusts" }, structure: { rigid: "Nothing", compliant: "Only the joints", elastic: "The cages" },
  actuators: { ideal: "Perfect", crazyflie: "Real" }, sensing: { truth: "Everything", onboard: "Estimates" }, positioning: { mocap: "Cameras", lighthouse: "Lasers", uwb: "Radio", none: "Nothing" },
  controller: { centralised: "One for all", distributed: "Each its own, neighbours talk", decentralised: "Each its own" }, fill: { solid: "All modules", hollow: "Outer ones", frame: "Edges" },
  include_order: { together: "Together", in_turn: "In turn" }, triangle_connect: { edge: "Edges", face: "Faces" }, tilt: { none: "None", alternate: "In turn" },
  cage: { box: "Box", tetra: "Tetrahedron", triangle: "Triangle", hex: "Hexagon", dodeca: "Dodecahedron", tiling: "Tiling", none: "None" }, layout: { rows: "Rows", rhombus: "Diamond", hexagon: "Flower" },
};
export const plain = (v) => (typeof v === "number" && v && (Math.abs(v) >= 1e6 || Math.abs(v) < 1e-4) ? v.toExponential().replace("+", "") : String(v ?? ""));       // as short as a field is: 1.07e-6
export const say = (n, v) => (n === "drone" ? droneName(v) : MODELS[n]?.[v] ?? choiceLabel(v));
const choiceLabel = (value) => ({
  auto: "Auto", navier_stokes: "Navier–Stokes", crazyflie: "Crazyflie", mocap: "Mocap", uwb: "UWB",
  pla: "PLA", petg: "PETG", mujoco: simName("mujoco"), pybullet: simName("pybullet"), isaac: simName("isaac"), ou: "Random drafts (Ornstein–Uhlenbeck)", dryden: "Outdoor gusts (Dryden)", imu_noise: "IMU noise", imu_bias: "IMU bias",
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

export const alike = (n, a, b) => same(norm(n, a), norm(n, b));
// A value that says nothing: it is what the setting is anyway. For structures that fly together it does say something: this holds for all of them
export const idle = (n, v, include = eff("include")) => alike(n, v, usual(n)) && !(include?.length && S.F.get(n).per_mission);
export const changed = (n) => n !== "drone" && !alike(n, eff(n), home(n));          // by the user. Drone, structure and experiment are picked, not changed
function norm(n, v) {                         // compare as the YAML would: 1 == 1.0, lists by items
  const f = S.F.get(n);
  if (v == null) return null;
  if (n === "fail_modules") return Array.isArray(v) ? [...v].sort((a, b) => a - b) : v;
  if (n === "sim") return [v].flat().join();
  if (f.kind === "list") return (Array.isArray(v) ? v : String(v).split(/[\s,]+/).filter(Boolean)).map((x) => (f.type === "str" ? String(x) : +x));
  if (f.kind === "bool") return v === true || v === "true";
  if (f.type === "float" || f.type === "int") return +v;
  return String(v);
}
export function rule(r) {                           // config/rules.py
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
function fmt(f, v) {
  if (v == null) return "null";
  if (f.kind === "bool") return v ? "on" : "off";
  if (Array.isArray(v)) return v.join(", ") || "none";
  return String(v);
}

export function setValue(n, v, { silent = false } = {}) {
  if (n === "drone") return page.drone(v);                         // what is usual with it has to be known first
  const was = eff(n), own = Object.entries(S.ui.materials).find(([pick, all]) => n in all.pla && eff(pick) === "custom");
  if (own) v ??= own[1][S.F.get(own[0]).default][n];              // your own material has every number: back means the usual one's
  if (idle(n, v)) delete S.values[n]; else S.values[n] = v;
  delete S.fieldErr[n];
  if (n === "cage") followCage(v, was);
  if (S.ui.materials[n]) followMaterial(S.ui.materials[n], v, was);
  if (!silent) {
    if (n !== "fail_modules" && n !== "outage" && n !== "outage_t" && S.picking) setPicking(false);
    syncControl(n);
    if (n === "realism") for (const f of S.F.values()) if (f.auto) syncControl(f.name);
    refresh();
    scheduleYaml();
  }
}
export function followCage(cage, was) {
  // keep the layout valid for the new cage: the one it had before, else its first, as scenarios/<cage>/master.yaml;
  // tilings fit drones
  const ok = S.ui.cage_layouts[cage] || [];
  S.layouts[was] = eff("layout");
  if (ok.length && !ok.includes(eff("layout"))) { setValue("layout", S.layouts[cage] ?? ok[0], { silent: true }); flash("layout"); syncControl("layout"); }
  if (cage === "tiling" && !("drone_scale" in S.values)) { setValue("drone_scale", "fit", { silent: true }); syncControl("drone_scale"); }
  if (cage !== "tiling" && S.values.drone_scale === "fit") { setValue("drone_scale", "1", { silent: true }); syncControl("drone_scale"); }
}
function followMaterial(all, now, was) {      // your own material starts as the one before it; a named one brings its own numbers
  for (const p of Object.keys(all.pla)) {
    if (now === "custom") S.values[p] ??= all[was]?.[p]; else delete S.values[p];
    delete S.fieldErr[p]; syncControl(p);
  }
}
export function flash(n) {
  const el = S.rows.get(n)?.el; if (!el) return;
  el.dataset.flash = "false"; void el.offsetWidth; el.dataset.flash = "true";
}

// ------------------------------------------------------------------ controls
function parseNum(f, text) {
  const s = String(text).trim();
  if (s === "") return f.nullable ? { v: null } : { err: "Enter a number." };
  if (f.nullable && /^(null|none|~)$/i.test(s)) return { v: null };
  const x = Number(s);
  if (!Number.isFinite(x)) return { err: `Enter a number, not “${s}”.` };
  if (f.type === "int" && !Number.isInteger(x)) return { err: `Enter a whole number, not ${s}.` };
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

// One of a group of radio buttons has the focus; the arrow keys move the choice, past what cannot be chosen.
function arrowKeys(wrap) {
  wrap.addEventListener("keydown", (e) => {
    const b = e.target.closest('[role="radio"]'), delta = { ArrowLeft: -1, ArrowUp: -1, ArrowRight: 1, ArrowDown: 1 }[e.key];
    if (!b || !delta) return;
    e.preventDefault();
    const all = [...b.parentNode.querySelectorAll('[role="radio"]:not(:disabled)')], to = all[(all.indexOf(b) + delta + all.length) % all.length];
    if (to !== b) { to.click(); wrap.querySelector('[aria-checked="true"]')?.focus({ preventScroll: true }); }
  });
}

// A press that cannot be granted: the control shakes its head, and a note next to it says why
let told = null;
function refuse(b, text) {
  const seg = b.closest(".seg"), box = b.getBoundingClientRect(), note = Object.assign(document.createElement("p"), { className: "refusal", textContent: text });
  for (const el of [seg, b]) { el.classList.remove("refused"); void el.offsetWidth; el.classList.add("refused"); el.addEventListener("animationend", () => el.classList.remove("refused"), { once: true }); }
  sound("fail", { level: 0.7 });
  told?.leave(); note.role = "alert"; document.body.append(note);
  const w = note.offsetWidth, x = Math.min(Math.max(box.x + box.width / 2 - w / 2, 12), innerWidth - w - 12), above = box.y > note.offsetHeight + 24;
  Object.assign(note.style, { left: `${x}px`, top: `${above ? box.y - note.offsetHeight - 10 : box.bottom + 10}px` });
  note.style.setProperty("--at", `${box.x + box.width / 2 - x}px`); note.dataset.side = above ? "above" : "below"; note.dataset.in = "";
  const leave = () => { delete note.dataset.in; setTimeout(() => note.remove(), 160); removeEventListener("scroll", leave, true); if (told?.note === note) told = null; };
  told = { note, leave }; setTimeout(leave, 3600); addEventListener("scroll", leave, true);
}

export function control(f) {
  const id = `f-${f.name}`, n = f.name, w = f.widget;
  const wrap = document.createElement("div"); wrap.className = "ctl";
  const commit = (r) => {
    if (r.err) {
      S.fieldErr[n] = r.err;
      refreshRow(n); page.wrong();
      page.ready(false);
    } else setValue(n, r.v);
  };
  if (w === "engines") {                                   // any set of physics engines, but at least one
    wrap.innerHTML = `<div class="seg" role="group">${f.choices.map((c) => `<button type="button" data-v="${c}" aria-pressed="false">${esc(simName(c))}</button>`).join("")}</div>`;
    wrap.addEventListener("click", (e) => {
      const b = e.target.closest("button"); if (!b) return;
      const v = b.dataset.v, on = engines(), had = on.includes(v);
      if (!had && S.ui.engines_missing[v]) return refuse(b, `${simName(v)} is not installed on this computer. ${v === "isaac" ? "It flies on the cluster." : `To get it: pip install ${v}`}`);
      if (had && on.length === 1) return refuse(b, "One physics engine has to fly. Switch another one on first.");
      sound(had ? "off" : "on"); setValue(n, f.choices.filter((c) => (c === v ? !had : on.includes(c))));
    });
    return { el: wrap, set: () => { for (const b of wrap.querySelectorAll("button")) b.setAttribute("aria-pressed", String(engines().includes(b.dataset.v))); } };
  }
  if (w === "switch") {
    wrap.innerHTML = `<button type="button" class="switch" role="switch" id="${id}"></button>`;
    const b = wrap.firstChild;
    b.addEventListener("click", () => setValue(n, b.getAttribute("aria-checked") !== "true"));
    return { el: wrap, set: (v) => b.setAttribute("aria-checked", String(!!v)) };
  }
  if (w === "checklist") {                                 // effects are switches one below the other, the layers of a recording are chips
    const effects = n !== "layers", chip = (o) => `<button type="button" class="chip" data-v="${o}">${esc(choiceLabel(o))}</button>`;
    const line = (o) => `<div class="effect"><span id="${id}-${o}">${esc(S.ui.effects[o])}</span><button type="button" class="switch" role="switch" data-v="${o}" aria-labelledby="${id}-${o}"></button></div>`;
    wrap.innerHTML = effects ? `<div class="effects" role="group"><div class="chips">${chip("all")}${chip("none")}</div>${f.selection.map(line).join("")}</div>` : `<div class="chips" role="group">${["all", "none", ...f.selection].map(chip).join("")}</div>`;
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
        b.setAttribute(b.role === "switch" ? "aria-checked" : "aria-pressed", String(pressed));
        b.disabled = name === "core" && on.has("core") && on.size > 1;
      }
    } };
  }
  if (w === "failure") return failureControl(wrap);
  if (w === "rows") return rowCounts(f, wrap, commit);
  if (w === "path") return pathControl(f, wrap, commit);
  if (w === "color") return colorControl(f, wrap, commit);
  if (w === "files") {
    wrap.className = "ctl wide";
    wrap.innerHTML = `<div class="files"></div>`;
    const box = wrap.firstChild;
    const draw = (v) => {
      box.innerHTML = (v || []).map((p, i) => `<div class="file"><code title="${esc(p)}">${esc(p)}</code><button type="button" class="info" data-rm="${i}" aria-label="Remove ${esc(p)}">${ICON.x}</button></div>`).join("")
        + `<select class="field" aria-label="Add a scenario to include"><option value="">${v?.length ? "Add another scenario…" : "Add scenarios to fly side by side…"}</option>${(S.lib || [])
          .filter((s) => s.folder.split("/").length === 2).map((s) => `<option value="${esc(s.path)}">${esc(s.folder)}/${esc(s.name)}</option>`).join("")}</select>`;
    };
    box.addEventListener("click", (e) => { const b = e.target.closest("[data-rm]"); if (b) setValue(n, eff(n).filter((_, i) => i !== +b.dataset.rm)); });
    box.addEventListener("change", (e) => { if (e.target.tagName === "SELECT" && e.target.value) setValue(n, [...eff(n), e.target.value]); });
    return { el: wrap, set: draw };
  }
  if (w === "segments" || w === "select") {
    const options = () => n === "layout" ? S.ui.cage_layouts[eff("cage")] || f.choices
      : n === "drone" ? S.drones.filter((d) => !d.error).map((d) => d.key)
      : f.kind === "bool" ? [true, false] : S.ui.choices[n] || f.choices;
    const encode = (v) => v == null ? "" : String(v);
    const decode = (s) => s === "" ? null : f.kind === "bool" ? s === "true" : f.type === "int" ? +s : s;
    const label = (v) => {
      if (v === "auto" && f.auto) return `Auto: ${say(n, auto(n)).replace(/^./, (c) => c.toLowerCase())}`;
      if (v === null) return "Auto";
      if (typeof v === "boolean") return v ? "On" : "Off";
      return say(n, v);
    };
    // triangle cages docked face to face never build hollow or frame (the outline of a face-docked shape is not connected), and a
    // bare drone only hovers
    const why = (c) => n === "fill" && c !== "solid" && eff("cage") === "triangle" && eff("triangle_connect") === "face"
      ? "Does not build with triangles that dock by their faces: the outline is not connected." : n === "cage" && c === "none" && eff("task") === "dock" ? "A bare drone cannot dock." : "";
    const draw = (v) => {
      const list = [...options()];
      if (v != null && !list.includes(v)) list.push(v);
      if (f.nullable) list.unshift(null);
      const seg = (w === "segments" || (n === "layout" && list.length <= 4)) && list.reduce((a, c) => a + label(c).length + 3, 0) <= 40;                // more letters do not fit into one line
      const focus = wrap.contains(document.activeElement) ? document.activeElement : null;
      if (list.length === 1) {
        wrap.innerHTML = `<span class="only">${esc(label(list[0]))}</span>`;
      } else if (seg) {
        wrap.innerHTML = `<div class="seg" role="radiogroup" aria-label="${esc(f.label)}">${list.map((c) =>
          `<button type="button" role="radio" data-v="${esc(encode(c))}" aria-checked="${c === v}" tabindex="${c === v ? 0 : -1}"${c !== v && why(c) ? ` disabled title="${esc(why(c))}"` : ""}>${esc(label(c))}</button>`).join("")}</div>`;
        if (focus) wrap.querySelector('[aria-checked="true"]')?.focus({ preventScroll: true });
      } else {
        wrap.innerHTML = `<select class="field" id="${id}">${list.map((c) =>
          `<option value="${esc(encode(c))}"${c === v ? " selected" : ""}${c !== v && why(c) ? ` disabled title="${esc(why(c))}"` : ""}>${esc(label(c))}</option>`).join("")}</select>`;
        if (focus) wrap.firstChild.focus({ preventScroll: true });
      }
    };
    wrap.addEventListener("click", (e) => { const b = e.target.closest(".seg button"); if (b) setValue(n, decode(b.dataset.v)); });
    wrap.addEventListener("change", (e) => { if (e.target.tagName === "SELECT") setValue(n, decode(e.target.value)); });
    arrowKeys(wrap);
    return { el: wrap, set: draw };
  }
  const unit = f.unit ? UNIT[f.unit] || f.unit : "";
  const numeric = f.type === "int" || f.type === "float" || w === "scale";
  if (w === "vector") {
    wrap.innerHTML = `<div class="vec">${["x", "y", "z"].map((a, i) => `<label class="num" data-axis="${a}"><input class="field" type="text" inputmode="decimal" aria-label="${esc(f.label)} ${a}${unit ? `, in ${esc(unit)}` : ""}" data-i="${i}"></label>`).join("")}${unit ? `<small aria-hidden="true">${esc(unit)}</small>` : ""}</div>`;
    const ins = [...wrap.querySelectorAll("input")];
    const read = debounce(() => commit(parseList(f, ins.map((x) => x.value || "0").join(","))), 350);
    ins.forEach((x) => { x.addEventListener("input", read); x.addEventListener("change", () => read.now()); });
    return { el: wrap, set: (v) => ins.forEach((x, i) => { if (document.activeElement !== x) x.value = plain(v?.[i]); }) };
  }
  const isList = f.kind === "list";
  const wide = isList || w === "text" || !numeric;
  wrap.className = `ctl${wide && isList ? " wide" : ""}`;
  const ph = f.nullable && w !== "ceiling" ? (w === "seed" ? "Random" : "Auto") : "";
  wrap.innerHTML = numeric && !isList
    ? `<label class="num" ${unit ? `data-unit="${esc(unit)}"` : ""} style="--uw:${unit.length}ch"><input class="field" type="text" inputmode="decimal" id="${id}" placeholder="${ph}" autocomplete="off" spellcheck="false"></label>`
    : `<label class="num" ${unit ? `data-unit="${esc(unit)}"` : ""} style="--uw:${unit.length}ch;${isList ? "width:100%" : ""}"><input class="field" type="text" id="${id}" placeholder="${isList ? "1, 2, 3" : ph}" autocomplete="off" spellcheck="false" style="text-align:left"></label>`;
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
    if (range) { range.value = v; range.style.setProperty("--v", `${(100 * (range.valueAsNumber - f.min)) / (f.max - f.min)}%`); }
    if (document.activeElement !== input) { input.value = v === "fit" ? "" : Array.isArray(v) ? v.map(plain).join(", ") : plain(v); input.parentElement.style.setProperty("--vw", `${input.value.length}ch`); }
  } };
}

export function layoutSignature() {
  const fields = [...S.F.values()].filter((f) => f.group === "assembly" || ["task", "include"].includes(f.name));
  return JSON.stringify(fields.map((f) => eff(f.name)));
}

export function pickMission() {
  if (eff("task") !== "dock" || eff("include")?.length || S.previewScope !== layoutSignature()) return null;
  return S.pv?.missions[0] || null;
}

export function pickedIds(mission) {
  const value = eff("fail_modules");
  if (Array.isArray(value)) return value;
  return mission?.edge || [];
}

export function setPicking(on) {
  if (on && (!S.scene || !pickMission())) return;
  if (on === !!S.picking) return;
  if (on) $("note").dataset.gone = "";                                      // the bar with Done stands there
  S.picking = on;
  $("pv").dataset.picking = String(on);
  $("pv-pick").hidden = !on;
  $("pv-module").hidden = true;
  if (on) {
    S.beforePick = { playing: S.scene.playing, clock: S.scene.clock };
    page.playing(false);
    S.scene.enterPickView(S.pv.keyframes.findIndex((k) => k.id === "dock"));
    $("pv").scrollIntoView({ block: "nearest", behavior: "instant" });
    $("pv-pick-done").focus({ preventScroll: true });
  } else if (S.beforePick && S.scene) {
    S.scene.leavePickView();
    S.scene.clock = Math.min(S.beforePick.clock, S.scene.total - 0.001);
    page.playing(S.beforePick.playing);
    S.beforePick = null;
    S.rows.get("fail_modules")?.ctl.el.querySelector('[data-pick="preview"]')?.focus({
      preventScroll: !matchMedia("(max-width: 900px)").matches,
    });
  }
  syncControl("fail_modules");
}

export function updateFailure(id) {
  const mission = pickMission();
  if (!mission || id < 0 || id >= mission.N) return;
  const ids = new Set(pickedIds(mission));
  if (ids.has(id)) ids.delete(id); else ids.add(id);
  setValue("fail_modules", [...ids].sort((a, b) => a - b));
}

function failureControl(wrap) {
  wrap.innerHTML = `<div class="failure-controls">
    <div class="failure-toolbar">
      <button class="btn" type="button" data-pick="preview" aria-pressed="false">Pick in the plan</button>
      <div class="chips">
        <button class="chip" type="button" data-pick="edge" title="Select the −x edge of the bottom layer">Edge</button>
        <button class="chip" type="button" data-pick="none">None</button>
        <button class="chip" type="button" data-pick="all">All</button>
        <button class="chip" type="button" data-pick="invert">Invert</button>
      </div>
      <span class="failure-count" aria-live="polite"></span>
    </div>
    <details class="failure-ids"><summary>Choose by number</summary><div class="chips"></div></details>
  </div>`;
  const list = wrap.querySelector(".failure-ids"), grid = list.querySelector(".chips");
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
    <input type="color" aria-label="Cage colour">
    ${channels.map((channel) => `<label>${channel}<input type="number" min="0" max="1" step="0.01"
      aria-label="Cage colour, ${channel}"></label>`).join("")}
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
// The registry names a choice as a file does, `wind: ou`. On the Fly page it goes by the words it has there: “Air movement: Random drafts”
const inWords = (text) => text.replace(/\b([a-z]\w*): ([a-z]\w*)\b/g, (as, n, v) => (S.F.get(n)?.choices?.includes(v) ? `“${esc(S.F.get(n).label)}: ${esc(say(n, v))}”` : as));
export const helpHtml = (f) => inWords(esc(f.help)).replace(/`([^`]+)`/g, "<code>$1</code>");
export function row(name) {
  const f = S.F.get(name), el = document.createElement("div");
  el.className = "fld"; el.dataset.name = name; el.dataset.kind = f.kind;
  if (f.widget) el.dataset.widget = f.widget;
  const ctl = control(f);
  el.innerHTML = `<div class="fld-label"><div class="row"><label class="name" for="f-${name}">${esc(f.label)}</label>${f.symbol ? '<span class="fld-sym" aria-hidden="true"></span>' : ""}
      <button type="button" class="info" aria-expanded="false" aria-label="About ${esc(f.label)}" title="What it does">${ICON.info}</button>
      <button type="button" class="reset" hidden aria-label="Take back the change: ${esc(f.label)}" title="Take the change back">${ICON.reset}</button></div>
    <div class="trust" hidden><i></i><span></span></div><div class="fld-key"><code>${name}</code><span class="def"></span></div></div>`;
  el.append(ctl.el);
  if (!["INPUT", "SELECT"].includes(ctl.el.querySelector(`#f-${name}`)?.tagName) && !["segments", "select", "switch"].includes(f.widget)) {      // a group of controls: named, not labelled
    const label = el.querySelector(".name"), group = ctl.el.querySelector('[role="group"], [role="radiogroup"]') ?? ctl.el;
    label.outerHTML = `<span class="name" id="l-${name}">${esc(f.label)}</span>`;
    if (!group.role) group.role = "group";
    group.setAttribute("aria-labelledby", `l-${name}`);
  }
  el.insertAdjacentHTML("beforeend", `<p class="fld-why" hidden></p><p class="fld-err" id="e-${name}" hidden></p><p class="fld-help" hidden>${helpHtml(f)}</p>`);
  el.querySelector(".fld-help").insertAdjacentHTML("beforeend", `<span class="fld-from" hidden></span> <a class="fld-more" href="settings.html#${name}" target="_blank" rel="noopener" title="On the Settings page, in a new tab">More on the Settings page</a>`);
  if (f.symbol) tex(el.querySelector(".fld-sym"), f.symbol);
  const uses = (S.eqOf.get(name) || []).map((q) => q.note.replace(/ \(.*$/, "").replace(/[.:;].*$/, ""));
  if (uses.length) el.querySelector(".fld-help").insertAdjacentHTML("beforeend", `<span class="fld-uses">Enters: ${[...new Set(uses)].map(noteHtml).join("; ")}.</span>`);
  for (const [on, ev] of [[true, "mouseenter"], [true, "focusin"], [false, "mouseleave"], [false, "focusout"]]) el.addEventListener(ev, () => highlight(name, on));
  el.querySelector(".info").addEventListener("click", (e) => {
    const h = el.querySelector(".fld-help"), open = h.hidden; h.hidden = !open; e.currentTarget.setAttribute("aria-expanded", String(open));
  });
  el.querySelector(".reset").addEventListener("click", () => { setValue(name, home(name)); ctl.el.querySelector("input, select, button")?.focus({ preventScroll: true }); });
  S.rows.set(name, { el, ctl, f });
  return el;
}

// Equations of a section (config/ui.py EQUATIONS): typeset once, shown while their rule holds; hovering or
// focusing a field that enters one highlights it.
function highlight(name, on) {
  for (const q of S.eqOf.get(name) || []) q.el.dataset.hl = String(on);
}

function eqBlock(s) {
  const box = document.createElement("details");
  box.className = "eqs";
  box.innerHTML = "<summary>Equations these settings enter</summary>";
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

export function buildForm() {
  const host = $("sections"); host.innerHTML = "";
  S.eqOf = new Map(); S.eqCards = [];
  for (const s of S.ui.sections) {
    const sec = document.createElement("section");
    sec.className = "sec"; sec.dataset.id = s.id;
    sec.innerHTML = `<h3>${esc(s.title)}</h3><p class="sec-about">${esc(s.about)}</p><p class="sec-none empty" hidden>None of these settings has an effect now. Search for one to see when it has.</p><div class="sec-body"></div>`;
    const body = sec.querySelector(".sec-body"), names = [], eqFrom = S.eqCards.length;
    const eqBox = s.equations?.length ? eqBlock(s) : null;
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
    if (eqBox) body.append(eqBox);                          // after the settings: they are what the page is for
    host.append(sec);
    S.secs.push({ ...s, el: sec, names, subs, eqBox, eqs: S.eqCards.slice(eqFrom) });
  }
  host.insertAdjacentHTML("beforeend", `<p class="empty" id="no-match" hidden></p>`);
}

export function syncControl(n) { const r = S.rows.get(n); if (r) r.ctl.set(eff(n)); }
export function syncAll() { for (const n of S.rows.keys()) syncControl(n); }

function matchesQuery(n) {
  if (!S.q) return true;
  const f = S.F.get(n), hay = `${n} ${f.label} ${f.help}`.toLowerCase();
  return S.q.toLowerCase().split(/\s+/).filter(Boolean).every((w) => hay.includes(w));
}

// Under a number of the drone, and under what follows from its size, stands where it is from
export const HOW = { given: "--ink", computed: "--sky", estimated: "--amber", copied: "--edge" };
export function origin(n) {
  const v = S.of[n], start = v?.source.slice(0, 40), decides = S.decides?.has(n) ? ", and it decides" : "";
  if (v && !alike(n, eff(n), v.value)) return { how: "given", says: "set by you, for this run", source: "" };
  if (v) return { how: v.how, source: v.source, says: (v.how === "copied" ? "the same for every drone" : v.how === "estimated" ? "estimated" : v.how === "given" ? v.trust.toLowerCase() || "from its file"
    : /parts/.test(start) ? "from its parts" : /ench test/.test(start) ? "from the test table" : "computed") + decides + (v.ideal ? ", used only without realism" : "") };
  return S.F.get(n).grows && alike(n, eff(n), usual(n)) ? { how: "computed", says: "follows the drone’s size", source: "" } : null;
}
export const linked = (t) => esc(t).replace(/`([^`]+)`/g, "<code>$1</code>").replace(/https?:\/\/[^\s)]*[^\s).,;]/g, (u) => `<a href="${u}" target="_blank" rel="noopener" title="${u}">${u.split("/")[2].replace(/^www\./, "")}</a>`);

function refreshRow(n) {
  const r = S.rows.get(n); if (!r) return false;
  const ch = changed(n), ok = rule(r.f.when), all = !!r.el.closest("#all"), filtering = all && (S.q || S.only === "changed");
  const keep = r.el.dataset.keep, show = filtering ? matchesQuery(n) && !!(S.q || ch) : ok || ch || !!keep;
  r.el.hidden = !show;
  r.el.dataset.changed = String(ch);
  r.el.dataset.inactive = String(!ok);
  r.el.querySelector(".reset").hidden = !ch;
  const why = r.el.querySelector(".fld-why");
  why.hidden = !show || ok || (keep === "quiet" && !ch);
  why.textContent = ok ? "" : `Not used now, only with ${r.f.when_text}.`;
  if (all) r.el.querySelector(".def").textContent = `usually ${fmt(r.f, usual(n))}`;
  if (r.f.drone || r.f.grows) {
    const from = origin(n), line = r.el.querySelector(".trust"), more = r.el.querySelector(".fld-from");
    line.hidden = !from; more.hidden = !from?.source;
    if (from) { line.style.setProperty("--c", `var(${HOW[from.how]})`); line.lastChild.textContent = from.says; more.innerHTML = linked(from.source); }
  }
  const err = S.fieldErr[n] || S.markErr[n] || (n === "sim" && missingEngine());
  r.el.dataset.error = String(!!err);
  const e = r.el.querySelector(".fld-err"); e.hidden = !err; e.textContent = err || "";
  for (const input of r.el.querySelectorAll(".ctl input, .ctl select, .ctl [role=radiogroup]")) {
    err ? (input.setAttribute("aria-invalid", "true"), input.setAttribute("aria-describedby", `e-${n}`)) : (input.removeAttribute("aria-invalid"), input.removeAttribute("aria-describedby"));
  }
  return show;
}

// Which settings show, and what each says. In the last step also which groups: the one that was picked (S.only), or all in which
// something is found or changed.
export function refresh() {
  const filtering = S.q || S.only === "changed", here = !$("all").hidden;
  let any = false; S.total = 0;
  for (const s of S.secs) {
    let shown = 0, nChanged = 0;
    for (const n of s.fields) { if (refreshRow(n)) shown++; if (changed(n)) nChanged++; }
    for (const b of s.subs) {
      let bShown = 0, bChanged = 0;
      for (const n of b.names) {
        if (refreshRow(n)) bShown++;
        if (changed(n)) bChanged++;
      }
      nChanged += bChanged;
      const badge = b.el.querySelector(".badge");
      badge.hidden = !bChanged;
      badge.textContent = `${bChanged} changed`;
      if (here && filtering && bShown && !b.el.open) { b.el.open = true; b.el.dataset.filtered = "true"; }
      if (!filtering && b.el.dataset.filtered) { b.el.open = false; delete b.el.dataset.filtered; }
      b.el.hidden = !bShown; shown += bShown;
    }
    for (const q of s.eqs) q.el.hidden = !rule(q.show);
    if (s.eqBox) s.eqBox.hidden = s.eqs.every((q) => q.el.hidden);
    S.total += nChanged; S.count[s.id] = nChanged;
    s.el.hidden = !(filtering ? shown : S.only === s.id); any ||= !s.el.hidden;
    s.el.querySelector(".sec-none").hidden = !!shown;
  }
  $("no-match").hidden = any || (S.only === "file" && !S.q);
  $("no-match").textContent = S.q ? "No setting matches. The search looks at names and explanations." : "Nothing is changed. What you change in any step is listed here.";
  if (!S.configPending) page.ready();
  // control states that depend on other fields: layout choices follow the cage, and what Auto stands for follows the preset
  for (const n of ["layout", "cage", "fill", "fail_modules", ...S.order.filter((n) => S.F.get(n).auto)]) syncControl(n);
  hiddenNote();
  page.refreshed();
}

function hiddenNote() {
  const set = Object.keys(S.values).filter((n) => !S.rows.has(n));
  const el = $("yaml-extra");
  el.hidden = !set.length;
  el.innerHTML = set.length ? `Also set, but not on this page: ${set.map((n) => `<code>${esc(n)}: ${esc(fmt(S.F.get(n), S.values[n]))}</code>`).join(", ")}.
    ${set.some((n) => ["gui", "plot", "live_plot", "plume"].includes(n)) ? "Runs from this page open no window: gui, plot, live_plot and plume are switched off." : ""}` : "";
}

// ------------------------------------------------------------------ YAML <-> form
export function scheduleYaml() {
  S.seq.parse++;
  S.seq.pv++;
  S.configPending = true;
  page.ready(false);
  toYaml(++S.seq.yaml);
}

export const toYaml = debounce(async (seq) => {
  if (seq !== S.seq.yaml) return;
  let out;
  try { out = await api("yaml", { values: S.values, comment: S.comment }); } catch (e) { return page.note(`Could not write the settings file: ${e.message}`); }
  if (seq !== S.seq.yaml) return;
  for (const [n, m] of Object.entries(out.errors || {})) S.fieldErr[n] = m;
  setYamlText(out.yaml);
  S.yamlErr = null; showYamlError();
  refresh();
  page.preview();
}, 20);

export function setYamlText(text) {
  S.yaml = text;
  const ta = $("yaml");
  if (ta.value !== text) ta.value = text;
  lines();
  try { if (text !== S.fromRun) localStorage.setItem(DRAFT, text); } catch { /* storage off */ }
}
export function lines() {
  const ta = $("yaml"), n = Math.max(ta.value.split("\n").length, 1);
  $("yaml-lines").textContent = Array.from({ length: n }, (_, i) => i + 1).join("\n");
  ta.style.height = "auto"; ta.style.height = `${ta.scrollHeight}px`;
}

export const fromYaml = debounce(async (text, seq, { flashChanged = false } = {}) => {
  if (seq !== S.seq.parse) return;
  let out;
  try { out = await api("parse", { yaml: text }); } catch (e) { out = { ok: false, error: e.message }; }
  if (seq !== S.seq.parse) return;
  if (S.picking) setPicking(false);
  S.yaml = text;
  try { if (text !== S.fromRun) localStorage.setItem(DRAFT, text); } catch { /* storage off */ }
  if (!out.ok) { S.yamlErr = out.error; showYamlError(); refresh(); page.preview(); return; }
  const before = { ...S.values };
  adopt(out);
  if (flashChanged) for (const n of new Set([...Object.keys(before), ...Object.keys(S.values)])) if (!same(before[n], S.values[n])) flash(n);
  page.preview();
}, 350);
// What a settings file means (POST api/parse) is what the page shows from now on
export function adopt(out) {
  flies(out.drone); S.values = Object.fromEntries(Object.entries(out.values).filter(([n, v]) => !idle(n, v, out.values.include))); S.comment = out.comment || ""; S.fieldErr = {}; S.yamlErr = null;
  page.loaded(); showYamlError(); syncAll(); refresh();
}

export function showYamlError() {
  const el = $("yaml-error");
  el.hidden = !S.yamlErr; el.textContent = S.yamlErr ? `Not applied: ${S.yamlErr}` : "";
}

export function loadText(text, how = "") {
  setYamlText(text); S.seq.yaml++; S.seq.pv++;
  S.configPending = true;
  page.ready(false);
  if (how) page.note(how);
  return fromYaml.now(text, ++S.seq.parse, { flashChanged: true });
}
