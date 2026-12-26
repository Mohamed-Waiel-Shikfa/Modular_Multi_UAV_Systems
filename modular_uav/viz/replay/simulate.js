// The Fly page, one path of six steps: drone, structure, experiment, mission, physics, all settings. In each the left panel is where you
// pick, and the right one fine-tunes exactly what was picked. Below, the mission lies on a time axis that fills while it flies.
// The settings and their rules are in settings.js, the drone in simulate-drone.js, the experiments in simulate-experiment.js, the 3-D
// plan in simulate-scene.js. The server builds the plan (POST api/preview), knows earlier flights (api/match) and runs new ones
// (api/run, api/jobs).
import * as THREE from "three";
import { $, api, esc, initBar, initTheme, openUrl, params, PHYSICS, PLAY, plural, replaceUrl, save, simName, unit, watchUrl } from "./shared.js";
import { flight, mount, posed, redrawAll } from "./exposures.js";
import { about, add, family, fill, giveBack, group, NEXT, pick, T, weight } from "./panels.js";
import { adopt, alike, blocked, buildForm, changed, debounce, DRAFT, eff, engines, fromYaml, idle, layoutSignature, lines, loadText, missingEngine, model, page, refresh, rule, S, scheduleYaml, secs, setPicking, setValue, setYamlText, syncAll, updateFailure, usual } from "./settings.js";
import * as drone from "./simulate-drone.js";
import * as experiment from "./simulate-experiment.js";
import * as ghosts from "./simulate-ghosts.js";
import { Scene } from "./simulate-scene.js";
import { sound } from "./sound.js";
import { ready as points } from "./waypoints.js";

Object.assign(S, { step: null, lit: null, at: { mission: "rise", physics: "air" }, find: {}, job: null });

// ------------------------------------------------------------------ step 2: the structure
const FAMILY = { box: ["Boxes", "--sky"], tetra: ["Tetrahedra", "--amber"], triangle: ["Triangles", "--coral"], hex: ["Hexagons", "--mint"], dodeca: ["Dodecahedra", "--violet"], tiling: ["Tilings", "--rose"] };
const SHAPE = ["cage", "tiling", "triangle_connect", "layout", "size", "rows", "fill", "tilt", "fractal"];
const outline = (cages) => `<svg viewBox="-.53 -.53 1.06 1.06" aria-hidden="true">${cages.map((c) => `<path d="M${c.map(([x, y]) => `${x} ${-y}`).join("L")}Z"/>`).join("")}</svg>`;
const sentence = (s) => s.about.replace(/^[\w./+-]+:\s*/, "").replace(/\s+/g, " ").replace(/^./, (c) => c.toUpperCase());
const shapes = () => S.lib.filter((s) => s.outline && !s.other && !["circle", "failure", "waypoints"].some((n) => s.values[n]));      // with another drone or another mission it is the same structure
const fits = (s) => eff("task") === "dock" && !eff("include")?.length && SHAPE.every((n) => !rule(S.F.get(n).when) || alike(n, eff(n), s.values[n] ?? usual(n)));
const words = (text) => text.toLowerCase().split(/\s+/).filter(Boolean);
const structure = {
  id: "structure", name: "Structure", title: "Pick a structure", says: "What the drones dock into.", find: "Search: pyramid, tiling, 3 × 3",
  now() { const s = shapes().find(fits), what = s?.what ?? S.pv?.what ?? "", n = s?.n ?? S.pv?.summary.modules; return /×|iling/.test(what) ? `${what}, ${plural(n, "module")}` : what; },
  list(q) {
    const hit = (s) => words(q).every((w) => `${s.path} ${s.about} ${s.what}`.toLowerCase().includes(w.replace(/^x$/, "×"))), lib = shapes().filter(hit);
    return Object.entries(FAMILY).map(([k, [name, c]]) => [name, c, lib.filter((s) => s.folder === k).sort((a, b) => a.n - b.n)]).filter(([, , l]) => l.length)
      .map(([name, c, l]) => family(name, `<div class="tiles" style="--c:var(${c})">${l.map((s) => `<button type="button" class="tile" data-k="${esc(s.path)}" title="${esc(sentence(s))}">${outline(s.outline)}<span>${esc(s.what.replace("trihexa", "tri\u00adhexa"))}</span>${/\d/.test(s.what) ? "" : `<small>${plural(s.n, "module")}</small>`}</button>`).join("")}</div>`)).join("");
  },
  chosen: (k) => fits(S.lib.find((s) => s.path === k)),
  pick(k) { sound("snap"); pickStructure(S.lib.find((s) => s.path === k)); },
  tune(box) {
    if (eff("include")?.length) return box.append(about("", "", { c: "--ink-3" }), group(["include", "include_gap", "include_order"]));
    const cage = ["box_size", "tetra_edge", "triangle_edge", "hex_edge", "dodeca_edge", "tile_edge", "prism_height", "cage_rod_radius", "strut_radius", ...Object.entries(S.ui.materials).flatMap(([m, all]) => [m, ...Object.keys(all.pla)])];
    const rest = S.order.filter((n) => S.F.get(n).group === "assembly" && !SHAPE.includes(n) && !cage.includes(n) && n !== "drone_scale");
    box.append(about("", "", { c: "--sky" }), group(["cage", "tiling", "triangle_connect", "layout", "size", "rows", "fill"], { folds: [["More about the shape", ["fractal", "tilt", "drone_scale"]]] }),
      group(cage, { title: "The cage around each drone", folds: [["More about the cage", rest]] }));
  },
  told() {                                                                   // the lines on top, which follow the plan
    const s = S.pv?.summary, m = S.pv?.missions, head = $("simple").querySelector(".about"); if (!s || !head) return;
    head.style.setProperty("--c", `var(${FAMILY[eff("cage")]?.[1] ?? "--ink-3"})`); head.querySelector("h3").textContent = S.pv.what;
    const kg = m.reduce((a, x) => a + x.mass_kg, 0), wide = Math.max(...m.map((x) => x.wide_m));
    head.querySelector("p").textContent = experiment.structureNote() || `${plural(s.modules, "module")}, ${s.pairs ? `${plural(s.pairs, "joint")}, ` : ""}${weight(kg)} with drones and cages, ${wide < 1 ? `${Math.round(100 * wide)}\u00a0cm` : `${wide.toFixed(1)}\u00a0m`} wide.`;
  },
};

// ------------------------------------------------------------------ step 4: the blocks of a mission, and the settings each one holds
const BLOCKS = {
  rise: { name: "Rise", c: "--sky", says: "The modules leave the floor and wait a little apart from each other.", main: ["rise_t"], more: ["stage_spacing", "stage_clearance", "start_spacing", "z0"] },
  dock: { name: "Dock", c: "--sky", says: "They close in and lock together in the air.", main: ["close_t", "snap_gap", "stage_gap"], more: [] },
  hover: { name: "Hover", c: "--ink-3", says: "The structure flies as one, until its place and shape have held for long enough. How long that is follows from how fast it settles.", main: ["meet_z", "hover_duration", "hover_target"], more: ["hover_tol"] },
  fail: { name: "Failure", c: "--fail", on: "failure", says: "Some modules lose thrust, and nobody tells the others. The rest has to cope.", main: ["fail_modules", "outage", "outage_t"], more: ["fail_z", "climb_rate"] },
  recover: { name: "Recover", c: "--amber", says: "The structure finds its balance again, and hovers where it ended up until that has held.", main: ["recover_pos_tol", "recover_vel_tol"], more: ["recover_tilt_deg", "recover_rate_tol"] },
  circle: { name: "Circle", c: "--violet", on: "circle", says: "It flies laps around a circle, as one.", main: ["radius", "laps", "lap_t"], more: [] },
  path: { name: "Path", c: "--lime", on: "waypoints", says: "It flies from point to point, as one, and lands below the last one. x and y count from where it docked.", main: ["waypoints", "path_speed", "path_pause", "path_heading"], more: [] },
  land: { name: "Land", c: "--mint", says: "It comes down slowly, and the motors stop on touchdown.", main: ["land_speed"], more: ["land_speed_low", "land_slow_below"] },
};
const EXTRA = Object.keys(BLOCKS).filter((k) => BLOCKS[k].on), isOn = (k) => { const v = eff(BLOCKS[k].on); return Array.isArray(v) ? v.length > 0 : !!v; };
const canAdd = (k) => eff("task") === "dock" && !eff("include")?.length && !isOn(k);
const atBlock = () => { const now = blocksNow(); return now.some((b) => b.id === S.at.mission) ? S.at.mission : now[0]?.id; };
const mission = {
  id: "mission", name: "Mission", title: "The mission", says: "What the flight does, in order.",
  now() { const T1 = S.plan?.T, more = EXTRA.filter(isOn).map((k) => `a ${BLOCKS[k].name.toLowerCase()}`); return T1 ? `${Math.round(T1)} s${eff("task") === "hover" ? " of hover" : more.length ? `, with ${more.join(" and ")}` : ", no extras"}` : ""; },
  list: () => blocksNow().map((b) => pick(b.id, BLOCKS[b.id].name, { now: secs(b.t1 - b.t0), c: BLOCKS[b.id].c })).join("") + `<div class="adds">${EXTRA.filter(canAdd).map((k) => add(`+${k}`, BLOCKS[k].name, BLOCKS[k].c)).join("")}</div>`,
  chosen: (k) => k === atBlock(),
  pick(k) { if (k[0] !== "+") { sound("tick"); S.at.mission = S.lit = k; } else { sound("on"); S.at.mission = S.lit = k.slice(1); setValue(BLOCKS[S.at.mission].on, k === "+path" ? points("square") : true); } draw(); look(); },
  tune(box) {
    const id = atBlock(), b = BLOCKS[id]; S.shownBlock = id; if (!b) return;
    box.append(about(b.name, b.says, { c: b.c, button: b.on ? '<button type="button" class="btn quiet" data-remove>Remove</button>' : "" }), group(b.main, { folds: b.more.length ? [["Fine tuning", b.more]] : [] }));
  },
  told() { if (S.shownBlock !== atBlock()) drawTune(); },                     // the plan has another block here now
  click(e) { if (e.target.closest("[data-remove]")) remove(S.at.mission); },
};
function remove(id) { sound("off"); S.at.mission = "hover"; S.lit = null; setValue(BLOCKS[id].on, id === "path" ? [] : false); draw(); look(); }

// ------------------------------------------------------------------ step 5: the physics
const PHYSICAL = [
  { id: "air", name: "Air", c: "--mint", model: ["aero"], effects: "aero_effects", groups: ["air", "flow"], says: "How air acts on the rotors and the cages, and how modules disturb each other.",
    now: () => ({ none: "None: only thrust", upstream: "The first published model", regularised: "Simple formulas", analytic: "Jets, drag, ground effect", navier_stokes: "Computed on a grid" })[model("aero")] },
  { id: "wind", name: "Wind", c: "--mint", model: ["wind"], groups: ["wind"], says: "Air that moves by itself, indoors or outdoors.", now: () => ({ off: "None", mean: "Steady", ou: "Random drafts", dryden: "Outdoor gusts" })[model("wind")] },
  { id: "joints", name: "Cages and joints", c: "--rose", model: ["structure"], groups: ["joints"], says: "What the cages are made of, and how docked modules are held together, touch and bend.",
    now: () => ({ rigid: "Nothing bends", compliant: "The joints give", elastic: "Cages bend" })[model("structure")] + (model("structure") !== "rigid" && eff("bushing_break") ? ", joints can break" : "") },
  { id: "motors", name: "Motors and battery", c: "--violet", model: ["actuators"], effects: "actuator_effects", groups: ["motors"], says: "How a real motor, its driver and the battery differ from a perfect rotor.", now: () => ({ ideal: "Perfect", crazyflie: "Slow, noisy, sagging" })[model("actuators")] },
  { id: "sensors", name: "Sensors", c: "--sky", model: ["sensing", "positioning"], effects: "sensor_effects", groups: ["sensors"], says: "What each module measures, and how it works out where it is.",
    now: () => (model("sensing") === "truth" ? "Every module knows exactly where it is" : { mocap: "Motion capture and motion sensor", lighthouse: "Laser beacons and motion sensor", uwb: "Radio beacons and motion sensor", none: "Only the motion sensor" }[eff("positioning")]) },
  { id: "control", name: "Control", c: "--amber", model: ["controller"], groups: ["controller"], says: "How each module and the docked structure are steered.", now: () => ({ centralised: "One controller for all", distributed: "Each its own, and neighbours talk", decentralised: "Each its own, and nobody talks" })[eff("controller")] },
  { id: "engine", name: "Engine and clocks", c: "--ink-3", model: ["sim", "seed"], groups: ["run"], says: "What computes the motion, how fast its clocks tick, and which draw of the noise it flies.", now: () => `${engines().map(simName).join(", ")}, seed ${eff("seed") ?? "at random"}` },
];
const REAL = { full: ["Real", "Air, bending cages, slow motors, noise, wind"], ideal: ["Ideal", "Perfect motors and joints. Fast"] };
const physics = {
  id: "physics", name: "Physics", title: "The physics", says: "How close to a real drone the flight is.",
  now: () => `${REAL[eff("realism")][0]}, in ${engines().length > 1 ? plural(engines().length, "engine") : simName(engines()[0])}`,
  list: () => `<div class="two">${Object.entries(REAL).map(([k, [name, says]]) => `<button type="button" class="choice" data-k="=${k}"><b>${name}</b><span>${says}</span></button>`).join("")}</div>${PHYSICAL.map((p) => pick(p.id, p.name, { says: p.now(), c: p.c })).join("")}`,
  chosen: (k) => (k[0] === "=" ? k.slice(1) === eff("realism") : k === S.at.physics),
  pick(k) { if (k[0] === "=") { sound("press"); setValue("realism", k.slice(1)); } else { sound("tick"); S.at.physics = k; draw(); } },
  tune(box) {
    const p = PHYSICAL.find((x) => x.id === S.at.physics), f = (level, own) => S.order.filter((n) => p.groups.includes(S.F.get(n).group) && level.includes(S.F.get(n).level) && S.F.get(n).drone === own && ![...p.model, p.effects, "task", "include", "include_gap", "include_order"].includes(n));
    box.append(about(p.name, p.says, { c: p.c }), group([...p.model, ...f(["essential", "advanced"], false)]));
    if (p.effects) box.append(group([p.effects]));
    const folds = [["Expert settings", f(["expert"], false)], ["Numbers of the drone", f(["advanced", "expert"], true)]].filter(([, l]) => l.length);
    if (folds.length) box.append(group([], { folds }));
  },
};

// ------------------------------------------------------------------ step 6: everything
const all = {
  id: "all", name: "All settings", title: "All settings", says: "Everything, by group.", find: "Search: battery, wind, seed",
  now: () => (S.total ? `${S.total} changed` : "None changed"),
  list() {
    const of = (tier) => S.ui.sections.filter((s) => s.tier === tier).map((s) => pick(s.id, s.title, { now: S.count[s.id] ? `${S.count[s.id]} changed` : "" })).join("");
    return pick("changed", "Changed", { says: "What you changed, in any step", now: S.total || "0" }) + Object.entries(S.ui.tiers).map(([tier, name]) => family(name, of(+tier))).join("") + family("As a file", pick("file", "Settings file", { says: "Read it, or write in it" }));
  },
  chosen: (k) => !S.q && k === S.only,
  pick(k) { sound("tick"); S.only = k; S.q = S.find.all = ""; $("find").value = ""; draw(); $("all").scrollTop = 0; },
  search(q) { S.q = q.trim(); refresh(); $("all").scrollTop = 0; },
  foot: () => '<a class="btn quiet" href="settings.html" target="_blank" rel="noopener" title="Where every value comes from, in a new tab">Settings page</a>',
  tune() { S.only ??= S.total ? "changed" : S.ui.sections[0].id; $("yaml-body").hidden = S.only !== "file" || !!S.q; if (!$("yaml-body").hidden) lines(); },
  told() { $("yaml-body").hidden = S.only !== "file" || !!S.q; },
};

// ------------------------------------------------------------------ the frame around the steps
const STEPS = [drone.step, structure, experiment.step, mission, physics, all], step = () => STEPS.find((s) => s.id === S.step);
export const stepOf = (n) => { const f = S.F.get(n), g = f.group; return f.drone || g === "drone" ? "drone" : g === "assembly" ? "structure" : g === "mission" && n !== "hover_tol" ? "mission" : g === "checks" || /^(include|task)/.test(n) ? "experiment" : g === "recording" ? "all" : "physics"; };
function drawSteps() {
  const wrong = new Set([...Object.keys(S.fieldErr), ...Object.keys(S.markErr), ...(missingEngine() ? ["sim"] : [])].map(stepOf)); if (S.yamlErr) wrong.add("all");
  for (const s of STEPS) {
    const b = $(`step-${s.id}`), bad = wrong.has(s.id), on = s.id === S.step;
    b.querySelector("span").textContent = s.now(); b.setAttribute("aria-selected", String(on)); b.tabIndex = on ? 0 : -1;
    b.toggleAttribute("data-wrong", bad); b.querySelector("i").textContent = bad ? "!" : STEPS.indexOf(s) + 1; b.querySelector(".sr").textContent = bad ? " has an error" : "";
  }
}
function drawList() { const s = step(); fill($("board"), s.list(S.find[s.id] ?? "") || '<p class="empty">Nothing matches.</p>', s.chosen); }
function drawTune() {
  const s = step(), here = s.id === "all";
  giveBack(); $("simple").hidden = here; $("all").hidden = !here; if (!here) S.q = "";
  const what = `${s.id} ${s.shown?.() ?? S.at[s.id] ?? ""}`, top = what === S.shown ? $("simple").scrollTop : 0; S.shown = what;       // the same thing drawn again stays where it was scrolled to
  $("simple").replaceChildren(); s.tune($("simple")); $("simple").scrollTop = top; drawFoot(); refresh();
}
function drawFoot() { const s = step(), next = STEPS[STEPS.indexOf(s) + 1]; $("foot").innerHTML = s.alone?.() ? s.foot() : `<span>${s.foot?.() ?? ""}</span><button type="button" class="btn next" id="next">Next: ${next ? next.name.toLowerCase() : "fly"}${NEXT}</button>`; }
function draw() { drawTune(); drawList(); drawSteps(); drawBlocks(); }
// Nothing advances by itself: a step opens when it is pressed. at: what is picked in it
export function go(id, at = null) {
  const s = STEPS.find((x) => x.id === id) ?? STEPS[0]; S.step = s.id; if (at != null) id === "all" ? (S.only = at) : (S.at[id] = at);
  $("pick").setAttribute("aria-labelledby", `step-${s.id}`); $("tune").setAttribute("aria-label", `Fine-tune: ${s.name.toLowerCase()}`);
  $("pick-title").textContent = s.title; $("pick-says").textContent = s.says;
  $("find").hidden = !s.find; if (s.find) Object.assign($("find"), { placeholder: s.find, ariaLabel: `Search in ${s.name.toLowerCase()}`, value: S.find[s.id] ?? "" });
  if (s.id === "all") S.q = (S.find.all ?? "").trim();
  $("board")._html = null; $("board").scrollTop = 0; draw();
  shown();
}
const shown = () => $("board").querySelector('[aria-pressed="true"]')?.scrollIntoView({ block: "nearest" });
function reveal(n) {                                                         // the step with this setting, and the setting itself
  const s = stepOf(n); go(s); let el = S.rows.get(n)?.el;
  if (!el || !$("simple").contains(el)) { go("all", S.F.get(n).group); el = S.rows.get(n)?.el; }
  if (!el) return; if (el.closest("details")) el.closest("details").open = true;
  el.scrollIntoView({ block: "center" }); el.querySelector("input, select, button.switch, .ctl button")?.focus({ preventScroll: true });
}
// The block that was pressed plays its own part of the plan and is lit in the picture, until it is pressed again. Another step changes nothing here
function look() {
  const b = S.lit && blocksNow().find((x) => x.id === S.lit), k = b ? S.pv.keyframes.findIndex((x) => x.id === (b.id === "rise" ? "stage" : b.id)) : -1;
  if (S.scene && !S.picking) S.scene.show(k >= 0 ? k : null);
  if (S.job?.status !== "running") S.picture?.at(b ? (b.t0 + b.t1) / 2 : null);
}

// ------------------------------------------------------------------ what flies: the structure's settings, the experiment's over them, and on top what you changed
const mine = () => Object.fromEntries([...new Set([...Object.keys(S.values), ...Object.keys(S.base), ...Object.keys(S.exp?.values ?? {})])].filter(changed).map((n) => [n, eff(n)]));
export function compose(own, { base = S.base, exp = S.exp } = {}) {
  const { drone } = S.values, wanted = { ...base, ...exp?.values, ...own, ...(drone ? { drone } : {}) };
  if (base !== S.base || exp !== S.exp) S.comment = "";                      // it told of another structure or experiment
  S.base = base; S.exp = exp; S.fieldErr = {}; S.values = Object.fromEntries(Object.entries(wanted).filter(([n, v]) => !idle(n, v, wanted.include)));
  syncAll(); refresh(); scheduleYaml();
}
function pickStructure(s) {
  const own = mine(); for (const n of Object.keys(own)) if (S.F.get(n).group === "assembly" || ["fail_modules", "task", "include"].includes(n)) delete own[n];
  compose(own, { base: s.values, exp: experiment.withStructure(S.exp, s.values.cage ?? usual("cage")) }); drawTune();
}
function layers() {                                                          // of a file: which structure it is, which experiment, and what is changed beyond them
  const s = shapes().find(fits)?.values ?? Object.fromEntries([...SHAPE, "include"].map((n) => [n, eff(n)]));
  S.base = Object.fromEntries(Object.entries(s).filter(([n, v]) => alike(n, v, eff(n))));
  S.exp = experiment.found();
}

// ------------------------------------------------------------------ the mission on its time axis
// From the plan's keyframes: a block ends where its keyframe is. The climb before a failure belongs to the hover.
function blocksNow() {
  const ks = (S.pv?.keyframes ?? []).filter((k) => k.t != null), out = []; let t = 0;
  for (const k of ks.slice(1)) {
    const id = { stage: "rise", target: "rise", dock: "dock", hover: "hover", end: "hover", recover: "recover", circle: "circle", path: "path", land: "land" }[k.id];
    if (k.id === "fail") { if (out.at(-1)?.id === "hover") out.at(-1).t1 = k.t; out.push({ id: "fail", t0: k.t, t1: k.t + (eff("outage_t") ?? 0.5) }); t = out.at(-1).t1; continue; }
    if (id) out.push({ id, t0: t, t1: k.t }); t = k.t;
  }
  return out;
}
function drawBlocks() {
  const T1 = S.plan?.T; if (!T1) return;
  const least = "max(1.5rem, 24px)", at = (t) => `${(100 * t) / T1}%`;
  fill($("blocks"), blocksNow().map((b, i, l) => {
    const w = (100 * (b.t1 - b.t0)) / T1, B = BLOCKS[b.id], narrow = w < 5, was = l[i - 1], left = was ? `max(${at(b.t0)}, ${at(was.t0)} + ${least} + 2px)` : at(b.t0);       // a short block is as wide as a finger needs, and the next one begins after it
    return `<button type="button" class="block" data-id="${b.id}" data-k="${b.id}" style="--c:var(${B.c});left:calc(${left} + 1px);width:max(${at(b.t1)} - ${left} - 2px, ${least})" title="${B.name}: ${B.says}" aria-label="${B.name}, ${secs(b.t1 - b.t0)}">${narrow ? "" : `<b>${B.name}</b><small>${secs(b.t1 - b.t0)}</small>`}</button>`;
  }).join(""), (k) => k === S.lit);
}
// The plan as an exposure: the planned state of every module at each keyframe, with the way in between
const ease = (x) => (x < 0.5 ? 4 * x * x * x : 1 - (-2 * x + 2) ** 3 / 2);
function planned(pv) {
  const ks = pv.keyframes.map((k, i) => ({ ...k, i })).filter((k) => k.t != null), T1 = ks.at(-1).t, count = 121, n = pv.missions.reduce((a, m) => a + m.N, 0), p = new Float32Array(count * n * 7), kinds = [], of = [], scale = [], qa = new THREE.Quaternion(), qb = new THREE.Quaternion(), arm = S.F.get("drone_arm").default;
  for (const m of pv.missions) for (const key of m.kinds) { const t = m.types[key]; let i = kinds.indexOf(t.rods); if (i < 0) i = kinds.push(t.rods) - 1; of.push(i); scale.push(t.arm / arm); }
  for (let c = 0; c < count; c++) {
    const t = (c / (count - 1)) * T1; let j = ks.findIndex((k) => k.t >= t); j = Math.max(j, 1);
    const a = ks[j - 1], b = ks[j], f = ease(Math.min(Math.max((t - a.t) / Math.max(b.t - a.t, 1e-6), 0), 1)); let o = c * n * 7;
    for (const m of pv.missions) for (let i = 0; i < m.N; i++, o += 7) {
      const A = m.states[a.i], B = m.states[b.i], way = b.id === "path" && m.path?.line, at = way && way[Math.round(((t - a.t) / Math.max(b.t - a.t, 1e-6)) * (way.length - 1))];
      for (let d = 0; d < 3; d++) p[o + d] = way ? at[d] + (1 - f) * (A.pos[i][d] - way[0][d]) + f * (B.pos[i][d] - way.at(-1)[d]) : A.pos[i][d] + f * (B.pos[i][d] - A.pos[i][d]);
      qa.fromArray(A.quat[i]).slerp(qb.fromArray(B.quat[i]), f).toArray(p, o + 3);
    }
  }
  return posed({ p, count, n, T: T1, kinds, of, scale, events: [{ label: "SNAP", t: ks.find((k) => k.id === "dock")?.t ?? T1 / 2 }] });
}
const PAD = () => 36 * unit(), LOOK = { fill: 0.86, base: 0.09, gap: 0.86, line: 0.55, whole: 0.3 };
function picture(f, planOnly) {                                          // the plan is pale, a real flight has its full ink
  const old = S.picture, el = T('<div class="exposure"></div>'), host = $("plan-picture");
  host.append(el);
  const axis = () => { S.picture.options.axis = Math.max(host.clientWidth - 2 * PAD(), 60); };
  S.picture = mount(el, null, { ...LOOK, ...(planOnly ? { solid: 0.5, ghost: 0.17 } : { solid: 0.96, ghost: 0.3 }) });
  axis(); new ResizeObserver(axis).observe(host); S.picture.show(f);
  if (old) { old.watch.disconnect(); old.el.dataset.old = ""; setTimeout(() => old.el.remove(), 600); }
}

// ------------------------------------------------------------------ the plan, from the server
// Mark the settings that a build error is about: what was changed in the same group comes first, then those it names with their own word
// or its plural (not in the hints at its end). A name with a _ is meant, "cage" may be just a word.
function markErrors(msg) {
  const words = new Set(msg.split(/\((?:check|try|see)\b/i)[0].toLowerCase().match(/[a-z][a-z0-9_]*/g) || []), short = msg.length > 160 ? `${msg.slice(0, 160)}…` : msg;
  const named = S.order.filter((n) => n.length > 2 && (words.has(n) || words.has(`${n}s`) || words.has(`${n}es`))), meant = named.some((n) => n.includes("_")) ? named.filter((n) => n.includes("_")) : named, groups = new Set(meant.map((n) => S.F.get(n).group));
  for (const n of [...S.order.filter((n) => changed(n) && groups.has(S.F.get(n).group)), ...meant]) S.markErr[n] = short;
}
const preview = debounce(async (seq) => {
  if (seq !== S.seq.pv) return;
  const pv = $("pv"), scope = layoutSignature(), yaml = S.yaml; let out;
  if (!S.calm) { pv.dataset.busy = "true"; S.match = null; drawLaunch(); }
  try { out = await api("preview", { yaml }); } catch (e) { out = { ok: false, error: e.message }; }
  if (seq !== S.seq.pv) return;
  pv.dataset.busy = "false"; S.calm = false; S.markErr = {}; S.configPending = false;
  $("pv-error").hidden = out.ok; pv.dataset.pv = out.ok ? "ready" : "error";
  if (!out.ok) {
    if (S.picking) setPicking(false);
    S.previewScope = null; $("pv-error-text").textContent = `${out.error.replace(/^./, (c) => c.toUpperCase())}${/[.!?]$/.test(out.error) ? "" : "."}`; markErrors(out.error);
    const named = Object.keys(S.markErr).filter((n) => S.rows.has(n)).slice(0, 2);
    $("pv-error-acts").innerHTML = S.yamlErr ? '<button type="button" class="btn" data-text>Show the settings file</button>' : named.map((n) => `<button type="button" class="btn" data-reveal="${n}">Show ${esc(S.F.get(n).label.replace(/^[A-Z](?![A-Z])/, (c) => c.toLowerCase()))}</button>`).join("");
    refresh(); drawLaunch(); return;
  }
  S.previewScope = scope; planIs(out); drawPlan();
  await checkMatch(++S.seq.match); keep(yaml);
}, 40);
function planIs(out) {                                                       // in words and on the time axis
  $("pv").dataset.pv = "ready"; S.pv = { ...out, length: S.drone.length }; S.plan = { T: out.keyframes.filter((k) => k.t != null).at(-1).t }; if (S.job && S.job.status !== "running") S.job = null;
  if (!blocksNow().some((b) => b.id === S.lit)) S.lit = null;
  titles(); refresh(); drawBlocks(); drawLaunch();
}
function drawPlan() { drawScene(); picture(planned(S.pv), true); look(); }
function drawScene() { if (S.scene) { S.scene.set(S.pv, eff("cage_color") != null); $("pv").dataset.drawn = ""; look(); } }
// The browser keeps the last run whole, so that the page is complete at once when it is opened again: what the file means, and the plan without its poses
function keep(yaml) { remember("fly-last", JSON.stringify({ version: S.version, yaml, values: S.values, comment: S.comment, drone: S.drone, plan: { ...S.pv, missions: S.pv.missions.map((m) => ({ ...m, states: null })) }, match: S.match })); }
function kept(yaml) { try { const last = JSON.parse(recall("fly-last")); return last?.yaml === yaml && last.version === S.version && Object.keys(last.values).every((n) => S.F.has(n)) && last.drone.values.length === S.order.filter((n) => S.F.get(n).drone).length && Object.keys(S.drone).every((k) => k in last.drone) ? last : null; } catch { return null; } }     // what an older version kept may lack something
function titles() {
  const s = S.pv.summary, other = eff("drone") !== S.F.get("drone").default && S.drone.name;
  $("pv-what").textContent = S.pv.what ?? "";
  $("pv-facts").textContent = [plural(s.modules, "module"), s.task === "dock" ? plural(s.pairs, "joint") : "", other, PHYSICS[eff("realism")], engines().map(simName).join(", ")].filter(Boolean).join(", ");
}
async function checkMatch(seq) {           // was exactly this flown already?
  if (!S.gallery || ghosts.wrong()) return;
  let out; try { out = await api("match", { yaml: S.yaml, ...ghosts.asked() }); } catch { return; }
  if (seq !== S.seq.match) return;
  S.match = out.match; ghosts.refuse(out.error); drawLaunch();
}

// ------------------------------------------------------------------ flying
function estimate() {                                                      // s, measured on a laptop with 16 cores
  const s = S.pv.summary, real = eff("realism") === "full", n = ghosts.times(), side = Math.min(Math.ceil((navigator.hardwareConcurrency || 4) / 2), 8);              // many flights share half of the cores
  return n > 1 ? 7 + (real ? 0.05 : 0.018) * s.modules * s.planned_s * Math.ceil(n / side) : ((real ? 5 : 2.5) + (real ? 0.08 : 0.01) * s.modules * s.planned_s) * engines().length;
}
const roughly = (s) => (s < 55 ? `${Math.ceil(s / 5) * 5} s` : s < 3000 ? `${Math.max(1, Math.round(s / 60))} min` : `${(s / 3600).toFixed(1)} h`);
// Several engines: the first two side by side. Their recordings are folders in one run
const watchAll = (id) => { const at = id.lastIndexOf("/"), of = id.slice(at + 1); return engines().length > 1 && engines().includes(of) ? `index.html?${engines().slice(0, 2).map((e) => `r=${encodeURIComponent(`${id.slice(0, at)}/${e}`).replaceAll("%2F", "/")}`).join("&")}&play=1` : watchUrl(id); };
const name = () => $("run-name").value.trim();
const ready = () => !S.runBusy && !S.configPending && $("pv").dataset.pv === "ready" && !blocked() && !ghosts.wrong();
function drawLaunch() {
  const j = S.job, el = $("launch"), n = ghosts.times(); $("ghosts").hidden = $("run-name").hidden = j?.status === "running";
  // what is there stays as it is while it says the same: the button only goes pale when the answer takes a while
  const put = (html) => { if (el._html !== html) el.innerHTML = el._html = html; if ($("run")) $("run").disabled = !ready(); };
  if (j?.status === "running") {
    const p = j.progress ?? 0;
    put(`<b class="ending">In the air</b><div class="bar" role="progressbar" aria-label="Progress"><i></i></div><p id="far"></p><div class="acts"><button type="button" class="btn" id="stop">Stop</button></div>`);
    el.querySelector(".bar i").style.width = `${100 * p}%`; el.querySelector(".bar").setAttribute("aria-valuenow", Math.round(100 * p));
    $("far").innerHTML = j.sim_t == null ? "Getting ready" : `${j.flown ? `<b>${j.flown}</b> of ${j.count} flights are down` : `${j.count ? `${j.count} flights, ` : ""}<b>${secs(j.sim_t)}</b> of ${secs(j.planned_s)} flown`}, in ${secs(j.wall_s)}`;
    return;
  }
  const fly = (label, cls = "") => `<button type="button" class="btn ${cls}" id="run">${cls ? PLAY : ""}${label}</button>`, watch = (id, url, label) => `<div class="again"><a class="btn main fly-it"${id} href="${url}">${PLAY}${label}</a>${fly("Fly it again")}</div>`;
  if (j) {
    const bad = j.status === "error" || (j.status === "failed" && !j.run_id);
    return put(bad ? `<b class="ending end" data-r="fail">${j.status === "error" ? "It did not start" : "It stopped"}</b><pre tabindex="0">${esc((j.log_tail ?? []).slice(-8).join("\n"))}</pre>${fly("Try again")}`
      : j.status === "cancelled" ? `<b class="ending">Stopped</b>${fly("Fly it again", "main fly-it")}`
      : `<b class="ending end" data-r="${j.status !== "passed" ? "fail" : (j.passed ?? j.flown) === j.flown ? "pass" : ""}">${esc(j.end ?? (j.status === "passed" ? "Held" : "Failed"))}</b>${watch("", j.kind === "many" ? openUrl({ many: true, id: j.run_id }) : watchAll(j.run_id), "Watch")}`);
  }
  const m = S.match;
  put(m ? `<p>${m.id.startsWith("@gallery/") ? "It comes with the simulator" : "You flew exactly this before"}: <b class="end" data-r="${m.passed ? "pass" : "fail"}">${esc(m.end ?? (m.passed ? "Held" : "Failed"))}</b></p>${watch(' id="open-run"', openUrl({ many: n > 1, id: m.id }), "Watch it")}`
    : `${fly(n > 1 ? `Fly ${n} ghosts` : "Fly", "main fly-it")}<p>${S.pv ? `${ghosts.flights(secs(S.pv.summary.planned_s))}, ready in about ${roughly(estimate())}` : "Preparing"}</p>`);
}
async function run() {
  if (!ready()) return;
  const called = name() || defaultName(); S.runBusy = true; sound("launch"); if (S.picking) setPicking(false);
  S.job = { status: "running" }; drawLaunch();                               // at once; the server says the rest
  try {
    const out = await api("run", { yaml: S.yaml, name: called, force: true, ...ghosts.asked() });
    S.job = out.job; $("fill").hidden = false; $("fill").style.left = "0%"; drawLaunch(); poll();
  } catch (e) { S.job = { status: "error", log_tail: [e.message] }; sound("fail"); drawLaunch(); }
  S.runBusy = false;
}
const defaultName = () => [S.pv?.what ?? "Flight", ...EXTRA.filter(isOn).map((k) => BLOCKS[k].name.toLowerCase())].join(", ");
let timer = null;
async function poll() {
  clearTimeout(timer); const j = S.job; if (!j || j.status !== "running") return;
  try { const now = (await api("jobs")).jobs.find((x) => x.id === j.id); if (now && S.job === j) S.job = now; } catch { /* the server is busy: ask again */ }
  const now = S.job;
  if (now.status === "running") {
    const t = Math.min(now.sim_t ?? 0, S.plan.T); $("fill").style.left = `${(100 * t) / S.plan.T}%`; if (now.sim_t != null) S.picture?.at(t);
    drawLaunch(); timer = setTimeout(poll, 1000); return;
  }
  $("fill").hidden = true; S.picture?.at(null);
  if (now.run_id) {
    now.end ??= (await api(`run-scenario?id=${encodeURIComponent(now.run_id)}`).catch(() => null))?.end;
    flight(now.run_id).then((f) => { if (S.job === now) picture({ ...f }, false); }).catch(() => {});
  }
  sound(now.status === "passed" ? "done" : now.status === "cancelled" ? "off" : "fail", { kind: "events" }); drawLaunch();
}

// ------------------------------------------------------------------ files, notes, what the browser remembers
let gone = null;
// undo: what the button in the note does. A note with a button stays longer
function note(text, undo = null) {
  const n = $("note"); n.textContent = text; delete n.dataset.gone; clearTimeout(gone);
  if (undo) { const b = T('<button type="button">Undo</button>'); b.addEventListener("click", () => { sound("tick"); undo(); n.dataset.gone = ""; }); n.append(b); }
  gone = setTimeout(() => { n.dataset.gone = ""; }, undo ? 15000 : 5000);
}
const remember = (k, v) => { try { v == null ? localStorage.removeItem(k) : localStorage.setItem(k, v); } catch { /* storage off */ } }, recall = (k) => { try { return localStorage.getItem(k); } catch { return null; } };
const open = (text, how = "") => { S.job = null; return loadText(text, how); };
async function importRun(id) {
  try {
    const out = await api(`run-scenario?id=${encodeURIComponent(id)}`);
    S.fromRun = out.yaml; await open(out.yaml, `Loaded the settings of “${out.label}”.`);
  } catch (e) { note(`Could not load that run: ${e.message}`); await open(S.draft0); }
}
// A run that the browser kept from an older version may name settings that are gone: it goes on without them. -> [text, their names]
function fitting(text) {
  const lost = [], kept = text.split("\n").filter((line) => { const key = /^(\w+)\s*:/.exec(line)?.[1]; if (key) { if (S.F.has(key)) lost.skip = false; else { lost.push(key); lost.skip = true; } } else if (/^#/.test(line)) lost.skip = false; return !lost.skip; });
  return [lost.length ? kept.join("\n") : text, [...lost]];
}
const START = "";                                                            // nothing set: nine Crazyflies in a square

function wire() {
  const canvas = $("pv-canvas"), tag = $("pv-module"); let pointer = null, held = null;
  // a point of the path is taken, moved at its height, and let go: only when the block Path is open and one structure flies it
  const reach = (e) => (S.step === "mission" && atBlock() === "path" && S.pv?.missions.length === 1 && !S.picking ? S.scene?.pointAt(e.clientX, e.clientY) : null);
  canvas.addEventListener("pointerdown", (e) => {
    held = e.isPrimary && e.button === 0 ? reach(e) : null; if (!held) return;
    e.stopImmediatePropagation(); canvas.setPointerCapture(e.pointerId); S.scene.held = true; S.scene.controls.enabled = false; S.scene.point(held.userData.i);
  }, true);
  canvas.addEventListener("pointermove", (e) => {
    if (!held) { if (!S.picking) canvas.style.cursor = reach(e) ? "move" : ""; return; }
    const p = S.scene.movePoint(held, e.clientX, e.clientY), [dx, dy] = S.pv.missions[0].offset, v = [...eff("waypoints")]; v[3 * held.userData.i] = +(p.x - dx).toFixed(2); v[3 * held.userData.i + 1] = +(p.y - dy).toFixed(2);
    held.now = v; S.rows.get("waypoints").ctl.set(v);
  });
  for (const kind of ["pointerup", "pointercancel"]) canvas.addEventListener(kind, () => { if (!held) return; const v = held.now; held = null; S.scene.held = false; S.scene.controls.enabled = true; S.scene.point(null); if (v) { sound("snap"); setValue("waypoints", v); } });
  canvas.addEventListener("pointerdown", (e) => { if (e.isPrimary && e.button === 0) pointer = [e.pointerId, e.clientX, e.clientY]; });
  canvas.addEventListener("pointermove", (e) => {
    if (!S.picking) return;
    const hit = S.scene.moduleAt(e.clientX, e.clientY), box = $("pv-view").getBoundingClientRect();
    S.scene.hoverModule(hit?.i); tag.hidden = !hit;
    if (hit) { tag.textContent = `Module ${hit.i}`; tag.style.left = `${Math.min(e.clientX - box.left + 12, box.width - 90)}px`; tag.style.top = `${Math.min(e.clientY - box.top + 12, box.height - 30)}px`; }
  });
  canvas.addEventListener("pointerleave", () => { tag.hidden = true; S.scene?.hoverModule(null); });
  canvas.addEventListener("pointercancel", () => { pointer = null; });
  canvas.addEventListener("pointerup", (e) => {
    if (!pointer || pointer[0] !== e.pointerId) return;
    const moved = Math.hypot(pointer[1] - e.clientX, pointer[2] - e.clientY); pointer = null;
    if (!S.picking || moved > 6) return;
    const hit = S.scene.moduleAt(e.clientX, e.clientY); if (hit) { sound("tick"); updateFailure(hit.i); }
  });
  $("pv-pick-done").addEventListener("click", () => { sound("press"); setPicking(false); });
  $("pv-error").addEventListener("click", (e) => { const b = e.target.closest("[data-reveal], [data-text]"); if (!b) return; sound("tick"); if (b.dataset.reveal) return reveal(b.dataset.reveal); go("all", "file"); $("yaml").focus(); });
  const steps = $("steps"), press = (id, at = null, loud = true) => { if (loud) sound("tick"); go(id, at); params.set("step", id); replaceUrl(); };
  steps.addEventListener("click", (e) => { const b = e.target.closest("[data-step]"); if (b) press(b.dataset.step); });
  steps.addEventListener("keydown", (e) => {
    const at = STEPS.findIndex((s) => s.id === S.step), to = { ArrowRight: at + 1, ArrowDown: at + 1, ArrowLeft: at - 1, ArrowUp: at - 1, Home: 0, End: STEPS.length - 1 }[e.key]; if (to == null) return;
    e.preventDefault(); const s = STEPS[(to + STEPS.length) % STEPS.length]; press(s.id); $(`step-${s.id}`).focus();
  });
  $("find").addEventListener("input", (e) => { const s = step(); S.find[s.id] = e.target.value; s.search?.(e.target.value); drawList(); $("board").scrollTop = 0; });
  $("find").addEventListener("keydown", (e) => { if (e.key === "Enter" && !step().search) $("board").querySelector("[data-k]")?.click(); });
  $("board").addEventListener("click", (e) => {
    const b = e.target.closest("[data-k]"); if (!b) return;
    if (!b.matches(".add")) for (const x of $("board").querySelectorAll(b.matches(".choice") ? ".choice" : ".tile, .pickrow")) x.setAttribute("aria-pressed", String(x === b));             // at once; the list says it again when the answer is there
    step().pick(b.dataset.k);
  });
  for (const el of [$("simple"), $("foot")]) { for (const kind of ["input", "change"]) el.addEventListener(kind, (e) => step().typed?.(e)); el.addEventListener("keydown", (e) => { if (e.key === "Enter") step().enter?.(e); }); }
  $("simple").addEventListener("click", (e) => step().click?.(e));
  $("foot").addEventListener("click", (e) => {
    if (!e.target.closest("#next")) return step().click?.(e);
    const next = STEPS[STEPS.indexOf(step()) + 1]; if (next) { press(next.id); return $(`step-${next.id}`).focus({ preventScroll: true }); }
    const main = $("launch").querySelector(".fly-it, #run, #stop"); if (main?.id === "run") main.click(); else if (main) { main.focus(); main.classList.remove("here"); void main.offsetWidth; main.classList.add("here"); }      // it flies; and if it has flown already, it shows where to watch it
  });
  $("blocks").addEventListener("click", (e) => { const b = e.target.closest("[data-k]"); if (!b) return; sound("tick"); const id = b.dataset.k; S.lit = S.lit === id && S.step === "mission" ? null : id; press("mission", id, false); look(); });
  $("launch").addEventListener("click", async (e) => { if (e.target.closest("#run")) run(); if (e.target.closest("#stop") && S.job.id) { sound("press"); await api(`jobs/${S.job.id}/cancel`, {}).catch((err) => note(err.message)); poll(); } });
  $("tune").addEventListener("click", (e) => { if (e.target.closest(".switch, .chip, .seg button:not([aria-pressed])")) sound(e.target.closest('[aria-checked="false"].switch') ? "on" : "tick"); }, true);
  $("yaml").addEventListener("input", () => { lines(); S.seq.yaml++; S.seq.pv++; S.configPending = true; drawLaunch(); fromYaml($("yaml").value, ++S.seq.parse); });
  $("start-over").addEventListener("click", () => { const was = S.yaml, exp = S.exp.key, many = ghosts.state(); sound("off"); ghosts.reset(); open(START); press("drone", null, false); note("Started over.", () => { S.remembered = exp; ghosts.reset(many); open(was); }); });
  ghosts.wire(() => press("experiment"));
  $("import-file").addEventListener("click", () => $("file").click());
  $("file").addEventListener("change", async (e) => { const f = e.target.files[0]; if (!f) return; open(await f.text(), `Loaded ${f.name}.`); e.target.value = ""; });
  $("drone-file").addEventListener("change", async (e) => { const f = e.target.files[0]; if (f) await drone.opened(f); e.target.value = ""; });
  $("export").addEventListener("click", () => { const n = (S.pv?.what ?? "scenario").replace(/×/g, "x").replace(/[^A-Za-z0-9._-]+/g, "-").toLowerCase(); save(new Blob([S.yaml], { type: "text/yaml" }), `${n}.yaml`); });
  addEventListener("keydown", (e) => {
    if (e.key === "Escape" && S.picking) { e.preventDefault(); return setPicking(false); }
    if ((e.ctrlKey || e.metaKey) && e.key === "Enter") { e.preventDefault(); return run(); }
    if (e.target.closest("input, textarea, select, [contenteditable]")) { if (e.key === "Escape" && e.target.type === "search") { e.target.value = ""; e.target.dispatchEvent(new Event("input", { bubbles: true })); } return; }
    if (e.key === "/") { e.preventDefault(); if ($("find").hidden) go("all"); $("find").focus(); }
    else if (e.key === " " && S.scene && !S.picking && !e.target.closest("button, a, summary")) { e.preventDefault(); S.scene.setPlaying(!S.scene.playing); }
  });
}

// The first picture is the whole page: its data comes with it (data-from in simulate.html), and the last run is kept in the browser. Only
// the 3-D view and the picture of the flight are drawn after it. A run that has to be asked for first comes in one go when it is there
async function main() {
  initTheme(); initBar(() => { S.scene?.retheme(); redrawAll(); });
  Object.assign(page, { note, go, draw, shown, refresh, drawList, drawFoot, compose, mine, preview: () => preview(++S.seq.pv), drone: drone.fly, loaded: layers, ready: () => drawLaunch(), playing: (on) => S.scene?.setPlaying(on), wrong: drawSteps,
    often() { if (S.job?.status !== "running") S.job = null; S.match = null; drawLaunch(); checkMatch(++S.seq.match); },          // how many fly, or what makes them differ
    refreshed() { if (!S.step) return; step().told?.(); ghosts.told(); drawList(); drawSteps(); remember("fly-experiment", S.exp?.key); } });
  let start;
  try {
    const [fields, lib, experiments, drones] = await Promise.all([api("fields"), api("scenarios"), api("experiments"), api("drones"), api("start").then((x) => { start = x; })]);
    for (const f of fields.fields) { S.F.set(f.name, f); S.order.push(f.name); }
    S.ui = fields.ui; S.gallery = start.gallery; S.version = start.version; S.lib = lib.scenarios; S.drones = drones.drones; experiment.take(experiments); drone.know(start.drone);
  } catch (e) { $("sim").dataset.state = "error"; $("pv").dataset.pv = "ready"; $("pv-facts").textContent = `Could not read the settings (${e.message}). Check that the server is still running, then reload.`; throw e; }
  buildForm(); ghosts.begin(); wire();
  const [draft, lost] = fitting(recall(DRAFT) || START); S.draft0 = draft; if (lost.length) note(`Left out of the run that this browser kept, because this version has no such setting: ${lost.join(", ")}.`);
  const asked = params.get("run") || params.get("s"), known = !asked && (S.draft0 ? kept(S.draft0) : { ...start, yaml: START, values: {}, comment: "" });
  adopt({ drone: start.drone, values: {}, comment: "" });                   // something to stand on, whatever the text turns out to be
  S.remembered = recall("fly-experiment");
  const first = STEPS.some((s) => s.id === params.get("step")) ? params.get("step") : "drone";
  if (known) {
    if (known.drone.key !== start.drone.key) drone.know(known.drone);
    setYamlText(known.yaml); adopt(known); S.match = known.match; go(first); planIs(known.plan);
  } else if (asked) {
    S.remembered = null;
    await (params.get("run") ? importRun(params.get("run")) : api(`scenario?path=${encodeURIComponent(params.get("s"))}${[...params].filter(([k]) => S.F.has(k)).map(([k, v]) => `&${k}=${encodeURIComponent(v)}`).join("")}`).then((x) => open(x.yaml)).catch((e) => { note(`Could not open ${params.get("s")}: ${e.message}`); return open(S.draft0); }));
    await preview.now(++S.seq.pv); go(first);
  } else { await open(S.draft0); await preview.now(++S.seq.pv); go(first); }
  $("sim").dataset.state = "ready";
  await new Promise((r) => { requestAnimationFrame(() => setTimeout(r)); setTimeout(r, 200); });                 // the picture is on the screen
  try { S.scene = new Scene($("pv-canvas"), $("pv-view"), () => {}); S.scene.setPlaying(!matchMedia("(prefers-reduced-motion: reduce)").matches); }
  catch (e) { console.warn("3-D preview is unavailable", e); $("pv-note").textContent = "This browser cannot draw the 3-D view. Everything else works."; }
  if (!known) { if (S.pv) drawScene(); }
  else if (known.plan.missions[0].states) { S.previewScope = layoutSignature(); drawPlan(); }
  else { S.calm = true; page.preview(); drone.renew(); }
  const jobs = (await api("jobs").catch(() => ({ jobs: [] }))).jobs.filter((j) => j.status === "running"), live = jobs.find((j) => j.kind !== "drone"), testing = jobs.find((j) => j.kind === "drone");
  if (live) { S.job = live; poll(); } if (testing) drone.follow({ ...testing, key: testing.name.replace(/^test /, "") });
}
main();
