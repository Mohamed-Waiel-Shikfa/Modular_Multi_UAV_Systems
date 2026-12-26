// The flight page (task: replay). Loads runs.json -> replay.json + replay.bin per run, shows the recorded layers in 3-D
// (scene.js) and the measurements as tracks on one time axis (measures.js, tracks.js). Two runs: side by side, one camera, one
// clock. The address holds the view, so a link repeats it (docs/dev/viewer.md).
import * as THREE from "three";
import { $, address, cap, esc, initBar, initTheme, markHtml, ONLINE, openRepeat, params, PAUSE, phaseName, PHYSICS, PLAY, plural, replaceUrl, resultOf, runInfo, simName, unit, unpacked, visit } from "./shared.js";
import { base, clamp, css, differing, REDUCED, runLabels, S, sizeOf, value, VIDEO } from "./state.js";
import { airTicks, animating, aim, camera, controls, DEFAULT_ON, GHOST_GAIN, initRenderer, INPLANE_GAIN, LABELS, moduleAt, moveView, offered, PRESETS, rampTexture, readTheme, render, renderer, resize, runHas, RunView, setCam, setHand, VIEW_OF, VIEWS, zoom } from "./scene.js";
import { choices, COLOUR, DEFAULT_PLOTS, FAMILIES, idsOf, ORDER, PANELS, STATS } from "./measures.js";
import { Track } from "./tracks.js";
import { mount, posed } from "./exposures.js";
import { flightSound, hear, heard, KINDS, sound, soundLevel } from "./sound.js";

const app = $("app"), remember = (k, v) => { try { localStorage.setItem(k, v); } catch { /* storage off */ } }, recall = (k) => { try { return localStorage.getItem(k); } catch { return null; } };

// ------------------------------------------------------------------ loading
async function get(u, kind) { const r = await fetch(u); if (!r.ok) throw new Error(`${u}: HTTP ${r.status}`); return r[kind](); }
const progress = { got: [], total: [] };
function showProgress() {
  const got = progress.got.reduce((a, b) => a + b, 0), tot = progress.total.reduce((a, b) => a + b, 0), mb = (x) => (x / 1e6).toFixed(0);
  $("status").textContent = tot ? `Loading the flight, ${mb(got)} of ${mb(tot)} MB` : "Loading the flight";
}
async function fetchFloats(url, i) {             // the .bin once, streamed into one buffer; a view on it, never copied again
  if (ONLINE) return new Float32Array(await unpacked(url, (got, total) => { progress.got[i] = got; progress.total[i] = total; showProgress(); }));
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
  const total = +r.headers.get("Content-Length") || 0;
  if (!r.body || !total) return new Float32Array(await r.arrayBuffer());
  let buf = new Uint8Array(total), got = 0;
  progress.total[i] = total; progress.got[i] = 0;
  const reader = r.body.getReader();
  for (;;) {
    const { done, value: part } = await reader.read();
    if (done) break;
    if (got + part.length > buf.length) { const b = new Uint8Array(2 * (got + part.length)); b.set(buf.subarray(0, got)); buf = b; }
    buf.set(part, got); got += part.length;
    progress.got[i] = got; showProgress();
  }
  return new Float32Array(buf.buffer, 0, Math.floor(got / 4));
}
function synthLayers(blocks) {                   // recordings of format 1 have no manifest.layers: infer them from the blocks
  const out = {}, add = (name, bs) => { const got = bs.filter((b) => b in blocks); if (got.length) out[name] = { label: LABELS[name], blocks: got, units: {}, note: "" }; };
  add("core", ["t", "pose", "target"]); add("estimate", ["est"]); add("rotors", ["thrust", "omega", "cmd", "rotor_force"]);
  add("forces", ["aero", "total", "bushing"]); add("smoke", ["smoke"]); add("flow", ["flow_xz", "flow_origin", "flow_ground"]);
  add("welds", ["weld"]); add("sensors", ["gyro", "acc"]); add("power", ["vbat", "current"]);
  return out;
}
async function loadRuns() {
  const r = params.getAll("r");
  let list = ONLINE ? r.map((id) => ({ id, url: `g/${id}/` })) : await get("runs.json" + (r.length ? "?" + r.map((x) => `r=${encodeURIComponent(x)}`).join("&") : ""), "json");
  if (params.has("run")) list = list.filter((_, i) => params.getAll("run").includes(String(i)));   // ?run=1: one of the served runs
  if (!list.length && !r.length) { location.replace("gallery.html"); return new Promise(() => {}); }  // no flight named: choose one
  if (!list.length) throw new Error(`there is no run named ${r.join(" or ")}`);
  showProgress();
  return Promise.all(list.map(async (x, i) => {
    const [man, data, info] = await Promise.all([get(x.url + "replay.json", "json"), fetchFloats(x.url + "replay.bin", i), runInfo(x.id).catch(() => null)]);
    const F = man.frame.floats, K = Math.floor(data.length / F), blocks = {};
    for (const [name, off, shape] of man.frame.blocks) blocks[name] = { off, shape, size: shape.reduce((a, b) => a * b, 1) };
    if (!man.layers) { man.layers = synthLayers(blocks); man.layers_skipped = {}; }
    return { man, data, F, K, blocks, info, index: i, folder: x.folder, id: x.id, rate: man.rate_hz, duration: (K - 1) / man.rate_hz, n: man.n, cache: new Map() };
  }));
}

// ------------------------------------------------------------------ what to show
const G = {
  shape: (d, solid = "") => `<svg viewBox="0 0 18 14" aria-hidden="true"><path d="${d}"/>${solid ? `<path class="solid" d="${solid}"/>` : ""}</svg>`,
  arrow: () => G.shape("M2 12 13 3", "M15.5 1l-1.4 5-3.6-4z"),
};
// each view: its colour, its sign, and one line that says how to read it
const LOOK = {
  bodies: ["--ink", G.shape("M3 4.5 9 2l6 2.5v6L9 13l-6-2.5zM3 4.5 9 7l6-2.5M9 7v6")], target: ["--target", G.shape("M9 2l5 5-5 5-5-5z")], est: ["--ink-2", G.shape("M2 7h2.5m2.5 0h3m2.5 0H16")],
  thrust: ["--thrust", G.arrow()], speed: ["--speed", G.shape("M2 7a7 3.6 0 1 0 14 0a7 3.6 0 1 0-14 0")], rforce: ["--rforce", G.arrow()],
  air: ["--air", G.arrow()], total: ["--total", G.arrow()], weld: ["--joint", G.arrow()],
  smoke: ["--smoke-2", G.shape("M4 1.5c2 2-1.500 4 .5 6s-1.500 3-.5 5M9 1.500c2 2-1.500 4 .5 6s-1.500 3-.5 5M14 1.500c2 2-1.500 4 .5 6s-1.500 3-.5 5")], slice: ["--smoke-2", G.shape("M3 2h12v10H3z", "M7 5h4v7H7z")],
  ground: ["--smoke-2", G.shape("M5 4h11l-3 7H2z", "M8 6h4l-1 3H7z")], arrows: ["--ink-2", G.shape("M3 4h9m-2.500-2.500L12.500 4 10 6.500M5 10h9m-2.500-2.500L14.500 10 12 12.500")],
  strain: ["--joint", G.shape("M3 7h12", "M1.500 7a2 2 0 1 0 4 0a2 2 0 1 0-4 0M12.500 7a2 2 0 1 0 4 0a2 2 0 1 0-4 0")], sensors: ["--sky", G.shape("M1.500 9l3-5 3 7 3-8 2.500 6h3")], power: ["--lime", G.shape("M2 3.500h11v7H2zM15.500 6v2", "M4 5.500h5v3H4z")],
};
// The colours of the rotor speeds: hover in the middle, standing still on the left, the limit of the motors on the right
function speedKey(limit) {
  const up = (share) => `+${Math.round(100 * share * (limit - 1))}`, names = [["stopped", 0, 0], ["\u221240", 30, -50], ["hover", 50, -50], [up(0.4), 70, -50], [`${up(1)}%`, 100, -100]];
  return `<span class="ramp speed"><i></i><span>${names.map(([name, at, by]) => `<b style="left:${at}%;translate:${by}% 0">${name}</b>`).join("")}</span></span>`;
}
function keyOf(v) {
  const a = S.runs[0].man.arrows, ideal = S.runs.every((r) => r.man.realism === "ideal"), size = Math.min(...S.runs[0].man.modules.map(sizeOf)), cm = (m) => Math.round(100 * m * size), hover = cm(a.thrust_m_at_hover);
  return {
    target: "Diamond: where each module is sent.", est: `Dashed: where a module thinks it is. Its error is drawn ${GHOST_GAIN} times larger.`,
    thrust: `Blue arrow: thrust of a rotor, ${hover} cm in hover, up to the tick.`, speed: speedKey(Math.max(...S.views.map((x) => x.usualLimit()))),
    rforce: `Whole force of a rotor. Its sideways part is drawn ${INPLANE_GAIN} times larger.`, air: `${ideal ? "Force of the air on a module" : "What the air adds to a module's own rotors"}: ${cm(a.aero_m_per_10pct_weight)} cm for 10% of its weight.`,
    total: `Everything that pushes on a module, ${4 * hover} cm in hover.`, weld: "Force of the joints on a module.", arrows: "Direction of the air in the slice.",
    strain: `<span class="ramp strain"><i></i><span><span>Joint in place</span><span>${S.views[0].strainMax} mm off</span></span></span>`, sensors: "Turning rate and acceleration, as tracks below.", power: "Battery voltage, as a track below.",
  }[v.key];
}
const GROUPS = [["Modules", ["bodies", "target", "est"]], ["Rotors", ["thrust", "speed", "rforce"]], ["Air", ["slice", "smoke", "ground", "arrows"]], ["Forces", ["air", "total", "weld"]], ["Joints and sensors", ["strain", "sensors", "power"]]];
const viewOn = (v) => (v.plots ? v.plots.some((p) => S.plots.includes(p)) : S.on.has(v.key));

function initLayers() {
  const avail = Object.keys(VIEW_OF).filter(offered);
  let on;
  if (params.has("layers")) {
    on = new Set();
    for (let tok of params.get("layers").split(",").map((s) => s.trim()).filter(Boolean)) {
      const neg = tok.startsWith("-"); if (neg) tok = tok.slice(1);
      const keys = tok === "default" ? DEFAULT_ON : tok === "all" ? avail : VIEWS[tok] ? VIEWS[tok].map((v) => v.key) : VIEW_OF[tok] ? [tok] : [];
      for (const k of keys) neg ? on.delete(k) : on.add(k);
    }
  } else on = new Set(DEFAULT_ON);
  S.on = new Set([...on].filter((k) => avail.includes(k) && !VIEW_OF[k].plots));
  const can = Object.keys(PANELS).filter((k) => PANELS[k].avail());
  S.plots = [...new Set(params.has("plots") ? params.get("plots").split(",") : DEFAULT_PLOTS)].filter((k) => can.includes(k));
  for (const k of on) if (VIEW_OF[k]?.plots) for (const p of VIEW_OF[k].plots) if (can.includes(p) && !S.plots.includes(p)) S.plots.push(p);
  const who = params.getAll("focus"); setIds(S.runs.map((_, i) => who[i] ?? (who.length === 1 ? who[0] : "")));            // one for all, or one for each
  S.stats = (params.get("stats") ?? "").split(",").filter((k) => STATS[k]); if (!S.stats.length) S.stats = ["auto"];
}
// Which modules are measured, and how they are summed up: under Measure, next to the numbers that it changes. The picture marks them
const PICKS = [["One number", ["auto", "whole", "mean", "median", "mode", "max", "min", "std", "rms", "sum"]], ["All of them", ["half", "range", "each"]]];
const WHO = [["focus", "who-now"], ["focus-b", "who-now-b"]];        // each of two runs has a list of its own
function buildWho() {
  const open = document.activeElement?.dataset?.stat, two = S.runs.length > 1, names = runLabels(S.runs);
  $("focus").closest(".whose").classList.toggle("two", two);
  S.runs.slice(0, 2).forEach((r, i) => {
    const [list, now] = WHO[i].map($), who = S.who[i], lists = choices(r);
    if (!lists.some(([, l]) => l.some(([k]) => k === who))) lists[0][1].push([who, `Modules ${who.replaceAll(",", ", ")}`]);
    list.innerHTML = lists.map(([name, l]) => { const o = l.map(([k, words]) => `<option value="${k}">${esc(words)}</option>`).join(""); return name ? `<optgroup label="${name}">${o}</optgroup>` : o; }).join("");
    list.value = who; list.disabled = r.n === 1; list.closest("label").hidden = false; if (two) list.setAttribute("aria-label", `Which modules of ${names[i]} are measured`);
    const chosen = who.split(",").length, words = r.n === 1 ? "The module" : !who ? "All modules" : chosen > 2 ? `${chosen} modules` : list.selectedOptions[0].textContent.replace(/^The /, "").replace("keep working", "work");
    now.innerHTML = (two ? `<i class="run-key" style="background:var(${i ? "--run-b" : "--run-a"})"></i>` : "") + esc(!two ? words : !who ? `All ${r.n}` : /^\d+$/.test(who) ? `No. ${who}` : words);
  });
  const [first, ...more] = S.stats.map((k) => STATS[k][0]);
  $("stats-btn").innerHTML = `<span>${first}${more.length ? ` + ${more.length}` : ""}</span><svg viewBox="0 0 10 6" aria-hidden="true"><path d="m1 1 4 4 4-4"/></svg>`;
  $("stats-btn").setAttribute("aria-label", `Summed up as ${S.stats.map((k) => STATS[k][0].toLowerCase()).join(", ")}`);
  $("stats-menu").innerHTML = PICKS.map(([name, keys]) => `<h3>${name}</h3><div class="chips" role="group" aria-label="${name}">${keys.map((k) => `<button type="button" class="chip" data-stat="${k}" aria-pressed="${S.stats.includes(k)}">${STATS[k][0]}</button>`).join("")}</div>`).join("") + `<p id="stats-about"></p>`;
  explain(open ?? S.stats.at(-1));
  if (open) $("stats-menu").querySelector(`[data-stat="${open}"]`).focus({ preventScroll: true });
}
const explain = (k) => { $("stats-about").innerHTML = `<b>${STATS[k][0]}.</b> ${STATS[k][1]}`; };
function setIds(who) { S.who = S.runs.map((r, i) => (who[i] && (idsOf(r, who[i]).length < r.n || r.n === 1) ? who[i] : "")); }
function setWho(who, stats = S.stats) {
  setIds(who); S.stats = stats.length ? stats : ["auto"];
  mark(); buildWho(); for (const t of S.tracks) t.draw();
  writeUrl(); S.dirty = true;
}
function mark() { for (const v of S.views) { v.marked = S.who[v.run.index] ? new Set(idsOf(v.run)) : null; v.lastCol = []; } }
function pick(hit, more) {                         // a click on [run, module], or on nothing (null); more: with Shift
  if (!hit) { if (!more) { setWho([]); sound("off"); } return; }
  const [run, i] = hit, now = /^[\d,]+$/.test(S.who[run]) ? S.who[run].split(",").map(Number) : [], here = now.includes(i);
  const then = !more && here && now.length === 1 ? [] : !more ? [i] : here ? now.filter((x) => x !== i) : [...now, i].sort((a, b) => a - b);
  setWho(S.who.map((w, k) => (k === run ? then.join(",") : w))); sound(S.who[run] ? "on" : "off");
}
function setView(key, state) {
  const v = VIEW_OF[key];
  if (!v.plots) return state ? S.on.add(key) : S.on.delete(key);
  for (const p of v.plots) {
    const i = S.plots.indexOf(p);
    if (state && i < 0 && PANELS[p].avail()) S.plots.push(p); else if (!state && i >= 0) S.plots.splice(i, 1);
  }
  buildTracks();
}
const MISSING = "Not available for this run";
function buildLayers() {                           // the same panel for every run: what this one does not have is struck through
  const ticks = airTicks().out, focus = document.activeElement?.dataset?.view;
  $("layer-list").innerHTML = GROUPS.map(([name, keys]) => {
    const views = keys.map((k) => VIEW_OF[k]), has = (v) => S.runs.some((r) => runHas(r, v)), keysOn = views.filter((v) => has(v) && viewOn(v)).map(keyOf).filter(Boolean);
    if (name === "Air" && ["slice", "smoke", "ground"].some((k) => S.on.has(k) && has(VIEW_OF[k]))) keysOn.unshift(`<span class="ramp air"><i></i><span>${ticks.map((t, i) => `<span>${t}${i === ticks.length - 1 ? " m/s" : ""}</span>`).join("")}</span></span>`);
    const button = (v) => (has(v) ? `aria-pressed="${viewOn(v)}"` : `aria-disabled="true" data-note="${MISSING}"`);
    return `<div class="layer"><h3>${name}</h3><div class="views">${views.map((v) => `<button type="button" class="toggle" data-view="${v.key}" ${button(v)} style="--c:var(${LOOK[v.key][0]})">${LOOK[v.key][1]}<span>${VIEW_NAMES[v.key] ?? v.label}</span></button>`).join("")}</div>
      ${keysOn.length ? `<div class="keys">${keysOn.map((k) => (k.startsWith("<") ? k : `<span>${k}</span>`)).join("")}</div>` : ""}</div>`;
  }).join("") + (VIDEO ? "" : soundsHtml());
  if (focus) $("layer-list").querySelector(`[data-view="${focus}"]`)?.focus({ preventScroll: true });
}
const SOUNDS = { rotors: ["--violet", LOOK.speed[1]], air: ["--mint", LOOK.smoke[1]], events: ["--rose", G.shape("M9 1.500v3M9 9.500v3M2.500 7h3M12.500 7h3M4.500 2.500l2 2M13.500 2.500l-2 2M4.500 11.500l2-2M13.500 11.500l-2-2")], buttons: ["--ink-2", G.shape("M3 4h12v6H3z", "M6 6h6v2H6z")] };
const soundsHtml = () => `<div class="layer"><h3>Sound</h3><div class="views">${Object.entries(KINDS).map(([k, name]) => `<button type="button" class="toggle" data-sound="${k}" aria-pressed="${heard(k)}" style="--c:var(${SOUNDS[k][0]})">${SOUNDS[k][1]}${name}</button>`).join("")}</div>${soundLevel() ? "" : '<div class="keys"><span>The sound is off. M turns it on.</span></div>'}</div>`;
const VIEW_NAMES = { bodies: "Modules", target: "Targets", est: "Estimate", speed: "Speed", rforce: "Force", air: "Air", total: "Total", weld: "Joints", slice: "Slice", strain: "Strain", sensors: "Sensors", power: "Battery" };
function changed() { buildLayers(); writeUrl(); S.dirty = true; }
function writeUrl() {
  if (VIDEO) return;
  params.set("layers", [...S.on, ...Object.keys(VIEW_OF).filter((k) => VIEW_OF[k].plots && viewOn(VIEW_OF[k]))].join(",") || "none");
  params.set("plots", S.plots.join(","));
  params.delete("focus"); if (S.who.some(Boolean)) for (const who of S.who) params.append("focus", who);
  S.stats[0] === "auto" ? params.delete("stats") : params.set("stats", S.stats.join(","));
  replaceUrl();
}

// ------------------------------------------------------------------ titles, what flew
function buildTitles() {
  const two = S.runs.length > 1, names = runLabels(S.runs);
  document.title = `${names.join(" and ")}: flight`;
  $("titles").dataset.two = String(two);
  $("titles").innerHTML = S.runs.map((r, i) => `<div>${`<h1>${two ? `<i class="run-key" style="background:var(${i ? "--run-b" : "--run-a"})"></i>` : ""}${esc(two ? names[i] : r.info?.what ?? r.man.title)}</h1>`}
    <p>${esc(r.info?.did ? `${plural(r.n, "module")} ${r.info.did}. ` : `${plural(r.n, "module")}. `)}</p><span class="phase" data-run="${i}"></span></div>`).join("");
}
function factsOf(r) {
  const info = r.info; if (!info) return `<p>This flight carries no record of its settings.</p>`;
  const checks = Object.entries(info.checks), ok = checks.filter(([, v]) => v).length, res = resultOf(info.passed);
  const old = info.state === "stale" ? `<div class="warn"><b>Flown with older code.</b> It may end differently today.<details><summary>What changed</summary><ul>${info.reasons.slice(0, 8).map((x) => `<li>${esc(x)}</li>`).join("")}</ul></details></div>` : "";
  return `<span class="end ending" data-r="${res}">${esc((info.why ? info.end.split(",")[0] : info.end) || "Not checked")}</span>${info.why ? `<p class="why">${esc(info.why)}</p>` : ""}${old}
    ${checks.length ? `<details class="fact" ${res === "fail" ? "open" : ""}><summary>${ok} of ${plural(checks.length, "check")} met</summary><ul class="checks">${checks.map(([k, v]) => `<li>${markHtml(resultOf(v), `<span class="sr">${v ? "Met:" : "Not met:"}</span>`)}<span>${esc(cap(k))}</span></li>`).join("")}</ul></details>` : ""}
    ${info.notes?.length ? `<div class="fact"><h3>Changed settings</h3><div class="notes">${info.notes.map((n) => `<span>${esc(n)}</span>`).join("")}</div></div>` : ""}
    ${(info.facts ?? []).map(([group, list]) => `<div class="fact"><h3>${esc(group)}</h3><dl>${list.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("")}</dl></div>`).join("")}`;
}
function buildFacts() {
  const [a, b] = S.runs;
  if (b) {
    const d = differing(a, b), names = runLabels(S.runs), key = (i) => `<i class="run-key" style="display:inline-block;width:.625rem;height:.625rem;border-radius:3px;background:var(${i ? "--run-b" : "--run-a"})"></i>`;
    $("facts").querySelector("h2").textContent = "Side by side";
    $("facts-list").innerHTML = S.runs.map((r, i) => `<div class="fact"><h3>${key(i)} ${esc(names[i])}</h3><span class="end" data-r="${resultOf(r.info?.passed)}">${esc(r.info?.end ?? "Not checked")}</span></div>`).join("")
      + `<div class="fact"><h3>${d.length ? `What differs (${d.length})` : "Same settings"}</h3><dl>${d.slice(0, 24).map((x) => `<dt>${esc(x.key.replaceAll("_", " "))}</dt><dd>${x.values.map((v, i) => `<i style="color:var(${i ? "--run-b" : "--run-a"})">${esc(value(x.key, v))}</i>`).join("")}</dd>`).join("")}</dl></div>`;
    $("facts-acts").innerHTML = S.runs.map((r, i) => `<button type="button" class="btn" data-act="repeat" data-run="${i}" aria-label="Repeat ${esc(names[i])}">${key(i)} Repeat</button>`).join("");
    return;
  }
  $("facts-list").innerHTML = factsOf(a);
  $("facts-acts").innerHTML = a.info ? `<a class="btn main" href="simulate.html?run=${encodeURIComponent(a.id)}">Fly it differently</a><button type="button" class="btn" data-act="repeat" data-run="0">Repeat or share</button>${params.has("r") ? `<a class="btn" href="gallery.html?pick=${encodeURIComponent(a.id)}">Compare</a>` : ""}` : "";
}

// ------------------------------------------------------------------ the timeline
const KIND = { APPROACH: "--sky", HOVER: "--ink-3", READY: "--ink-3", WAIT: "--ink-3", CLIMB: "--ink-3", CIRCLE: "--violet", RECOVER: "--amber", HOME: "--amber", FINAL: "--ink-3", LAND: "--mint", DONE: "--ink-3" };
const PAD = () => 18 * unit();                     // px the exposure reaches past both ends of the axis, for half a structure
const turnsOf = ({ man }) => {                        // as viz/exposures.py says it: which structure flies from when on
  const up = (man.missions ?? []).map((_, i) => man.phases.find((p) => p.mission === i && p.phase === "APPROACH")?.t0 ?? 0);
  return new Set(up).size > 1 ? up.map((t, i) => ({ t, ids: man.missions[i].ids })) : null;
};
function flightOf(r) {                             // the poses the exposure needs, from the frames in memory
  const count = Math.min(121, r.K), p = new Float32Array(count * r.n * 7), kinds = [], of = [];
  for (let c = 0; c < count; c++) { const o = base(r, "pose", Math.round((c * (r.K - 1)) / Math.max(count - 1, 1))); p.set(r.data.subarray(o, o + 7 * r.n), c * 7 * r.n); }
  for (const m of r.man.modules) { const rods = m.rods ?? [], key = JSON.stringify(rods); let i = kinds.findIndex((k) => k.key === key); if (i < 0) i = kinds.push({ key, rods }) - 1; of.push(i); }
  return posed({ p, count, n: r.n, T: r.duration, kinds: kinds.map((k) => k.rods), of, scale: r.man.modules.map(sizeOf), events: r.man.events, turns: turnsOf(r) });
}
function clipsOf(r) {                              // the phases of the flight, or whose turn it is when several structures fly one after the other
  const turns = turnsOf(r), end = (p) => p.t1 ?? r.duration;
  if (!turns) return r.man.phases.filter((p) => p.mission === 0 && p.phase !== "DONE").map((p) => ({ name: phaseName(p.phase), t0: p.t0, t1: end(p), why: p.why, colour: KIND[p.phase] ?? "--ink-3", bad: /FAIL/.test(p.phase) }));
  const land = r.man.phases.find((p) => p.phase === "LAND"), last = land?.t0 ?? r.duration;
  return [...turns.map((x, i) => ({ name: (r.man.missions[i].title ?? r.man.missions[i].name).replace(/, .*/, ""), whole: true, t0: x.t, t1: turns[i + 1]?.t ?? last, why: "takes off, docks and hovers", colour: "--sky" })), ...(land ? [{ name: "All land", t0: last, t1: end(land), colour: "--mint" }] : [])];
}
function buildTimeline() {
  const r = S.runs[0], two = S.runs.length > 1, left = (t) => `${(100 * t) / S.T}%`;
  $("clips").innerHTML = clipsOf(r).map(({ name, t0, t1, why, colour, bad, whole }) =>
    `<div class="clip" ${whole ? 'data-whole=""' : ""} data-kind="${bad ? "fail" : ""}" style="--c:var(${colour});left:calc(${left(t0)} + 1px);width:calc(${(100 * (t1 - t0)) / S.T}% - 2px)" data-note="${esc(`${name}, ${t0.toFixed(1)} to ${t1.toFixed(1)} s. ${cap(why ?? "")}`)}"><span>${esc(name)}</span></div>`).join("");
  $("length").textContent = `of ${S.T.toFixed(1)} s`;
  $("timeline").setAttribute("aria-valuemax", S.T.toFixed(2));
  $("strips").replaceChildren(); $("strips").style.setProperty("--strip", two ? "3.25rem" : "6.5rem");
  S.strips = S.runs.map((run) => {
    const el = Object.assign(document.createElement("div"), { className: "exposure" });
    $("strips").append(el);
    const wide = () => { const w = $("strips").clientWidth * (run.duration / S.T); el.style.width = `${w + 2 * PAD()}px`; e.options.axis = w; };      // a shorter flight ends earlier
    const e = mount(el, null, { fill: 0.84, base: 0.08, gap: 0.86, line: 0.5, ghost: 0.26, whole: 0.5 });
    e.show = () => { wide(); e.f = run.flight ??= flightOf(run); e.draw(); };
    new ResizeObserver(() => { wide(); fitClips(); }).observe($("strips"));
    e.show(); el.dataset.at = ""; return e;
  });
}
function buildTracks() {
  const can = ORDER.filter((k) => PANELS[k].avail());
  S.plots.sort((a, b) => ORDER.indexOf(a) - ORDER.indexOf(b));
  for (const t of S.tracks) t.destroy();
  S.tracks = S.plots.map((k) => new Track(k, $("tracks"), (key) => { S.plots = S.plots.filter((x) => x !== key); sound("off"); buildTracks(); buildLayers(); writeUrl(); }));
  $("plots-count").textContent = `${S.plots.length} of ${can.length}`;
  $("plots-menu").innerHTML = FAMILIES.map(([name, keys]) => `<div role="group" aria-label="${name}"><h3>${name}</h3>${keys.map((k) => `<label class="plot" style="--c:var(${COLOUR[k]})" ${can.includes(k) ? "" : `data-note="${MISSING}"`}><input type="checkbox" data-plot="${k}" ${can.includes(k) ? (S.plots.includes(k) ? "checked" : "") : "disabled"}><i></i><span>${PANELS[k].title}</span><small>${PANELS[k].short ?? PANELS[k].unit}</small></label>`).join("")}</div>`).join("");
  fitRows();
}
function fitClips() {                              // a phase whose name does not fit into its clip stays out, and the pointer still tells it; the name of a structure is shortened
  for (const c of $("clips").querySelectorAll(".clip:not([data-whole])")) { const s = c.firstElementChild; s.style.visibility = s.offsetWidth > c.clientWidth - 14 * unit() ? "hidden" : ""; }
}
function fitRows() {                               // rows share the free height, between 40 and 74 px; more tracks scroll
  const free = $("tracks").clientHeight, n = Math.max(S.plots.length, 1), u = unit();
  $("tracks").style.setProperty("--row", `${clamp(Math.floor((free - 5 * u * (n - 1)) / n), 40 * u, 74 * u)}px`);
}
function phaseAt(run, t) {
  const turn = turnsOf(run)?.findLastIndex((x) => t >= x.t) ?? 0, ps = run.man.phases.filter((p) => p.mission === turn), p = ps.find((x) => t >= x.t0 && t < (x.t1 ?? Infinity)) ?? ps[ps.length - 1];
  return p ? phaseName(p.phase) : "";
}
function update() {
  $("clock").textContent = `${S.t.toFixed(1)} s`;
  $("playhead").style.left = `${(100 * S.t) / S.T}%`;
  const tl = $("timeline");
  tl.setAttribute("aria-valuenow", S.t.toFixed(2)); tl.setAttribute("aria-valuetext", `${S.t.toFixed(1)} seconds`);
  for (const el of document.querySelectorAll(".phase[data-run]")) { const now = phaseAt(S.runs[+el.dataset.run], S.t); if (el.textContent !== now) el.textContent = now; }
  S.strips.forEach((e, i) => e.at(Math.min(S.t, S.runs[i].duration)));
  if (S.hover == null) for (const t of S.tracks) t.update(S.t);
}

// ------------------------------------------------------------------ clock and input
function setTime(t) { S.t = clamp(t, 0, S.T); S.dirty = true; }
function setPlaying(p) {
  if (p && S.t >= S.T - 1e-6) S.t = 0;
  S.playing = p; app.dataset.playing = String(p);
  $("play").innerHTML = p ? PAUSE : PLAY; $("play").setAttribute("aria-label", p ? "Pause" : "Play");
  p ? flightSound.start(S.runs[0]) : flightSound.stop();
}
function setSpeed(v) { S.speed = v; for (const b of document.querySelectorAll("#speed button")) b.setAttribute("aria-pressed", String(+b.dataset.speed === v)); }
function setPanel(name, open) { app.dataset[name] = String(open); remember(`flight-${name}`, open ? "1" : "0"); resize(); }
function setCinema(on) { app.dataset.cinema = String(on); app.dataset.show = String(!on && recall("flight-show") !== "0"); app.dataset.facts = String(!on && recall("flight-facts") !== "0"); $("cinema").setAttribute("aria-pressed", String(on)); resize(); if (!on) requestAnimationFrame(() => { fitRows(); for (const t of S.tracks) t.draw(); }); }
const hand = (on = $("hand").getAttribute("aria-pressed") !== "true") => { $("hand").setAttribute("aria-pressed", String(on)); setHand(on); };
function setMenu(name, open) { for (const k of ["plots", "stats"]) { const on = open && k === name; $(`${k}-menu`).hidden = !on; $(`${k}-btn`).setAttribute("aria-expanded", String(on)); } }
const menuOpen = () => ["plots", "stats"].find((k) => !$(`${k}-menu`).hidden);
function setHeight(px, keep = true) { const h = clamp(px, 150, Math.max(innerHeight - 260, 200)); app.style.setProperty("--time", `${h}px`); $("grip").setAttribute("aria-valuenow", h); if (keep) remember("flight-time", h); resize(); fitRows(); }

function viewLink() {                              // the address of exactly this view
  writeUrl();
  const q = new URLSearchParams(params);
  q.set("t", S.t.toFixed(2)); q.set("cam", S.cam); q.delete("play");
  return `${address(location.href).split(/[?#]/)[0]}?${q.toString().replaceAll("%2C", ",").replaceAll("%2F", "/")}`;
}
function picture() {                               // the 3-D view as a PNG, with one line that says what it is
  const cv = renderer.domElement, out = Object.assign(document.createElement("canvas"), { width: cv.width, height: cv.height }), c = out.getContext("2d"), k = renderer.getPixelRatio(), r = S.runs[0];
  c.fillStyle = css("--bg"); c.fillRect(0, 0, cv.width, cv.height);
  render(); c.drawImage(cv, 0, 0);                // drawn in the same task: the WebGL buffer is still there
  c.fillStyle = css("--ink"); c.font = `600 ${15 * k}px ${css("--font")}`;
  c.fillText(`${runLabels(S.runs).join(" and ")}. ${S.runs.length > 1 ? "" : `${simName(r.man.sim)}, ${PHYSICS[r.man.realism] ?? ""}, `}${S.t.toFixed(2)} s`, 16 * k, cv.height - 16 * k);
  return new Promise((done) => out.toBlob(done));
}
const repeat = (i) => openRepeat(S.runs[i].id, { link: viewLink, picture, ...(S.runs.length === 1 && params.has("r") ? { deleted: () => visit("gallery.html") } : {}) }, S.runs[i].info);

let last = null;
function loop(now) {
  if (S.playing) {
    const was = S.t;
    S.t += (last == null ? 0 : Math.min((now - last) / 1000, 0.1)) * S.speed;
    flightSound.update(S.runs[0], Math.min(S.t, S.T), was, S.speed, camera);
    if (S.t >= S.T) { S.t = S.T; setPlaying(false); }                                  // after the sound: an update would start it again
    S.dirty = true;
  }
  last = now;
  if (controls.update()) S.dirty = true;
  if (S.dirty || animating()) { S.dirty = false; render(); update(); }
  requestAnimationFrame(loop);
}

function wire() {
  $("play").addEventListener("click", () => { sound("press"); setPlaying(!S.playing); });
  $("speed").addEventListener("click", (e) => { const b = e.target.closest("button"); if (b) { sound("tick"); setSpeed(+b.dataset.speed); } });
  document.querySelector(".cams").addEventListener("click", (e) => { const b = e.target.closest("button"); if (!b) return; sound("tick"); if (b.dataset.cam) setCam(b.dataset.cam); if (b.dataset.zoom) zoom(+b.dataset.zoom); if (b.id === "cinema") setCinema(app.dataset.cinema !== "true"); if (b.id === "hand") hand(); });
  app.addEventListener("click", (e) => { const b = e.target.closest("[data-hide]"); if (b) { const k = b.dataset.hide; sound(app.dataset[k] === "false" ? "open" : "close"); setPanel(k, app.dataset[k] === "false"); } });
  $("layer-list").addEventListener("click", (e) => {
    const k = e.target.closest("[data-sound]")?.dataset.sound; if (!k) return;
    hear(k, !heard(k)); sound(heard(k) ? "on" : "off"); buildLayers(); $("layer-list").querySelector(`[data-sound="${k}"]`).focus({ preventScroll: true });
  });
  let was = !!soundLevel(); addEventListener("soundchange", () => { if (was !== !!soundLevel()) { was = !was; buildLayers(); } });
  $("layer-list").addEventListener("click", (e) => { const b = e.target.closest("[data-view]"); if (!b || b.ariaDisabled === "true") return; const v = VIEW_OF[b.dataset.view], on = !viewOn(v); sound(on ? "on" : "off"); setView(v.key, on); changed(); });
  $("facts-acts").addEventListener("click", (e) => { const b = e.target.closest('[data-act="repeat"]'); if (b) repeat(+b.dataset.run); });
  $("plots-btn").addEventListener("click", (e) => { e.stopPropagation(); sound("tick"); setMenu("plots", $("plots-menu").hidden); });
  WHO.forEach(([id], i) => $(id).addEventListener("change", (e) => { sound(e.target.value ? "on" : "off"); setWho(S.who.map((w, j) => (j === i ? e.target.value : w))); }));
  $("stats-btn").addEventListener("click", (e) => { e.stopPropagation(); sound("tick"); setMenu("stats", $("stats-menu").hidden); });
  for (const n of ["pointerover", "focusin"]) $("stats-menu").addEventListener(n, (e) => { const k = e.target.closest("[data-stat]")?.dataset.stat; if (k) explain(k); });
  $("stats-menu").addEventListener("click", (e) => {
    e.stopPropagation(); const b = e.target.closest("[data-stat]"), k = b?.dataset.stat; if (!b) return;
    const on = !S.stats.includes(k); sound(on ? "on" : "off");
    setWho(S.who, k === "auto" ? [] : Object.keys(STATS).filter((x) => x !== "auto" && (x === k ? on : S.stats.includes(x))));
  });
  $("plots-menu").addEventListener("change", (e) => {
    const k = e.target.dataset.plot, i = S.plots.indexOf(k);
    e.target.checked ? i < 0 && S.plots.push(k) : i >= 0 && S.plots.splice(i, 1);
    sound(e.target.checked ? "on" : "off"); buildTracks(); buildLayers(); writeUrl(); $("plots-menu").querySelector(`[data-plot="${k}"]`)?.focus();
  });
  document.addEventListener("click", (e) => { if (menuOpen() && !e.target.closest(".menu")) setMenu("", false); });
  // the time axis: press and drag to move, point to read
  const axis = $("timeline"), when = (e) => { const b = axis.getBoundingClientRect(); return clamp((e.clientX - b.left) / b.width, 0, 1) * S.T; };
  let held = false;
  axis.addEventListener("pointerdown", (e) => { held = true; axis.setPointerCapture(e.pointerId); setTime(when(e)); });
  axis.addEventListener("pointermove", (e) => { if (held) return setTime(when(e)); S.hover = when(e); $("ghost").hidden = false; $("ghost").style.left = `${(100 * S.hover) / S.T}%`; for (const t of S.tracks) t.update(S.hover); });
  for (const n of ["pointerup", "pointercancel"]) axis.addEventListener(n, () => { held = false; });
  axis.addEventListener("pointerleave", () => { S.hover = null; $("ghost").hidden = true; for (const t of S.tracks) t.update(S.t); });
  axis.addEventListener("wheel", (e) => { $("tracks").scrollTop += e.deltaY; }, { passive: true });
  for (const el of [$("clips"), $("strips")]) el.addEventListener("click", (e) => { if (innerWidth <= 860) { const b = el.getBoundingClientRect(); setTime(((e.clientX - b.left) / b.width) * S.T); } });      // phones have no overlay
  const grip = $("grip");
  grip.addEventListener("pointerdown", (e) => { grip.setPointerCapture(e.pointerId); const y0 = e.clientY, h0 = $("time").offsetHeight + 12, move = (ev) => setHeight(h0 + y0 - ev.clientY); grip.addEventListener("pointermove", move); grip.addEventListener("pointerup", () => grip.removeEventListener("pointermove", move), { once: true }); });
  grip.addEventListener("keydown", (e) => { const d = { ArrowUp: 24, ArrowDown: -24 }[e.key]; if (d) { e.preventDefault(); e.stopPropagation(); setHeight($("time").offsetHeight + 12 + d); } });
  new ResizeObserver(fitRows).observe($("tracks"));
  // a click on a module measures it alone, with Shift together with the others that are marked, and on empty space all of them again
  const cv = $("canvas"); let down = null;
  cv.addEventListener("pointerdown", (e) => { down = { x: e.clientX, y: e.clientY, t: performance.now() }; });
  cv.addEventListener("pointerup", (e) => { if (down && Math.hypot(e.clientX - down.x, e.clientY - down.y) < 5 && performance.now() - down.t < 500) { const b = cv.getBoundingClientRect(), hit = moduleAt(e.clientX - b.left, e.clientY - b.top, b.width, b.height); if (hit || S.who.some(Boolean)) pick(hit, e.shiftKey); } down = null; });
  addEventListener("keydown", (e) => {
    if (document.querySelector("dialog[open]") || e.ctrlKey || e.metaKey || e.altKey) return;
    const el = e.target.closest?.("button, input, a, select, summary");
    if (el && (e.key === " " || e.key === "Enter")) return;
    if (e.target.closest?.("select") && e.key !== "Escape") return;
    const step = e.shiftKey ? 1 : 1 / S.runs[0].rate, flip = (k) => () => setPanel(k, app.dataset[k] === "false");
    const moves = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key];
    if (moves && $("hand").getAttribute("aria-pressed") === "true") { e.preventDefault(); return moveView(0.06 * moves[0], 0.06 * moves[1]); }
    const act = { " ": () => setPlaying(!S.playing), ArrowLeft: () => setTime(S.t - step), ArrowRight: () => setTime(S.t + step), PageDown: () => setTime(S.t + 1), PageUp: () => setTime(S.t - 1), "+": () => zoom(0.8), "=": () => zoom(0.8), "-": () => zoom(1.25),
      Home: () => setTime(0), End: () => setTime(S.T), 1: () => setCam("follow"), 2: () => setCam("orbit"), 3: () => setCam("side"), 4: () => setCam("top"), 5: () => S.views.every((v) => v.stops) && setCam("tour"), l: flip("show"), i: flip("facts"), f: () => setCinema(app.dataset.cinema !== "true"), p: () => setMenu("plots", $("plots-menu").hidden), h: () => hand(),
      Escape: () => { const k = menuOpen(); if (k) { setMenu("", false); $(`${k}-btn`).focus(); } else if (app.dataset.cinema === "true") setCinema(false); else setWho([]); } }[e.key.length === 1 ? e.key.toLowerCase() : e.key];
    if (act) { e.preventDefault(); act(); }
  });
}

// ------------------------------------------------------------------ start
function applyTheme() {
  S.theme = readTheme();
  S.rampTex?.dispose();
  S.rampTex = rampTexture(S.theme.smoke);
  for (const v of S.views) v.applyTheme(S.theme);
  for (const e of S.strips ?? []) e.draw();
  for (const t of S.tracks) t.draw();
  S.dirty = true;
}
async function main() {
  initTheme(VIDEO); initBar(() => S.runs.length && applyTheme());
  if (VIDEO) app.dataset.video = "true";
  if (params.get("charts") === "0") app.dataset.charts = "false";
  try { S.runs = await loadRuns(); } catch (err) {
    app.dataset.state = "error";
    $("status").innerHTML = `<span>Could not open the flight: ${esc(err.message)}.</span>${params.has("r") ? '<a class="btn" href="gallery.html">Choose another flight</a>' : ""}`;
    throw err;
  }
  S.T = Math.max(...S.runs.map((r) => r.duration));
  S.vmax = Math.max(1e-6, ...S.runs.flatMap((r) => [r.man.flow?.speed_max, r.man.smoke?.on ? r.man.smoke.speed_max : null].filter((x) => x > 0)));
  if (S.vmax < 1e-3) S.vmax = 1;
  initRenderer(); initLayers();
  S.theme = readTheme(); S.rampTex = rampTexture(S.theme.smoke);
  S.views = S.runs.map((r) => new RunView(r));
  const strain = Math.max(...S.views.map((v) => v.strainMax));
  for (const v of S.views) { v.strainMax = strain; v.applyTheme(S.theme); }          // two runs share one scale
  const narrow = innerWidth < 1100, open = (k, small) => String(params.has("panel") ? params.get("panel") === "1" : VIDEO ? k === "show" : recall(`flight-${k}`) ? recall(`flight-${k}`) === "1" : !(narrow && small));
  app.dataset.show = open("show", innerWidth < 900); app.dataset.facts = open("facts", true);
  if (recall("flight-time") && !VIDEO) setHeight(+recall("flight-time"), false);
  buildTitles(); buildFacts(); buildLayers();
  $("play").innerHTML = PLAY;
  app.dataset.state = "ready";
  wire(); resize(); buildTimeline(); buildTracks(); buildWho(); mark();
  if (params.has("t")) S.t = clamp(+params.get("t"), 0, S.T);
  setSpeed(params.has("speed") ? +params.get("speed") : 1);
  const tour = S.views.every((v) => v.stops); document.querySelector('[data-cam="tour"]').hidden = !tour;
  setCam(PRESETS[S.cam] && (tour || S.cam !== "tour") ? S.cam : "follow", false);
  aim(); render(); update();
  window.replay = {
    duration: S.T, ready: false, layers: () => [...S.on], plots: () => [...S.plots],
    // video capture: set the clock, draw, resolve once the frame is on screen
    seek: (t) => { S.t = clamp(t, 0, S.T); render(); update(); return new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r))); },
    // playback at 60 fps for `frames` frames -> ms per frame of the scene update, of the whole render call and between frames
    bench: (frames = 120) => new Promise((res) => {
      const t0 = S.t, out = { update: 0, render: 0, frame: [] };
      let prev = null, i = 0;
      const step = (now) => {
        if (prev != null) out.frame.push(now - prev);
        prev = now; S.t = (t0 + i / 60) % S.T;
        const a = performance.now(); for (const v of S.views) v.update(S.t, S.on);
        const b = performance.now(); render(); update();
        out.update += b - a; out.render += performance.now() - b;
        if (++i < frames) return requestAnimationFrame(step);
        const f = out.frame.sort((x, y) => x - y);
        res({ calls: renderer.info.render.calls, triangles: renderer.info.render.triangles, update_ms: out.update / frames, render_ms: out.render / frames, frame_ms_median: f[f.length >> 1], frame_ms_p95: f[Math.floor(0.95 * f.length)] });
      };
      requestAnimationFrame(step);
    }),
  };
  if (!VIDEO) { if (params.get("play") === "1" && !REDUCED) setPlaying(true); requestAnimationFrame(loop); }
  await document.fonts.ready;
  resize(); for (const t of S.tracks) t.draw();
  render(); update();
  window.replay.ready = true;
}
main().catch((e) => {                                        // such as a browser without WebGL
  if (app.dataset.state !== "error") { app.dataset.state = "error"; $("status").innerHTML = `<span>Could not show the flight: ${esc(e.message)}</span>`; }
  throw e;
});
