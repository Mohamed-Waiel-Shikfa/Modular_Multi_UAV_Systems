// What can be measured in a recording: every track of the flight page, computed from the frames (so old and new recordings plot
// the same way), for the modules and in the statistics that are chosen under Show.
import { base, clamp, S } from "./state.js";

// The colour of a measurement, wherever it appears (theme.css)
export const COLOUR = { height: "--sky", speed: "--sky", tilt: "--sky", error: "--amber", esterr: "--amber", rotor: "--violet", thrust: "--violet", vbat: "--lime", current: "--lime", air: "--mint", strain: "--rose", gyro: "--coral", acc: "--coral" };
// The menu of measurements, in the order of the tracks
export const FAMILIES = [["Flight", ["height", "speed", "tilt"]], ["Accuracy", ["error", "esterr"]], ["Rotors and battery", ["rotor", "thrust", "vbat", "current"]], ["Air and joints", ["air", "strain"]], ["Motion sensor", ["gyro", "acc"]]];

// ------------------------------------------------------------------ which modules
// S.who: "" all of them, "3" or "3,5" by their ids, "s1" one structure of several, "failing", "working"
const failing = (r) => (r.man.missions ?? []).flatMap((m) => m.failing ?? []);
export function idsOf(r, who = S.who) {
  const all = [...Array(r.n).keys()], bad = new Set(failing(r));
  const ids = !who ? all : who === "failing" ? [...bad] : who === "working" ? all.filter((i) => !bad.has(i)) : /^s\d+$/.test(who) ? r.man.missions?.[+who.slice(1)]?.ids ?? [] : who.split(",").map(Number).filter((i) => i >= 0 && i < r.n);
  return ids.length ? ids : all;
}
export function choices(runs) {            // [[heading, [[who, words]]]], for the list under Show
  const r = runs.reduce((a, b) => (b.n > a.n ? b : a)), ms = r.man.missions ?? [], bad = failing(r).length, one = [...Array(r.n).keys()].map((i) => [String(i), `Module ${i}`]);
  const some = [...(ms.length > 1 ? ms.map((m, i) => [`s${i}`, m.title ?? m.name]) : []), ...(bad ? [["failing", `The ${bad} that fail`], ["working", `The ${r.n - bad} that keep working`]] : [])];
  return r.n === 1 ? [["", [["", "The module"]]]] : [["", [["", `All ${r.n} modules`]]], ...(some.length ? [["Some of them", some]] : []), ["One alone", one]];
}

// ------------------------------------------------------------------ in which statistic
// auto stands alone; of the others any number at once. A line, or a band (half, range), or a line for each (each).
export const STATS = {
  auto: ["Automatic", "Each measurement in what suits it. Its name stands next to the number."],
  whole: ["One body", "The structure as one: its centre of mass, its total load."],
  mean: ["Mean", "The sum over the modules divided by their number."],
  median: ["Median", "Half of the modules lie above it, half below. One that is far off does not move it."],
  mode: ["Mode", "The most common value: the one around which most modules lie."],
  max: ["Largest", "The module with the largest value at each moment."],
  min: ["Smallest", "The module with the smallest value at each moment."],
  half: ["Middle half", "A band that holds the middle half of the modules, and their median."],
  range: ["Full range", "A band from the smallest to the largest, and the mean."],
  std: ["Spread", "The standard deviation: how far the modules differ from their mean."],
  rms: ["RMS", "Root mean square: a mean in which large values count more."],
  sum: ["Total", "All modules added up."],
  each: ["Each", "One line for every module."],
};
const share = (s, q) => { const x = q * (s.length - 1), i = Math.floor(x); return s[i] + (x - i) * ((s[i + 1] ?? s[i]) - s[i]); };          // a quantile of sorted values
function mode(s) {                         // of sorted values: the densest half, again and again (half-sample mode, Bickel and Frühwirth 2006)
  let a = 0, b = s.length;
  while (b - a > 3) { const h = Math.ceil((b - a) / 2); let best = a; for (let i = a; i + h <= b; i++) if (s[i + h - 1] - s[i] < s[best + h - 1] - s[best]) best = i; a = best; b = best + h; }
  if (b - a === 3) { const low = s[a + 1] - s[a], high = s[a + 2] - s[a + 1]; if (low === high) return s[a + 1]; if (low > high) a++; else b--; }
  return b - a === 2 ? (s[a] + s[a + 1]) / 2 : s[a];
}
const total = (s) => s.reduce((a, x) => a + x, 0), mean = (s) => total(s) / s.length;
const OF = { mean, median: (s) => share(s, 0.5), mode, max: (s) => s.at(-1), min: (s) => s[0], sum: total, rms: (s) => Math.sqrt(mean(s.map((x) => x * x))), std: (s) => { const m = mean(s); return Math.sqrt(mean(s.map((x) => (x - m) ** 2))); } };
export const STYLES = ["solid", "dashed", "dotted", "dashdot", "long"];

// A line: {label, values (one per frame, null = no data), style, read}. Styles: solid and the other STYLES, limit (a constant
// bound), thin (one of many). A band is two lines, "faint" (all) or "half": the first carries the label. read: the line whose
// value stands in front.
function lines(r, P, parts, picks) {
  const at = Array.from({ length: r.K }, (_, k) => parts.map((p) => P.each(r, k, p)));
  if (parts.length === 1) return [{ label: `this ${P.part ?? "module"}`, values: at.map(([v]) => (isFinite(v) ? v : null)), style: "solid", read: true }];
  const sorted = at.map((v) => v.filter(isFinite).sort((a, b) => a - b)), per = (f) => sorted.map((s) => (s.length ? f(s) : null)), out = [], named = (s) => (s === "rms" ? "RMS" : STATS[s][0].toLowerCase());
  const curves = picks.filter((s) => OF[s]), what = P.part ? ` ${P.part}` : "";
  if (picks.includes("each")) out.push(...parts.map((_, i) => ({ label: i ? null : `every ${P.part ?? "module"}`, values: at.map((v) => (isFinite(v[i]) ? v[i] : null)), style: "thin", many: parts.length })));
  if (picks.includes("range")) out.push({ label: "range", values: per(OF.min), style: "faint" }, { values: per(OF.max), style: "faint" });
  if (picks.includes("half")) out.push({ label: "middle half", values: per((s) => share(s, 0.25)), style: "half" }, { values: per((s) => share(s, 0.75)), style: "half" });
  if (!curves.length) curves.push(picks.includes("half") ? "median" : "mean");            // a band or many lines alone say no number
  return [...out, ...curves.map((s, i) => ({ label: named(s) + (/max|min/.test(s) ? what : ""), values: per(OF[s]), style: STYLES[i % STYLES.length], read: !i }))];
}

// ------------------------------------------------------------------ what is measured
// Every panel: `each`, the value of one module (or of one of its `parts`) in a frame; `usual`, the statistics that suit it; or
// `whole`, its lines for the structure as one body, which then is the usual view; `about` for the ? button.
export const perFrame = (r, fn) => { const out = new Array(r.K); for (let k = 0; k < r.K; k++) { const v = fn(k); out[k] = v == null || !isFinite(v) ? null : v; } return out; };
const norm3 = (r, name, k, j) => { const o = base(r, name, k) + j, d = r.data; return Math.hypot(d[o], d[o + 1], d[o + 2]); };
const dist3 = (r, a, sa, b, sb, k, i) => { const d = r.data, p = base(r, a, k) + sa * i, q = base(r, b, k) + sb * i; return Math.hypot(d[p] - d[q], d[p + 1] - d[q + 1], d[p + 2] - d[q + 2]); };
const kg = (r, i) => r.man.modules[i]?.mass_kg ?? 1;
const groupsOf = (r, ids) => (ids.length === r.n && r.man.missions?.length ? r.man.missions.map((m) => m.ids) : [ids]);        // the structures, or the chosen modules as one
const push4 = (r, k, i) => { const o = base(r, "thrust", k) + 4 * i, d = r.data; return d[o] + d[o + 1] + d[o + 2] + d[o + 3]; };                    // N
function comError(r, k, ids, axis) {       // cm, |mass-weighted centre - mass-weighted setpoint|: all axes, or z only
  let m = 0, ex = 0, ey = 0, ez = 0; const d = r.data;
  for (const i of ids) {
    const w = kg(r, i), p = base(r, "pose", k) + 7 * i, q = base(r, "target", k) + 3 * i;
    ex += w * (d[p] - d[q]); ey += w * (d[p + 1] - d[q + 1]); ez += w * (d[p + 2] - d[q + 2]); m += w;
  }
  return (100 * (axis === "z" ? Math.abs(ez) : Math.hypot(ex, ey, ez))) / m;
}
function centreSpeed(r, k, ids) {           // m/s, of the mass-weighted centre, central difference
  const a = Math.max(k - 1, 0), b = Math.min(k + 1, r.K - 1), v = [0, 0, 0], d = r.data; let m = 0;
  for (const i of ids) { const w = kg(r, i), p = base(r, "pose", a) + 7 * i, q = base(r, "pose", b) + 7 * i; m += w; for (let c = 0; c < 3; c++) v[c] += w * (d[q + c] - d[p + c]); }
  return b > a ? (r.rate * Math.hypot(...v)) / m / (b - a) : 0;
}
function tiltOf(r, k, ids) {                // degrees, of the mean of their rotor axes: of one module its own
  let x = 0, y = 0, z = 0; const d = r.data;
  for (const i of ids) { const o = base(r, "pose", k) + 7 * i + 3, [a, b, c, w] = [d[o], d[o + 1], d[o + 2], d[o + 3]]; x += 2 * (a * c + b * w); y += 2 * (b * c - a * w); z += 1 - 2 * (a * a + b * b); }
  return (180 * Math.acos(clamp(z / Math.hypot(x, y, z), -1, 1))) / Math.PI;
}
function positioning(r) {                  // the estimator's external fix: {source, hz, latency_s} (manifest fields)
  const f = r.man.fields || {}, src = f.positioning ?? "mocap";
  if (src === "none") return { source: "none" };
  const words = Array.isArray(f.sensor_effects) ? f.sensor_effects : f.sensor_effects?.split(/[\s,]+/);
  const latencyOn = words ? words.includes("all") || words.includes("pos_latency")
    || (words[0]?.startsWith("-") && !words.includes("-pos_latency")) : f.positioning_latency !== false;
  const late = latencyOn ? f[`${src}_latency`] : 0;
  return { source: src, hz: f[`${src}_hz`], latency: late ?? null };
}
const has = (...b) => ({ blocks: b, avail: () => S.runs.some((r) => b.every((x) => r.blocks[x])) });
const SOURCE = { mocap: "motion capture", lighthouse: "Lighthouse", uwb: "UWB" };
const solid = (label, values) => ({ label, values, style: "solid", read: true });
export const PANELS = {
  height: { title: "Height", unit: "m", digits: 3, ...has("pose", "target"),
    about: "Height above the ground. Automatic: the centre of mass of each structure, and dashed where it is sent.",
    each: (r, k, i) => r.data[base(r, "pose", k) + 7 * i + 2],
    whole: (r, ids) => groupsOf(r, ids).flatMap((g, n) => {
      const m = g.reduce((a, i) => a + kg(r, i), 0), z = (name, s) => perFrame(r, (k) => g.reduce((a, i) => a + kg(r, i) * r.data[base(r, name, k) + s * i + 2], 0) / m);
      return [{ ...solid(n ? null : ids.length > 1 ? "centre" : "this module", z("pose", 7)), read: !n }, { label: n ? null : "sent to", values: z("target", 3), style: "dashed" }];
    }) },
  speed: { title: "Speed", unit: "m/s", digits: 2, zero: true, ...has("pose"),
    about: "How fast it moves. Automatic: the centre of the structure, the fastest one when several fly.",
    each: (r, k, i) => centreSpeed(r, k, [i]),
    whole: (r, ids) => { const g = groupsOf(r, ids); return [solid(g.length > 1 ? "fastest" : ids.length > 1 ? "centre" : "this module", perFrame(r, (k) => Math.max(...g.map((x) => centreSpeed(r, k, x)))))]; } },
  tilt: { title: "Tilt", unit: "°", digits: 1, zero: true, ...has("pose"), usual: ["max", "mean"],
    about: "How far a module leans from level. A docked structure leans as one, so its modules agree; when they part, the cages bend.",
    each: (r, k, i) => tiltOf(r, k, [i]), one: (r, k, ids) => tiltOf(r, k, ids) },
  error: { title: "Off target", unit: "cm", digits: 2, log: true, ...has("pose", "target"),
    about: "How far it is from where the controller sends it. Automatic: the centre of the structure, the worst one when several fly, and dashed the vertical part alone. The axis is logarithmic, so an error of a millimetre and a drop of 20 cm are both readable. A step in the target shows as a spike that the controller then closes.",
    each: (r, k, i) => comError(r, k, [i], "xyz"),
    whole: (r, ids) => { const g = groupsOf(r, ids), per = (axis) => perFrame(r, (k) => Math.max(...g.map((x) => comError(r, k, x, axis)))); return [solid(g.length > 1 ? "worst" : ids.length > 1 ? "centre" : "this module", per("xyz")), { label: "vertical", values: per("z"), style: "dashed" }]; } },
  esterr: { title: "Estimate error", unit: "cm", digits: 2, log: true, ...has("est"), usual: ["max"],
    about: (r) => {
      const p = positioning(r);
      if (p.source === "none") return "How far a module's own estimate is from where it really is. positioning: none, so it only integrates its motion sensor: the error grows without bound (dead reckoning).";
      const late = p.latency ? `${(1000 * p.latency).toFixed(0)} ms` : "no";
      return `How far a module's own estimate is from where it really is. Automatic: the worst module. The estimator takes an external ${SOURCE[p.source] ?? p.source} position${p.hz ? ` ${p.hz} times a second` : ""}, with ${late} delay, as if it were current (the Crazyflie firmware does the same), so the error cannot add up. What remains is mostly the delay: the estimate trails by about speed × delay (dashed, for the same module). ${p.source === "lighthouse" ? "Lighthouse adds a slowly varying bias (lighthouse_bias), which stays. " : ""}Set positioning: none to see it drift.`;
    },
    each: (r, k, i) => 100 * dist3(r, "pose", 7, "est", 7, k, i),
    extra: (r, ids) => {                                      // speed x delay of the worst module
      const p = positioning(r); if (!p.latency) return [];
      return [{ label: "speed × delay", style: "dashed", values: perFrame(r, (k) => { let e = -1, at = -1; for (const i of ids) { const x = dist3(r, "pose", 7, "est", 7, k, i); if (x > e) { e = x; at = i; } } return at < 0 ? null : 100 * centreSpeed(r, k, [at]) * p.latency; }) }];
    } },
  rotor: { title: "Rotor speed", unit: "krpm", digits: 1, ...has("cmd"), usual: ["range", "mean"], part: "rotor",
    about: "Over all rotors of the chosen modules. Automatic: the mean, the band from the slowest to the fastest rotor, and dashed the mean command, which the real speed lags. A band that touches the limit means that a rotor can give no more, so the controller has no authority left there.",
    parts: (r, ids) => ids.flatMap((i) => [0, 1, 2, 3].map((j) => 4 * i + j)), each: (r, k, j) => r.data[base(r, r.blocks.omega ? "omega" : "cmd", k) + j],
    extra: (r, ids) => (r.blocks.omega ? [{ label: "command", style: "dashed", values: perFrame(r, (k) => { let s = 0; for (const i of ids) for (let j = 0; j < 4; j++) s += r.data[base(r, "cmd", k) + 4 * i + j]; return s / (4 * ids.length); }) }] : []),
    limit: (r, ids) => Math.max(...ids.map((i) => r.man.modules[i]?.max_rpm ?? NaN)) / 1000 },
  thrust: { title: "Thrust", unit: "% of weight", short: "%", digits: 0, ...has("thrust"), usual: ["range", "mean"],
    about: "What the four rotors of a module push together, as a share of its weight: 100 % carries the module on its own. When some modules fail, the others rise above 100 %.",
    each: (r, k, i) => (100 * push4(r, k, i)) / r.man.modules[i].weight_n, one: (r, k, ids) => (100 * total(ids.map((i) => push4(r, k, i)))) / total(ids.map((i) => r.man.modules[i].weight_n)) },
  air: { title: "Push of the air", unit: "% of weight", short: "%", digits: 1, zero: true, ...has("aero"), usual: ["max", "mean"],
    about: "The force of the air on a module beyond what its own rotors do in still air (the jets of its neighbours, the ground, drag and wind), as a share of its weight. Its controller must cancel it. As one body: the sum over the structure, in which opposite pushes cancel.",
    each: (r, k, i) => (100 * norm3(r, "aero", k, 3 * i)) / r.man.modules[i].weight_n,
    one: (r, k, ids) => { const o = base(r, "aero", k), sum = [0, 1, 2].map((c) => total(ids.map((i) => r.data[o + 3 * i + c]))); return (100 * Math.hypot(...sum)) / total(ids.map((i) => r.man.modules[i].weight_n)); } },
  strain: { title: "Joint strain", unit: "mm", digits: 2, zero: true, blocks: ["weld"], avail: () => S.runs.some((r) => r.blocks.weld && r.man.welds?.length), usual: ["max", "mean"], part: "joint",
    about: "How far each docked pair sits from its place in the plan, from the docking on. Stiff joints stay near 0, flexible ones give under load.",
    parts: (r, ids) => { const s = new Set(ids); return r.man.welds.map((w, j) => (s.has(w.i) || s.has(w.j) ? j : -1)).filter((j) => j >= 0); }, each: (r, k, j) => r.data[base(r, "weld", k) + j] },
  vbat: { title: "Battery", unit: "V", digits: 2, ...has("vbat"), usual: ["min", "mean"],
    about: "Voltage of a module's battery. It sags under current and falls as the charge drains.", each: (r, k, i) => r.data[base(r, "vbat", k) + i] },
  current: { title: "Battery current", unit: "A", digits: 2, zero: true, ...has("current"), usual: ["max", "mean"],
    about: "What a module draws from its battery.", each: (r, k, i) => r.data[base(r, "current", k) + i], one: (r, k, ids) => total(ids.map((i) => r.data[base(r, "current", k) + i])) },
  gyro: { title: "Turning rate", unit: "rad/s", digits: 2, zero: true, ...has("gyro"), usual: ["max", "mean"],
    about: "How fast a module turns, as its motion sensor reports it, with its noise, bias and filter.", each: (r, k, i) => norm3(r, "gyro", k, 3 * i) },
  acc: { title: "Acceleration", unit: "m/s²", digits: 2, ...has("acc"), usual: ["max", "mean"],
    about: "The acceleration that a module's motion sensor reports: about 9.81 m/s² in hover.", each: (r, k, i) => norm3(r, "acc", k, 3 * i) },
};
export const ORDER = FAMILIES.flatMap(([, keys]) => keys);
export const DEFAULT_PLOTS = ["height", "error", "rotor", "air"];

function make(P, r, ids) {
  if (!P.blocks.every((b) => r.blocks[b])) return [];
  const parts = P.parts?.(r, ids) ?? ids, auto = S.stats.includes("auto") || parts.length === 1, out = []; if (!parts.length) return out;
  const picks = auto ? (P.whole ? ["whole"] : P.usual) : S.stats, rest = picks.filter((s) => s !== "whole");
  if (picks.includes("whole")) out.push(...(P.whole ? P.whole(r, ids) : P.one ? [solid("one body", perFrame(r, (k) => P.one(r, k, ids)))] : lines(r, P, parts, ["mean"])));
  if (rest.length) {                                                                       // the bands behind the lines, and every line in its own style
    const more = lines(r, P, parts, rest), behind = more.filter((s) => /faint|half|thin/.test(s.style)), styles = STYLES.filter((s) => !out.some((x) => x.style === s));
    for (const s of more) if (!behind.includes(s) && (rest.some((x) => OF[x]) || !out.length)) { s.style = styles.shift() ?? "long"; s.read = !out.some((x) => x.read); out.push(s); }
    out.unshift(...behind);
  }
  if (auto) out.push(...(P.extra?.(r, ids) ?? []));
  const limit = P.limit?.(r, ids); if (isFinite(limit)) out.push({ label: "limit", values: perFrame(r, () => limit), style: "limit" });
  return out;
}
export function panelSeries(key, r) {
  const ck = `${key}|${S.who}|${S.stats}`;
  if (!r.cache.has(ck)) r.cache.set(ck, make(PANELS[key], r, idsOf(r)));
  return r.cache.get(ck);
}
