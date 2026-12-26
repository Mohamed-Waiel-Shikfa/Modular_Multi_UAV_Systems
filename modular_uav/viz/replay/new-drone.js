// A new drone on the Fly page: from parts, from the numbers of a data sheet, or from a file. While it is made, the panel shows what it could
// do (POST api/drone/check). Used, it becomes a file in my_drones/ (api/drone/save) and flies.
import { $, api, esc } from "./shared.js";
import { facts, head, numbers, odd, PARTS, sure } from "./drone-facts.js";
import { T } from "./panels.js";
import { debounce, HOW, page, plain, S, UNIT } from "./settings.js";
import { sound } from "./sound.js";

export const N = { mode: null, name: "", parts: null, choice: null, typed: {}, bench: "", file: null, out: null, seq: 0 };             // mode: parts, type or file
export async function begin(mode, file = null) {
  if (mode === "parts") { try { N.parts ??= await api("parts"); } catch (e) { return page.note(`Could not read the parts: ${e.message}`); } N.choice ??= { frame: "iflight-evoque-f5", ...one("frame", "iflight-evoque-f5").with }; }
  Object.assign(N, { mode, out: null, file, name: file ? (/^name:\s*["']?(.+?)["']?\s*(#.*)?$/m.exec(file.text)?.[1] ?? file.name) : "" }); page.draw(); check(true);
}
export function leave() { N.seq++; N.mode = null; }

// ------------------------------------------------------------------ from parts
const LIST = { frame: "frames", motor: "motors", propeller: "propellers", battery: "batteries" }, OWN = "own", one = (kind, id) => N.parts[LIST[kind]].find((x) => x.id === id);
const FIELDS = { frame: [["arm_mm", "Middle to motor", "mm"], ["mass_g", "Weight without electronics", "g"]], battery: [["cells", "Cells", ""], ["capacity_mah", "Capacity", "mAh"], ["mass_g", "Weight", "g"]] };
const grams = (g) => (g >= 1000 ? `${+(g / 1000).toPrecision(3)} kg` : `${+(+g).toPrecision(3)} g`), tested = (motor, propeller) => N.parts.tests.some((t) => t.motor === motor && t.propeller === propeller);
// What can be chosen, in groups: [[title, records]]. Propellers that would touch and batteries that would burn the motor are left out
function choices(kind) {
  const c = N.choice, l = N.parts[LIST[kind]], m = one("motor", c.motor), arm = typeof c.frame === "string" ? one("frame", c.frame).arm_mm : +c.frame.arm_mm || 1e9, wide = Math.SQRT2 * arm, fits = (p) => p.diameter_mm < wide;
  if (kind === "frame") return [["", l], ["", [{ id: OWN, name: "A frame of your own" }]]];
  if (kind === "motor") { const good = (x) => N.parts.tests.some((t) => { const p = one("propeller", t.propeller); return t.motor === x.id && fits(p) && p.diameter_mm > 0.55 * wide; }); return [["Tested by their maker with a propeller that fits", l.filter(good)], ["Others", l.filter((x) => !good(x))]]; }
  if (kind === "propeller") { const some = l.filter(fits).sort((a, b) => b.diameter_mm - a.diameter_mm); return [["Tested with this motor by its maker", some.filter((p) => tested(m.id, p.id))], ["Others that fit, the largest first", some.filter((p) => !tested(m.id, p.id))]]; }
  const [low, high] = m.cells; return [[`For this motor: ${low === high ? low : `${low} to ${high}`} cell${high > 1 ? "s" : ""}`, l.filter((b) => b.cells >= low && b.cells <= high)], ["Fewer cells, slower", l.filter((b) => b.cells < low)], ["", [{ id: OWN, name: "A battery of your own" }]]];
}
// Under the name of a part, in its list and when it is chosen: its weight, and what matters about it
const SAYS = { frame: (x) => `${grams(x.mass_g)}, ${x.arm_mm} mm from middle to motor`, motor: (x) => `4 × ${grams(x.mass_g)}, ${x.kv.toLocaleString("en")} RPM per volt`,
  propeller: (x) => `${Math.round(x.diameter_mm)} mm across${x.mass_g ? `, 4 × ${grams(x.mass_g)}` : ""}`, battery: (x) => `${grams(x.mass_g)}, ${x.cells} cell${x.cells > 1 ? "s" : ""}, ${x.capacity_mah.toLocaleString("en")} mAh` };
const says = (kind) => (typeof N.choice[kind] === "string" ? SAYS[kind](one(kind, N.choice[kind])) : "");
const small = (id, unit, value, data = "", more = "") => `<span class="num"${unit ? ` data-unit="${unit}"` : ""} style="--uw:${unit.length}ch"><input class="field" type="text" inputmode="decimal" autocomplete="off" ${id ? `id="${id}"` : ""} ${data} value="${esc(value ?? "")}" ${more}></span>`;
function drawParts(box) {
  const c = N.choice, part = (kind, name) => {
    const own = typeof c[kind] !== "string", now = own ? OWN : c[kind], options = (l) => l.map((o) => `<option value="${esc(o.id)}"${o.id === now ? " selected" : ""}${o.id === OWN ? "" : ` data-says="${esc(SAYS[kind](o))}"`}>${esc(o.name)}</option>`).join("");
    return `<div class="part-row"><label for="p-${kind}">${name}</label><small>${says(kind)}</small><select class="field" id="p-${kind}" data-part="${kind}">${choices(kind).filter(([, l]) => l.length).map(([g, l]) => (g ? `<optgroup label="${esc(g)}">${options(l)}</optgroup>` : options(l))).join("")}</select>${
      own ? `<div class="own-part">${FIELDS[kind].map(([k, label, unit]) => `<label>${label}${small("", unit, c[kind][k], `data-own="${kind}.${k}"`)}</label>`).join("")}</div>` : ""}</div>`;
  };
  box.innerHTML = `<div class="group">${part("frame", "Frame")}${part("motor", "Motor")}${part("propeller", "Propeller")}${part("battery", "Battery")}<div class="fld"><div class="fld-label"><label class="name" for="p-extra">Extra weight</label></div><div class="ctl">${small("p-extra", "g", c.extra_g, "", 'placeholder="0"')}</div></div></div>`;
}
// One part changes, and what it cannot be with changes too: a frame brings a set that flies, a motor the propeller of its test
function pickPart(kind, id) {
  const c = N.choice, was = typeof c[kind] === "string" ? one(kind, c[kind]) : null;
  if (id === OWN) c[kind] = Object.fromEntries(FIELDS[kind].map(([k]) => [k, was?.[k] ?? ""])); else { c[kind] = id; if (kind === "frame") Object.assign(c, one("frame", id).with ?? {}); }
  const offered = (k) => choices(k).flatMap(([, l]) => l);
  if (kind === "motor") c.propeller = choices("propeller")[0][1][0]?.id ?? c.propeller;
  if (!offered("propeller").some((p) => p.id === c.propeller)) c.propeller = offered("propeller")[0]?.id ?? c.propeller;
  if (typeof c.battery === "string" && !choices("battery")[0][1].some((b) => b.id === c.battery)) c.battery = choices("battery")[0][1][0]?.id ?? c.battery;
}

// ------------------------------------------------------------------ from typed numbers: five it must have, the maker's test table, and the rest with what is taken when a field stays empty
const FIVE = { drone_mass: "1.4", drone_arm: "0.225", prop_radius: "0.127", battery_cells: "4", battery_capacity_mah: "4000" };                 // each with an example
const digits = (v) => (Array.isArray(v) ? v.map(plain).join(", ") : typeof v === "boolean" ? (v ? "yes" : "no") : plain(v));
function typedRow(n, example = "") {
  const f = S.F.get(n), u = f.unit ? UNIT[f.unit] || f.unit : "", wide = f.kind === "list";
  return `<div class="fld"><div class="fld-label"><label class="name" for="t-${n}">${esc(f.label)}</label><div class="trust" data-of="${n}" hidden><i></i><span></span></div></div><div class="ctl${wide ? " wide" : ""}"><span class="num"${u ? ` data-unit="${esc(u)}"` : ""} style="--uw:${u.length}ch;${wide ? "width:100%" : ""}"><input class="field" type="text" inputmode="${
    wide || f.kind === "bool" ? "text" : "decimal"}" autocomplete="off" spellcheck="false" id="t-${n}" data-typed="${n}" placeholder="${esc(example)}" value="${esc(N.typed[n] ?? "")}" aria-describedby="t-${n}-err"></span></div><p class="fld-err" id="t-${n}-err" hidden></p></div>`;
}
function drawTyped(box) {
  box.innerHTML = `<div class="group"><h4>These five it must have</h4>${Object.entries(FIVE).map(([n, eg]) => typedRow(n, eg)).join("")}</div>
    <div class="group"><h4><label for="t-bench">The maker’s test table, if there is one</label></h4><p class="hint">Of one motor with its propeller. First the columns with their units, then the rows, and the voltage on a line of its own.</p><textarea class="field bench" id="t-bench" rows="5" spellcheck="false" placeholder="throttle %, thrust g, current A, speed RPM&#10;16 V&#10;50, 447, 3.60, 5780&#10;75, 906, 9.20, 8096&#10;100, 1332, 16.4, 9857">${esc(N.bench)}</textarea></div>
    <div class="group"><h4>The rest</h4><p class="hint">Leave a field empty, and the number in it is taken.</p>${PARTS.map(([name, names]) => [name, numbers(names).filter((n) => !FIVE[n])]).map(([name, l]) => `<details class="more part"><summary>${name}<small>${l.length} number${l.length > 1 ? "s" : ""}</small></summary>${l.map((n) => typedRow(n)).join("")}</details>`).join("")}</div>`;
}
function read() {                                                           // {values, wrong: {name: why}} of what was typed
  const values = {}, wrong = {};
  for (const [n, text] of Object.entries(N.typed)) {
    const f = S.F.get(n), t = text.trim(); if (!t) continue;
    if (f.kind === "bool") { /^(yes|no|on|off|true|false)$/i.test(t) ? (values[n] = /^(yes|on|true)$/i.test(t)) : (wrong[n] = "Type yes or no."); continue; }
    const l = t.split(/[\s,;]+/).filter(Boolean).map(Number), many = f.kind === "list" ? f.default.length : 1;
    if (l.some((x) => !Number.isFinite(x))) wrong[n] = `Type ${many > 1 ? `${many} numbers` : "a number"}, not “${t}”.`; else if (l.length !== many) wrong[n] = `It takes ${many === 1 ? "one number" : `${many} numbers`}.`; else values[n] = f.kind === "list" ? l : l[0];
  }
  return { values, wrong };
}
const missing = () => (N.mode === "type" ? Object.keys(FIVE).filter((n) => !N.typed[n]?.trim()) : []);

// ------------------------------------------------------------------ the result on top, what is chosen below it
const own = (x) => (typeof x === "string" ? x : Object.fromEntries(Object.entries(x).map(([k, v]) => [k, +v])));
export const ask = () => (N.mode === "parts" ? { choice: { ...N.choice, extra_g: +N.choice.extra_g || 0, frame: own(N.choice.frame), battery: own(N.choice.battery) } } : N.mode === "file" ? { yaml: N.file.text } : { values: read().values, bench: N.bench });
const look = debounce(async (seq) => {
  if (seq !== N.seq || !N.mode) return; const wrong = N.mode === "type" ? read().wrong : {};
  for (const el of $("simple").querySelectorAll("[data-typed]")) { const why = wrong[el.dataset.typed], p = $(`t-${el.dataset.typed}-err`); p.textContent = why ?? ""; p.hidden = !why; el.setAttribute("aria-invalid", String(!!why)); }
  if (missing().length || Object.keys(wrong).length) { N.out = null; return result(); }
  let out; try { out = await api("drone/check", { ...ask(), name: N.name || undefined }); } catch (e) { out = { ok: false, error: e.message }; }
  if (seq === N.seq && N.mode) { N.out = out; result(); }
}, 160);
export const check = (now = false) => (now ? look.now(++N.seq) : look(++N.seq));
function result() {                                                         // as high with an error as without one, so that nothing below it moves
  const el = $("d-out"), out = N.out, r = out?.ok ? out.report : null, form = N.mode === "type"; if (!el) return;
  const title = N.name || (N.mode === "file" ? N.file.name : "Your drone"), measured = r && /^(Data sheet|Measured)/.test(out.bench);
  el.innerHTML = `<header class="dhead">${r ? head(r, { name: title, soon: true }) : `<div class="dpic none"></div><div><h3>${esc(title)}</h3></div>`}</header><div class="outcome">${r ? `<dl class="dfacts">${facts(r)}</dl>` : out ? `<p class="dnote bad" role="alert"><i></i><span>${esc(out.error)}</span></p>` : `<p class="hint">${form ? "Type the five numbers below. Then it shows here what the drone can do." : ""}</p>`}</div>`;
  $("d-more").innerHTML = r ? (N.mode === "parts" ? `<p class="dnote${measured ? " good" : ""}"><i></i><span>${measured ? "The maker tested this motor with this propeller, so the thrust is measured." : "Nobody published a test of this motor with this propeller, so the thrust is computed. In hover it is usually within 13 %."}</span></p>` : "") + odd(r) + `<div class="sure">${sure(r)}</div>` : "";
  if (form) for (const t of $("simple").querySelectorAll("[data-of]")) {
    const n = t.dataset.of, v = r?.values.find((x) => x.name === n), typed = !!N.typed[n]?.trim(), how = typed ? "given" : FIVE[n] ? null : v?.how; t.hidden = !how; if (!how) continue;
    t.style.setProperty("--c", `var(${HOW[how]})`); t.lastChild.textContent = typed ? "typed by you" : { computed: "computed", estimated: "estimated", copied: "the same for every drone" }[how]; if (!typed) $(`t-${n}`).placeholder = digits(v.value);
  }
}
export function create(box) {
  const form = T('<div id="d-form"></div>'); if (N.mode === "parts") drawParts(form); if (N.mode === "type") drawTyped(form);
  box.append(T('<div id="d-out"></div>'), form, T('<div id="d-more"></div>')); result();
}
// What is still wrong before it can be used, with the focus on it. -> a sentence, or null
export function unready() {
  const wrong = N.mode === "type" ? [...missing(), ...Object.keys(read().wrong)] : []; if (!wrong.length) return null;
  const el = $(`t-${wrong[0]}`); if (el.closest("details")) el.closest("details").open = true; el.focus(); return missing().length ? "One of the five numbers is missing." : "One of the numbers cannot be read.";
}
export function typed(e) {
  const t = e.target;
  if (t.dataset.part) { if (e.type !== "change") return; sound("tick"); pickPart(t.dataset.part, t.value); drawParts($("d-form")); $(t.id).focus({ preventScroll: true }); return check(true); }
  if (t.dataset.own) { const [kind, k] = t.dataset.own.split("."); N.choice[kind][k] = t.value; } else if (t.id === "p-extra") N.choice.extra_g = t.value; else if (t.dataset.typed) N.typed[t.dataset.typed] = t.value; else if (t.id === "t-bench") N.bench = t.value; else return;
  check();
}
export const named = () => { const h = $("d-out")?.querySelector("h3"); if (h && N.name) h.textContent = N.name; };
