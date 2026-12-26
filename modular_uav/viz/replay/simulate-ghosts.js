// Ghosts: the run many times over at once (task: batch), laid over each other and counted. How many, and what makes them differ: chance, or one
// setting that goes from one value to another (config/vary.py). Beside the button that flies them stands how many, and the Experiment step
// has all of it. The address keeps it: times, vary, values, chance.
import { spectrum } from "./exposures.js";
import { T } from "./panels.js";
import { eff, helpHtml, page, rule, S, say, UNIT } from "./settings.js";
import { $, esc, params, plural, replaceUrl } from "./shared.js";
import { sound } from "./sound.js";

const STOPS = [1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512], PRESSES = [1, 8, 16, 32, 64, 128, 256, 512], MOST = 1000, USUAL = 32;
const NONE = { n: 1, one: false, name: null, ask: "", from: "", to: "", words: [], chance: true };       // one: a setting differs, `name`, and not chance alone. ask: the ready question it came from
let G = { ...NONE }, refused = null;                          // refused: what the server says cannot be, such as a drone that is too heavy to lift
export const can = () => eff("task") === "dock" && !eff("include")?.length && eff("aero") !== "navier_stokes";
const TUNE = '<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="M3 6.5h6m5 0h3M3 13.5h2.5m5 0H17"/><circle cx="11.5" cy="6.5" r="2.2"/><circle cx="8" cy="13.5" r="2.2"/></svg>';
const WHY = "Only one structure that docks can fly many times, and not in air on a grid.";
export const times = () => (can() ? G.n : 1), ghosts = () => times() > 1;

// ------------------------------------------------------------------ the setting that differs
const field = () => S.F.get(G.name), worded = (f = field()) => f.choices.length > 0 || f.kind === "bool", unit = (f = field()) => (f.unit ? UNIT[f.unit] || f.unit : "");
const options = (f) => (f.kind === "bool" ? ["true", "false"] : f.choices.filter((c) => c !== "auto" && !(f.name === "aero" && c === "navier_stokes")));
const word = (f, w) => (f.kind === "bool" ? (w === "true" ? "On" : "Off") : say(f.name, w)), size = (f) => (f.kind === "list" ? f.default.length : 1);
const numbers = (text) => String(text).split(/[\s,;]+/).filter(Boolean).map(Number), tidy = (x) => String(+x.toPrecision(2)), low = (s) => s.replace(/^[A-Z](?![A-Z])/, (c) => c.toLowerCase());
const values = () => (worded() ? options(field()).filter((w) => G.words.includes(w)) : [...numbers(G.from), ...numbers(G.to)]);
const here = (f) => { const v = eff(f.name); return v == null ? "automatic" : worded(f) ? low(word(f, String(v))) : `${[v].flat().join(", ")} ${unit(f)}`.trim(); };
// What is wrong with it, in a sentence, or null
export function wrong() {
  if (!ghosts() || !G.one) return refused; const f = field();
  if (worded(f)) return G.words.length < 2 ? "Choose two of them or more." : refused;
  for (const [what, text] of [["first", G.from], ["last", G.to]]) {
    const l = numbers(text); if (l.length !== size(f) || l.some((x) => !Number.isFinite(x))) return `The ${what} value needs ${size(f) > 1 ? `${size(f)} numbers` : "a number"}.`;
    if (l.some((x) => (f.min != null && x < f.min) || (f.max != null && x > f.max))) return `It can be ${f.min != null ? `${f.min} ${f.max != null ? `to ${f.max}` : "or more"}` : `${f.max} or less`}.`;
  }
  return numbers(G.from).join() === numbers(G.to).join() ? "The first and the last value are the same." : refused;
}
// It starts around where the setting stands now
function take(name) {
  const f = S.F.get(name), v = eff(name); Object.assign(G, { name, one: true, ask: "" });
  if (worded(f)) { G.words = options(f); G.chance = true; } else {
    const l = [v ?? 1].flat(), inside = (x) => Math.min(Math.max(x, f.min ?? -Infinity), f.max ?? Infinity); G.chance = false;
    G.from = l.map((x) => tidy(inside(x / 2))).join(", "); G.to = l.map((x) => tidy(inside(x ? 2 * x : 1))).join(", ");
  }
}
function question(q) {
  take(q.name); G.ask = q.ask; if (q.words) G.words = q.words.map(String); else { const v = eff(q.name), l = q.times ? q.times.map((k) => tidy(k * v)) : q.values; const k = l.length / 2; G.from = l.slice(0, k).join(", "); G.to = l.slice(k).join(", "); }
}
const fits = () => { if (G.one && worded()) G.n = G.chance ? Math.max(G.n, G.words.length) : Math.max(G.words.length, 1); };

// ------------------------------------------------------------------ what the rest of the page asks
export const asked = () => ({ times: times(), ...(ghosts() && G.one ? { vary: { name: G.name, values: values(), chance: G.chance } } : {}) });
const range = () => (worded() ? `${values().length} compared` : `${G.from} to ${G.to} ${unit()}`.trim());
export const state = () => ({ ...G, words: [...G.words] });
export function set(more, loud = "tick") {
  G = { ...G, ...more }; refused = null; fits(); if (loud) sound(loud);
  const put = (k, v) => (v == null ? params.delete(k) : params.set(k, v)), one = G.n > 1 && G.one;
  put("times", G.n > 1 ? G.n : null); put("vary", one ? G.name : null); put("values", one ? values().join(",") : null); put("chance", one ? G.chance : null); replaceUrl();
  told(); page.often();
}
export function refuse(why) { why = why ? `${why.replace(/^./, (c) => c.toUpperCase())}.`.replace(/\.\.$/, ".") : null; if (why !== refused) { refused = why; told(); } }
export const reset = (to = NONE) => set(to, null);
export function begin() {                                    // from the address
  const n = Math.round(+params.get("times")), name = params.get("vary"), l = (params.get("values") ?? "").split(",").filter(Boolean); if (n >= 1 && n <= MOST) G.n = n;
  if (!S.ui.vary.can.includes(name)) return;
  take(name); G.chance = params.get("chance") !== "false"; if (worded()) G.words = l; else if (l.length === 2 * size(field())) { G.from = l.slice(0, l.length / 2).join(", "); G.to = l.slice(l.length / 2).join(", "); } fits();
}

// ------------------------------------------------------------------ beside the button: how many, and what differs
export function told() {
  const el = $("ghosts"), n = times(), bad = wrong(); el.dataset.on = String(n > 1); el.dataset.off = String(!can());
  if (document.activeElement !== $("ghosts-n")) $("ghosts-n").value = n;
  for (const b of el.querySelectorAll("[data-step]")) b.disabled = !can() || (b.dataset.step < 0 ? n <= 1 : n >= MOST); $("ghosts-n").disabled = !can();
  const one = n > 1 && G.one, [name, more] = one ? [field().label, bad ?? range()] : n > 1 ? ["ghosts", "They differ by chance"] : ["flight", can() ? "More fly as ghosts" : "It cannot have ghosts"];
  $("ghosts-what").innerHTML = `<b>${esc(name)}</b><small>${esc(more)}</small>${TUNE}`; $("ghosts-what").title = can() ? (one ? `${n} ghosts. ${name}: ${more}` : "What makes the ghosts differ") : WHY;
  const card = $("ghost-card"); if (card) draw(card);
}
const next = (n, step) => (step > 0 ? PRESSES.find((x) => x > n) ?? MOST : PRESSES.findLast((x) => x < n) ?? 1);
const typed = (el) => { const n = Math.min(Math.max(Math.round(+el.value) || 1, 1), MOST); el.value = n; if (n !== G.n) set({ n }); };

// ------------------------------------------------------------------ the card of the Experiment step
export function card() { const el = T('<section class="group ghost" id="ghost-card" aria-labelledby="ghost-title"></section>'); draw(el); return el; }
// What is there stays the same elements while only numbers change, so that a slider can be drawn and a field typed in
function draw(el) {
  const ok = can(), n = times(), one = G.one && ok, f = one ? field() : null, k = STOPS.findLastIndex((x) => x <= n), last = STOPS.length - 1, stop = k < last ? k + (n - STOPS[k]) / (STOPS[k + 1] - STOPS[k]) : k;
  const how = (on, key, name) => `<button type="button" data-how="${key}" aria-pressed="${on}"${ok ? "" : " disabled"}>${name}</button>`;
  const html = `<h4 id="ghost-title">Ghosts</h4><p class="hint">${ok ? "The same run many times at once, laid over each other and counted." : WHY}</p>
    <div class="fld"><label class="name" for="ghost-n">Flights</label><input type="range" id="ghost-slide" min="0" max="${last}" step="any" aria-label="How many flights"${ok ? "" : " disabled"}><span class="num"><input class="field" type="text" inputmode="numeric" id="ghost-n" autocomplete="off"${ok ? "" : " disabled"}></span></div>
    <div class="fld"><span class="name" id="ghost-how">They differ by</span><div class="seg" role="group" aria-labelledby="ghost-how">${how(!one, "chance", "Chance")}${how(!!one, "one", "One setting")}</div></div>
    ${one ? `<label class="sr" for="ghost-name">The setting that differs</label><select class="field" id="ghost-name">${choices()}</select>
    ${worded(f) ? `<div class="chips each" role="group" aria-label="${esc(f.label)}">${options(f).map((w) => `<button type="button" class="chip" data-word="${esc(w)}" aria-pressed="${G.words.includes(w)}">${esc(word(f, w))}</button>`).join("")}</div>`
      : `<div class="span"${size(f) > 1 ? ' data-wide=""' : ""}><label>From ${number("from")}</label><label>to ${number("to")}</label><i aria-hidden="true" id="ghost-scale"></i></div>`}
    <p class="fld-err" id="ghost-err" role="alert"></p><p class="hint now">${effect(f)}</p>
    <div class="fld"><span class="name" id="ghost-chance">Chance as well</span><button type="button" class="switch" role="switch" data-chance aria-checked="${G.chance}" aria-labelledby="ghost-chance"></button></div>`
      : `<p class="hint now">${!ok ? "" : eff("realism") === "ideal" ? "Ideal physics leaves nothing to chance, so all of them would be the same. Let one setting differ, or fly with real physics." : "Other noise, other gusts and slightly other modules in each. It shows how often the run holds."}</p>`}`;
  if (el._html !== html) {
    const held = el.contains(document.activeElement) ? document.activeElement : null, find = held?.id ? `#${held.id}` : held && ["how", "word"].filter((d) => held.dataset[d]).map((d) => `[data-${d}="${CSS.escape(held.dataset[d])}"]`)[0] || (held?.matches("[data-chance]") ? "[data-chance]" : null);
    el.innerHTML = el._html = html; if (find) el.querySelector(find)?.focus({ preventScroll: true });
  }
  const at = (id) => el.querySelector(`#ghost-${id}`), put = (id, v) => { const x = at(id); if (x && (x !== document.activeElement || x.type === "range")) x.value = v; };
  put("n", n); if (!at("slide").matches(":active")) put("slide", stop); at("slide").style.setProperty("--v", `${(100 * stop) / last}%`); if (!one) return;
  put("from", G.from); put("to", G.to); if (at("scale")) at("scale").style.cssText = `background:linear-gradient(90deg, ${Array.from({ length: 13 }, (_, i) => `rgb(${spectrum(i / 12).join(" ")})`).join(", ")})${stands(f)}`; const bad = wrong(); if (at("err").textContent !== (bad ?? "")) at("err").textContent = bad ?? ""; for (const x of ["from", "to"]) at(x)?.setAttribute("aria-invalid", String(!!bad));
}
const stands = (f) => { const v = eff(f.name), a = +G.from, x = (v - a) / (G.to - a); return typeof v === "number" && x >= 0 && x <= 1 ? `;--now:${100 * x}%` : ""; };       // where on the way from the first value to the last it is now
const number = (k) => { const u = unit(), f = field(); return `<span class="num"${u ? ` data-unit="${esc(u)}"` : ""} style="--uw:${u.length}ch"><input class="field" type="text" inputmode="${size(f) > 1 ? "text" : "decimal"}" id="ghost-${k}" autocomplete="off" aria-describedby="ghost-err"></span>`; };
const offered = (q) => S.F.has(q.name) && rule(S.F.get(q.name).when), effect = (f) => (rule(f.when) ? `Now it is ${esc(here(f))}. ${helpHtml(f).split(/(?<=\.)\s/)[0]}` : `It has no effect now, only with ${esc(f.when_text)}.`);
function choices() {                                         // the ready questions, then every setting that can differ and has an effect now, by subject, the ones for experts last
  const l = S.ui.vary.can.map((n) => S.F.get(n)).filter((f) => rule(f.when) || f.name === G.name), one = (f) => `<option value="${f.name}"${f.name === G.name && !G.ask ? " selected" : ""} data-says="now ${esc(here(f))}">${esc(f.label)}</option>`;
  const of = (expert) => S.ui.groups.map((g) => [g.title, l.filter((f) => f.group === g.id && (f.level === "expert") === expert).map(one).join("")]);
  const asks = S.ui.vary.questions.filter((q) => offered(q) || q.ask === G.ask).map((q) => `<option value="?${q.name}"${q.ask === G.ask ? " selected" : ""}>${esc(q.ask)}</option>`).join("");
  return [["How much can it take?", asks], ...of(false), ...of(true).map(([t, some]) => [`${t}, for experts`, some])].filter(([, some]) => some).map(([t, some]) => `<optgroup label="${esc(t)}">${some}</optgroup>`).join("");
}

// ------------------------------------------------------------------ what is pressed and typed, in both places
const many = () => (G.n > 1 ? {} : { n: USUAL });              // whoever says what differs wants more than one
export function wire(show) {                                  // show: opens the Experiment step
  $("ghosts").addEventListener("click", (e) => {
    const b = e.target.closest("button"); if (!b) return;
    if (b.dataset.step) return set({ n: next(times(), +b.dataset.step) });
    show(); const card = $("ghost-card"); card.scrollIntoView({ block: "nearest" }); card.classList.remove("here"); void card.offsetWidth; card.classList.add("here"); (card.querySelector("[data-how][aria-pressed=true]:not(:disabled)") ?? card).focus?.({ preventScroll: true });
  });
  $("ghosts-n").addEventListener("change", (e) => typed(e.target)); $("ghosts-n").addEventListener("focus", (e) => e.target.select());
  $("ghosts-n").addEventListener("keydown", (e) => { const step = { ArrowUp: 1, ArrowDown: -1 }[e.key]; if (step) { e.preventDefault(); e.target.value = next(times(), step); typed(e.target); } if (e.key === "Enter") typed(e.target); });
  const box = $("simple"), inside = (e, s) => e.target.closest(`#ghost-card ${s}`);
  box.addEventListener("click", (e) => {
    const how = inside(e, "[data-how]")?.dataset.how, w = inside(e, "[data-word]")?.dataset.word;
    if (how === "chance") return set({ ...many(), one: false, chance: true }, "press");
    if (how === "one") { if (G.name) G.one = true; else question(S.ui.vary.questions.find(offered)); return set(many(), "press"); }
    if (w) return set({ words: G.words.includes(w) ? G.words.filter((x) => x !== w) : [...G.words, w] });
    if (inside(e, "[data-chance]")) return set({ chance: !G.chance }, G.chance ? "off" : "on");
  });
  box.addEventListener("input", (e) => {
    if (e.target.id === "ghost-slide") { const x = +e.target.value, i = Math.floor(x), n = Math.round(STOPS[i] + (x - i) * ((STOPS[i + 1] ?? STOPS[i]) - STOPS[i])); set({ n: n > 24 ? 8 * Math.round(n / 8) : n }, null); }
    if (e.target.id === "ghost-from" || e.target.id === "ghost-to") set({ [e.target.id.slice(6)]: e.target.value, ask: "" }, null);
  });
  box.addEventListener("change", (e) => { if (e.target.id === "ghost-n") typed(e.target); if (e.target.id === "ghost-slide") sound("tick"); if (e.target.id === "ghost-name") { const v = e.target.value; v[0] === "?" ? question(S.ui.vary.questions.find((q) => q.name === v.slice(1))) : take(v); set({}, null); } });
}
export const flights = (seconds) => (ghosts() ? `${plural(times(), "flight")} of ${seconds}` : `${seconds} of flight`);
