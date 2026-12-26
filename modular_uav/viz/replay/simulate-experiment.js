// Step 3 of the Fly page: what is flown with the drone and the structure, and what question that answers. An experiment keeps both and sets
// only its own settings (config/experiments.py). Choosing another one takes them back, and what the user changed stays. An own experiment
// is made from the settings of this run: while it is made, its settings are at work already.
import { $, api, deleteOwn, esc, yours } from "./shared.js";
import { about, add, borrow, family, group, pick, T } from "./panels.js";
import { card as ghosts } from "./simulate-ghosts.js";
import { alike, changed, eff, helpHtml, idle, page, S, setValue, usual } from "./settings.js";
import { sound } from "./sound.js";

const PLAIN = "dock-and-land", OWN = "Your own", LIMITS = ["check_hover_cm", "check_slot_cm", "hover_tol", "check_circle_cm", "check_path_cm", "check_final_cm"];
const X = { list: [], fixed: new Set(), draft: null };                     // draft: {key, title, about, names} of an own one that is being made
export function take({ experiments, fixed }) { X.list = experiments; X.fixed = new Set(fixed); }
const entry = (key) => X.list.find((e) => e.key === key), now = () => entry(S.exp?.key) ?? entry(PLAIN);
const layer = (e, more = {}) => ({ key: e.key, values: e.values, brings: e.brings_structure, under: {}, ...more });
const suits = (e, cage = eff("cage")) => !e.only_for || e.only_for.includes(cage), CAGES = { box: "boxes", tetra: "tetrahedra", triangle: "triangles", hex: "hexagons", dodeca: "dodecahedra", tiling: "tilings" };
const why = (e) => (e.only_for.length === 1 ? `Only for ${CAGES[e.only_for[0]]}. Pick one in step 2 first.` : "Not for tilings, whose modules have different sizes.");

// Of a file: the experiment it names, the one the browser remembers, or the one that most of its settings belong to
export function found() {
  const named = entry(S.values.experiment), kept = entry(S.remembered); S.remembered = null;
  if (named) { delete S.values.experiment; for (const [n, v] of Object.entries(named.values)) idle(n, v, named.values.include) ? delete S.values[n] : (S.values[n] = v); }
  const fit = X.list.filter((e) => Object.keys(e.values).length && Object.entries(e.values).every(([n, v]) => alike(n, v, eff(n)))).sort((a, b) => Object.keys(b.values).length - Object.keys(a.values).length)[0];
  return layer(named ?? kept ?? fit ?? entry(PLAIN));
}
export function withStructure(exp, cage) {                                 // the experiment that goes on with a structure that was just picked
  const e = entry(exp?.key); if (!e || (!e.brings_structure && suits(e, cage))) return exp;
  page.note(e.brings_structure ? `“${e.title}” brings its own structures, so this one makes the plain flight.` : `“${e.title}”: ${why(e).toLowerCase().replace(/\. .*/, "")}, so this one makes the plain flight.`);
  return layer(entry(PLAIN));
}
export const structureNote = () => (now().brings_structure ? `“${now().title}” brings its own structures. Pick one here, and it makes the plain flight.` : "");

function choose(e) {
  const was = S.exp, own = { ...was.under, ...page.mine() }, under = {};
  for (const n of Object.keys(e.values)) if (n in own) { under[n] = own[n]; delete own[n]; }
  let base = was.brings ? was.base : S.base; const more = { under };
  if (e.brings_structure) { more.base = base; base = {}; for (const n of Object.keys(own)) if (S.F.get(n).group === "assembly" || n === "fail_modules") { under[n] = own[n]; delete own[n]; } }
  X.draft = null; page.compose(own, { base, exp: layer(e, more) }); page.draw();
}

// ---- an own experiment
const mayBe = (n) => !X.fixed.has(n) && S.rows.has(n) && n !== "experiment";
const changes = () => [...new Set([...Object.keys(S.exp.values), ...Object.keys(page.mine())])].filter((n) => mayBe(n) && !LIMITS.includes(n) && !X.draft.names.includes(n));
function begin(e = null) { X.draft = e ? { key: e.key, title: e.title, about: e.about, names: Object.keys(e.values).filter((n) => !LIMITS.includes(n)) } : { key: null, title: "", about: "", names: [] }; page.draw(); $("exp-title").focus(); }
function row(n) {
  const el = T(`<div class="taken"></div>`); borrow([n], el, "why");
  el.append(T(`<button type="button" class="info" data-out="${n}" aria-label="Take it out: ${esc(S.F.get(n).label)}" title="Take it out"><svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="m6 6 8 8m0-8-8 8"/></svg></button>`)); return el;
}
function drawAdds() { const n = changes().length, b = $("exp-over"); b.hidden = !n; b.textContent = `Take over the ${n === 1 ? "change" : `${n} changes`} of this run`; $("exp-none").hidden = X.draft.names.length > 0; }
function suggest(q) {
  const words = q.toLowerCase().split(/\s+/).filter(Boolean), hit = (f) => words.every((w) => `${f.name} ${f.label} ${f.help}`.toLowerCase().includes(w)), first = (f) => Number(!words.every((w) => `${f.name} ${f.label}`.toLowerCase().includes(w)));
  const list = words.length ? S.order.map((n) => S.F.get(n)).filter((f) => mayBe(f.name) && !X.draft.names.includes(f.name) && hit(f)).sort((a, b) => first(a) - first(b)) : [];
  $("exp-found").innerHTML = list.slice(0, 6).map((f) => `<button type="button" class="pickrow" data-add="${f.name}"><b>${esc(f.label)}</b><span>${helpHtml(f).split(/(?<=\.)\s/)[0]}</span></button>`).join("");
  $("exp-count").textContent = words.length ? (list.length > 6 ? `6 of ${list.length}. Type more to narrow it.` : list.length ? "" : "No setting matches, or it belongs to the drone or the structure.") : "";
  if (list.length && $("exp-found").getBoundingClientRect().bottom > $("simple").getBoundingClientRect().bottom) $("exp-find").scrollIntoView({ block: "start" });
}
function made(box) {
  const d = X.draft;
  box.append(about(d.key ? "Change your experiment" : "New experiment", "It flies with any drone and any structure, so it sets neither.", { c: "--mint", button: '<button type="button" class="btn quiet" data-cancel>Cancel</button>' }),
    T(`<div class="group form"><label for="exp-title">Title</label><input class="field" id="exp-title" maxlength="60" autocomplete="off" placeholder="Strong drafts" value="${esc(d.title)}"><p class="fld-err" id="exp-title-err" role="alert"></p>
      <label for="exp-about">What question does it answer?</label><textarea class="field" id="exp-about" rows="2" maxlength="240" placeholder="Does the structure hold its place in twice the usual draft?">${esc(d.about)}</textarea></div>`));
  const g = T('<div class="group"><h4>What it changes</h4><p class="hint" id="exp-none">Nothing yet. Add a setting, or take over what you changed in the mission and the physics.</p></div>'); g.append(...d.names.map(row));
  g.append(T(`<div class="finder"><button type="button" class="add" id="exp-over"></button><input class="field" id="exp-find" type="search" autocomplete="off" spellcheck="false" placeholder="Add a setting: wind, laps" aria-label="Add a setting"><p class="hint" id="exp-count" role="status"></p><div id="exp-found"></div></div>`));
  box.append(g, group([...LIMITS, "check_recover_margin", "check_land_cm", "check_land_tilt_deg", "check_land_speed"], { title: "When it counts as held" }), T('<p class="hint">A limit that you change is saved with it.</p>'));
  drawAdds();
}
async function saveIt(force = false) {
  const d = X.draft, title = $("exp-title"), err = $("exp-title-err"), tell = (text, more = "") => { err.innerHTML = esc(text) + more; title.setAttribute("aria-invalid", String(!!text)); title.setAttribute("aria-describedby", "exp-title-err"); if (text) { sound("fail", { level: 0.7 }); title.focus(); } };
  if (!d.title.trim()) return tell("Give it a title, for example what is different in it.");
  const names = [...d.names, ...S.order.filter((n) => S.F.get(n).group === "checks" && changed(n))], values = Object.fromEntries(names.map((n) => [n, eff(n)]));
  let key; try { ({ key } = await api("experiment/save", { name: d.key ?? d.title, title: d.title, about: d.about, values, force: force || !!d.key })); }
  catch (e) { return tell(`${e.message}.`.replace(/\.\.$/, "."), /already/.test(e.message) ? ' <button type="button" class="link" data-force>Save over it</button>' : ""); }
  take(await api("experiments")); const own = page.mine(); for (const n of names) delete own[n];
  X.draft = null; sound("done"); page.compose(own, { exp: layer(entry(key)) }); page.draw(); page.shown(); page.note(`Saved. “${entry(key).title}” is under Your own.`);
}

export const step = {
  id: "experiment", name: "Experiment", title: "Pick an experiment", says: "It flies with your drone and your structure.", find: "Search: wind, failure, alone",
  now: () => now().title,
  list(q) {
    const hit = (e) => q.toLowerCase().split(/\s+/).every((w) => `${e.title} ${e.about} ${Object.keys(e.values).join(" ")}`.toLowerCase().includes(w)), l = X.list.filter(hit), groups = [...new Set(l.filter((e) => !e.own).map((e) => e.group))];
    const one = (e) => pick(e.key, e.title, { says: suits(e) ? `${e.brings_structure ? "Brings its own structures. " : ""}${e.about.split(/(?<=[.?])\s/)[0]}` : why(e) });
    return groups.map((g) => family(g, l.filter((e) => !e.own && e.group === g).map(one).join(""))).join("") + family(OWN, l.filter((e) => e.own).map(one).join("") + `<div class="adds">${add("+new", "New experiment")}</div>`);
  },
  shown: () => (X.draft ? "+new" : now().key),
  chosen: (k) => (X.draft && !X.draft.key ? k === "+new" : k === now().key),
  pick(k) {
    if (k === "+new") { sound("on"); return begin(); }
    const e = entry(k); if (!suits(e)) { sound("fail", { level: 0.7 }); page.note(`“${e.title}”: ${why(e)}`); return page.drawList(); }
    sound("snap"); choose(e);
  },
  tune(box) {
    if (X.draft) return made(box);
    const e = now(), names = Object.keys(e.values), g = group(names, { title: "What it changes" });
    if (!names.length) g.append(T('<p class="hint">Nothing. It is the flight that the others are compared with.</p>'));
    const top = about(e.title, e.about, { c: "--mint" }); if (e.own) top.append(T(yours("experiment")));
    box.append(top, g, ghosts(), group(LIMITS, { title: "When it counts as held", folds: [["More limits", ["check_recover_margin", "check_land_cm", "check_land_tilt_deg", "check_land_speed"]]] }), group(["seed", "sim"], { title: "Look at it again" }));
  },
  foot: () => (X.draft ? '<button type="button" class="btn main" data-save>Save it</button>' : now().own ? '<button type="button" class="btn quiet" data-edit>Change it</button>' : ""),
  told() { if (X.draft && $("exp-over")) drawAdds(); },
  click(e) {
    const at = (s) => e.target.closest(s), d = X.draft;
    if (at("[data-delete]")) {
      const gone = now(); return deleteOwn("experiment", gone.key, gone.title).then(async (yes) => { if (!yes) return; sound("off"); choose(entry(PLAIN)); take(await api("experiments")); page.draw(); page.note(`“${gone.title}” is deleted.`); });
    }
    if (at("[data-edit]")) { sound("on"); return begin(now()); }
    if (at("[data-cancel]")) { sound("off"); X.draft = null; return page.draw(); }
    if (at("[data-save]")) return saveIt(); if (at("[data-force]")) return saveIt(true);
    if (at("#exp-over")) { sound("on"); d.names.push(...changes()); return page.draw(); }
    if (at("[data-add]")) { const n = at("[data-add]").dataset.add; sound("on"); d.names.push(n); page.draw(); S.rows.get(n).ctl.el.querySelector("input, select, button")?.focus(); }
    if (at("[data-out]")) { const n = at("[data-out]").dataset.out; sound("off"); d.names = d.names.filter((x) => x !== n); setValue(n, usual(n)); page.draw(); $("exp-find").focus({ preventScroll: true }); }
  },
  typed(e) { if (e.target.id === "exp-title") { X.draft.title = e.target.value; $("exp-title-err").textContent = ""; e.target.removeAttribute("aria-invalid"); } if (e.target.id === "exp-about") X.draft.about = e.target.value; if (e.target.id === "exp-find" && e.type === "input") suggest(e.target.value); },          // not on "change": that comes while a found setting is pressed
};
