// Step 1 of the Fly page: which drone every module carries, and its sheet: what it can do, how sure its numbers are, the numbers themselves,
// and the test that flies them (task: drone). A number that is changed on the sheet is a setting of this run, as on the command line;
// Save makes a drone of one's own of it. New drones are made in new-drone.js.
import { $, api, deleteOwn, esc, yours } from "./shared.js";
import { facts, guessed, head, numbers, odd, PARTS, quad, sure } from "./drone-facts.js";
import { ask, begin, create, leave, N, named, typed, unready } from "./new-drone.js";
import { add, borrow, family, T, weight } from "./panels.js";
import { changed, debounce, eff, flies, origin, page, S } from "./settings.js";
import { sound } from "./sound.js";

const reports = new Map(), D = { naming: false, guesses: false, seen: null, wanted: null, job: null, seq: 0 };
export const know = (report) => { reports.set(report.key, report); if (!S.drone) flies(report); return report; };
const ask4 = (key) => api(`drone?name=${encodeURIComponent(key)}`), report = async (key) => reports.get(key) ?? know(await ask4(key));
export async function renew() {                                             // what the browser kept of the drone may be older than its file
  const key = eff("drone"), old = JSON.stringify(S.drone), r = S.drones.some((d) => d.key === key && !d.error) && await ask4(key).catch(() => null);
  if (r && key === eff("drone") && JSON.stringify(r) !== old) { flies(know(r)); page.compose(page.mine()); }
}

// Another drone flies. What was set by hand on the old one, and the sizes that were set around it, would not fit it and go back.
export async function fly(key) {
  const seq = ++D.seq; let r; try { r = await report(key); } catch (e) { page.note(`This drone cannot fly: ${e.message}`); return page.drawList(); }
  if (seq !== D.seq) return;                                                // another one was picked since
  const own = page.mine(), lost = key === eff("drone") ? [] : Object.keys(own).filter((n) => S.F.get(n).drone || S.F.get(n).grows);
  for (const n of lost) { delete own[n]; delete S.values[n]; }
  flies(r); if (key === S.F.get("drone").default) delete S.values.drone; else S.values.drone = key;
  Object.assign(D, { naming: false, guesses: false, seen: null });
  page.compose(own); page.draw();
  if (lost.length) page.note(`Set back, because it was made for the other drone: ${lost.map((n) => S.F.get(n).label.toLowerCase()).join(", ")}.`);
}

// ------------------------------------------------------------------ the sheet
const mine = () => S.order.filter((n) => S.F.get(n).drone && changed(n)), values = () => Object.fromEntries(mine().map((n) => [n, eff(n)])), hasFile = () => S.drones.some((d) => d.key === S.drone.key);
function sheet(box) {
  const g = T('<div class="group numbers"></div>');
  PARTS.forEach(([name, names], i) => { const d = i ? T(`<details class="more part"><summary>${name}<small></small></summary></details>`) : T(`<div class="part"><h4>${name}</h4></div>`); borrow(numbers(names), d, "quiet"); g.append(d); });
  box.append(T('<header class="dhead"></header>'), T('<dl class="dfacts"></dl>'), T('<div class="sure"></div>'), T('<div id="d-test"></div>'), T('<div id="d-notes"></div>'), g); told(); test();
}
// The numbers that were changed here count at once: the server works out what the drone can do with them
const recount = debounce(async (key, body) => {
  const out = await api("drone/check", body).catch(() => null); if (key !== D.wanted || !out?.ok) return;
  D.seen = { key, report: { ...out.report, name: S.drone.name } }; if (S.step === "drone") told();
}, 200);
function told() {
  if (N.mode) return; const box = $("simple"), at = (s) => box.querySelector(s); if (!at(".numbers")) return;
  const now = values(), any = Object.keys(now).length > 0, key = JSON.stringify([S.drone.key, now]); D.wanted = key; if (any && hasFile() && D.seen?.key !== key) recount(key, { from: S.drone.key, values: now });
  const r = any && D.seen?.key === key ? D.seen.report : S.drone, set = (s, html) => { const el = at(s); if (el._html !== html) el.innerHTML = el._html = html; };
  set(".dhead", head(r, { arm: eff("drone_arm"), prop: eff("prop_radius"), more: S.drone.own && hasFile() ? yours("drone") : "" })); set(".dfacts", facts(r)); set("#d-notes", odd(r));
  set(".sure", sure(r, { button: `<button type="button" class="link" data-guesses aria-pressed="${D.guesses}">${D.guesses ? "Show all numbers" : "Show the estimates"}</button>`, test: any ? null : tested() }));
  at(".numbers").toggleAttribute("data-guesses", D.guesses);
  const guesses = new Set(guessed(S.drone)), ideal = new Set(S.drone.values.filter((v) => v.ideal).map((v) => v.name));
  for (const part of box.querySelectorAll(".part")) {
    let n = 0; const rows = part.querySelectorAll(".fld"); for (const f of rows) { const x = f.dataset.name, guess = guesses.has(x) && origin(x)?.how === "estimated"; f.toggleAttribute("data-guess", guess); f.toggleAttribute("data-ideal", ideal.has(x)); n += guess; }
    part.toggleAttribute("data-none", !n); const small = part.querySelector("small"); if (small) small.textContent = `${rows.length} numbers${n ? `, ${n} estimated` : ""}`;
  }
}

// ------------------------------------------------------------------ the test: it hovers, two of them dock, and each estimate is flown larger and smaller
const tested = () => (D.job?.key === S.drone.key ? D.job.test : null) ?? S.drone.test;
const canTest = () => S.F.get("task").choices.includes("drone") && hasFile(), ICON = { yes: "m4 10.5 4 4 8-9", no: "m5 5 10 10m0-10L5 15", hint: "M10 4v7M10 15.5v.1" };
const line = (kind, text) => `<li data-r="${kind}"><svg viewBox="0 0 20 20" aria-hidden="true"><path d="${ICON[kind]}"/></svg><span>${esc(text)}</span></li>`;
function result(t) {
  const flown = t.flights.map((f) => line(f.passed === f.of ? "yes" : "no", `${f.what === "hover" ? "Hovers" : "Two of them dock and fly on"}, ${f.passed} of ${f.of} flights${f.error_cm != null ? `, ${+f.error_cm.toPrecision(2)} cm off` : ""}`));
  return `<h4>Tested in the air${t.version ? ` with version ${esc(t.version)}` : ""}</h4><ul class="results">${[...flown, ...(t.advice ?? []).map((x) => line("hint", x))].join("")}</ul>`;
}
function test() {
  const el = $("d-test"), j = D.job?.key === S.drone.key ? D.job : null; if (!el || N.mode) return;
  if (j?.status === "running") {
    if (!el.querySelector(".testing")) el.innerHTML = '<div class="testing"><p role="status"></p><div class="bar" role="progressbar" aria-label="Progress of the test"><i></i></div><button type="button" class="btn" data-stop>Stop the test</button></div>';
    const [k, of] = j.step ?? [0, 0]; el.querySelector("p").textContent = of ? `Flight ${k} of ${of}` : "Getting ready to test it"; el.querySelector("i").style.width = `${of ? (100 * k) / of : 0}%`; el.querySelector(".bar").setAttribute("aria-valuenow", of ? Math.round((100 * k) / of) : 0); return;
  }
  const t = tested(); S.decides = new Set((t?.estimates ?? []).filter((e) => e.matters).map((e) => e.name));
  el.innerHTML = t ? result(t) : j && j.status !== "cancelled" ? `<p class="dnote bad" role="alert"><i></i><span>The test stopped. ${esc((j.log_tail ?? []).at(-1) ?? "")}</span></p>` : ""; told();
}
export async function follow(job) {                                          // it goes on while the page does something else
  D.job = job; test(); if (S.step === "drone") page.drawFoot(); if (job.status !== "running") return page.refresh();
  await new Promise((r) => { setTimeout(r, 1000); }); const now = (await api("jobs").catch(() => ({ jobs: [] }))).jobs.find((x) => x.id === job.id); if (D.job?.id !== job.id) return;
  const next = { ...(now ?? job), key: job.key };
  if (next.status !== "running") {
    reports.delete(job.key); if (next.test && S.drone.key === job.key) S.drone.test = next.test; sound(next.test ? "done" : next.status === "cancelled" ? "off" : "fail", { kind: "events" });
    if (next.test && (S.step !== "drone" || S.drone.key !== job.key)) page.note(`${S.drones.find((d) => d.key === job.key)?.name ?? "The drone"} is tested. Its sheet says how it went.`);
  }
  return follow(next);
}

// ------------------------------------------------------------------ a drone of one's own: new, or this one with the numbers that were changed
async function save(force = false) {
  const say = (text, more = "") => { const p = $("d-err"); p.innerHTML = esc(text) + more; p.hidden = !text; if (text) sound("fail", { level: 0.7 }); }, wrong = N.mode && unready(); if (wrong) return say(wrong);
  if (!N.name.trim()) { say("Give it a name."); return $("d-name").focus(); }
  const body = N.mode ? ask() : { ...(hasFile() ? { from: S.drone.key } : {}), values: hasFile() ? values() : Object.fromEntries(S.drone.values.map((v) => [v.name, { value: eff(v.name), source: v.source }])) }; let out;
  try { out = await api("drone/save", { ...body, name: N.name.trim(), force }); } catch (e) { say(e.message, /^There is already/.test(e.message) ? ' <button type="button" class="link" data-force>Save over it</button>' : ""); return $("d-name")?.focus(); }
  sound("done"); know(out.report); S.drones = (await api("drones")).drones; const name = N.name.trim(); leave(); N.name = ""; for (const n of mine()) delete S.values[n];
  await fly(out.key); page.shown(); page.note(`${name} is saved under Your own, and flies.`);
}

export const step = {
  id: "drone", name: "Drone", title: "Pick a drone", says: "Every module of the structure carries one.", find: "Search: racer, 500 mm, 2 kg",
  now: () => S.drone.name,
  shown: () => N.mode ?? S.drone.key,
  list(q) {
    // "500 mm" and "2 kg" find what is about as large or as heavy
    const size = /(\d+(?:\.\d+)?)\s*(mm|cm|kg|g)\b/i.exec(q), near = (a, b) => a > b / 1.35 && a < 1.35 * b, rest = (size ? q.replace(size[0], "") : q).toLowerCase().split(/\s+/).filter(Boolean);
    const right = (d) => { if (!size) return true; const x = +size[1], u = size[2].toLowerCase(), m = u === "mm" ? x / 1000 : x / 100; return !d.error && (u === "kg" || u === "g" ? near(d.mass_kg, u === "kg" ? x : x / 1000) : near(2 * d.arm, m) || near(2 * d.reach_m, m)); };
    const found = S.drones.filter((d) => right(d) && rest.every((w) => `${d.name} ${d.about} ${d.group ?? ""}`.toLowerCase().includes(w))), most = Math.max(...S.drones.map((d) => d.reach_m ?? 0));
    const tile = (d) => (d.error ? `<button type="button" class="tile" data-k="${esc(d.key)}" title="${esc(d.error)}"><span>${esc(d.name)}</span><small>Its file has an error</small></button>`
      : `<button type="button" class="tile" data-k="${esc(d.key)}" title="${esc(d.about)}">${quad(d.arm, d.prop, { of: Math.sqrt(d.reach_m * most) })}<span>${esc(d.name)}</span><small title="Weight ready to fly, with its battery">${weight(d.mass_kg)}</small></button>`);
    const tiles = (l) => (l.length ? `<div class="tiles" style="--c:var(--sky)">${l.map(tile).join("")}</div>` : ""), group = (g) => found.filter((d) => !d.own && d.group === g);
    return ["Palm size", "Racers", "Workhorses", "Heavy lift"].filter((g) => group(g).length).map((g) => family(g, tiles(group(g)))).join("") + family("Your own", `${tiles(found.filter((d) => d.own))}<div class="adds">${add("+parts", "Pick parts")}${add("+type", "Type the numbers")}${add("+file", "Open a drone file")}</div>`);
  },
  chosen: (k) => (N.mode ? k === `+${N.mode}` : k === S.drone.key),
  pick(k) {
    if (k === "+file") { sound("press"); page.drawList(); return $("drone-file").click(); }
    if (k[0] === "+") { sound("on"); D.naming = false; return begin(k.slice(1)); }
    const d = S.drones.find((x) => x.key === k); if (d.error) { sound("fail", { level: 0.7 }); page.note(`This drone cannot fly: ${d.error}`); return page.drawList(); }
    sound("snap"); if (N.mode) leave(); fly(k);
  },
  tune: (box) => (N.mode ? create(box) : sheet(box)),
  told,
  foot: () => (N.mode || D.naming ? `<span class="naming"><input class="field" id="d-name" maxlength="60" autocomplete="off" spellcheck="false" aria-label="Name of the drone" aria-describedby="d-err" placeholder="Give it a name" value="${esc(N.name)}"><button type="button" class="btn main" data-use>${N.mode ? "Use it" : "Save it"}</button><button type="button" class="btn quiet" data-leave>Cancel</button><p class="fld-err" id="d-err" role="alert" hidden></p></span>`
    : `${canTest() && D.job?.status !== "running" ? '<button type="button" class="btn quiet" data-test title="It hovers, two of them dock, and each estimate is flown larger and smaller. It takes about a minute">Test it</button>' : ""}<button type="button" class="btn quiet" data-save title="As a drone of your own, with the numbers you changed">Save</button>`),
  alone: () => N.mode || D.naming,                                          // the foot belongs to the name now
  async click(e) {
    const at = (s) => e.target.closest(s);
    if (at("[data-guesses].link")) { sound("tick"); D.guesses = !D.guesses; told(); for (const d of $("simple").querySelectorAll("details.part")) d.open = D.guesses && !d.hasAttribute("data-none"); return $("simple").querySelector(".link[data-guesses]").focus({ preventScroll: true }); }
    if (at("[data-save]")) { sound("on"); D.naming = true; N.name = S.drone.own ? S.drone.name : ""; page.drawFoot(); return $("d-name").focus(); }
    if (at("[data-use]")) return save(); if (at("[data-force]")) return save(true);
    if (at("[data-leave]")) { sound("off"); const was = N.mode; leave(); N.name = ""; D.naming = false; if (was) return page.draw(); page.drawFoot(); return $("foot").querySelector("[data-save]").focus(); }
    if (at("[data-test]")) { sound("launch"); $("simple").scrollTop = 0; try { follow({ ...(await api("drone/test", { name: S.drone.key })).job, key: S.drone.key }); if (mine().length) page.note("The test flies the numbers of the file, without what you changed for this run."); } catch (err) { page.note(err.message); } return; }
    if (at("[data-delete]")) {
      const { key, name } = S.drone; if (!await deleteOwn("drone", key, name)) return;
      sound("off"); reports.delete(key); S.drones = (await api("drones")).drones; await fly(S.F.get("drone").default); return page.note(`${name} is deleted. The run flies the ${S.drone.name} again.`);
    }
    if (at("[data-stop]")) { sound("press"); await api(`jobs/${D.job.id}/cancel`, {}).catch((err) => page.note(err.message)); }
  },
  typed(e) { if (e.target.id !== "d-name") return N.mode && typed(e); N.name = e.target.value; $("d-err").hidden = true; named(); },
  enter(e) { if (e.target.id === "d-name") save(); },
};
export async function opened(file) { sound("on"); D.naming = false; begin("file", { name: file.name.replace(/\.ya?ml$/i, ""), text: await file.text() }); }
