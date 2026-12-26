// Every recorded flight, newest first: find one, watch it, compare two, repeat one, or delete one's own. Those that come with the simulator
// (viz/chosen.py) lie among them. Search and filter live in the URL.
import { $, deleteRun, esc, initBar, initTheme, inSight, inTime, inUrl, load, openRepeat, openUrl, params, PHYSICS, PLAY, plural, replaceUrl, resultOf, simName, visit } from "./shared.js";
import { flight, mount, redrawAll } from "./exposures.js";
import { sound } from "./sound.js";

initTheme();
initBar(redrawAll);
const KINDS = { all: "All", held: "Held", failed: "Failed", many: "Many flights" };
const G = { runs: [], picked: [], kind: params.get("show") in KINDS ? params.get("show") : "all" };
const plain = (s) => s.toLowerCase().replaceAll("×", "x").replace(/(\d)\s*x\s*(\d)/g, "$1x$2");             // "3 x 3", "3x3" and "3 × 3" are one
const byId = (id) => G.runs.find((r) => r.id === id);
const words = (r) => plain([r.what, r.did, r.end, ...r.notes, plural(r.n, "module"), simName(r.sim), PHYSICS[r.realism] ?? r.realism, r.layout, r.id,
  r.many ? `${r.flown} flights many seeds ghosts batch` : "", r.variant === "fail" ? "failure" : r.variant, r.group === "simulate" ? "fly page" : ""].join(" "));
const isKind = (r, kind) => kind === "all" || kind === (r.many ? "many" : { pass: "held", fail: "failed" }[resultOf(r.passed)]);
const when = (r, how) => new Date(r.mtime * 1000).toLocaleString(undefined, how);
const day = (r) => when(r, { weekday: "long", day: "numeric", month: "long" }), hour = (r) => when(r, { hour: "2-digit", minute: "2-digit" });
const compareUrl = (ids) => `index.html?${ids.map((id) => `r=${inUrl(id)}`).join("&")}&play=1`;
// With one run chosen to compare, any other one opens beside it
const second = (r) => G.picked.length === 1 && G.picked[0] !== r.id && !r.many;
const opens = (r, more = "") => (second(r) ? compareUrl([G.picked[0], r.id]) + more : openUrl(r, more));
function lead(li) {
  const r = li.run, go = li.querySelector(".go"), says = second(r) ? "Compare with" : "Watch";
  for (const a of li.querySelectorAll(".go, h3 a")) a.href = opens(r);
  go.title = says; go.setAttribute("aria-label", `${says} ${r.label}`); li.inert = G.picked.length === 1 && !!r.many;             // many flights at once have no place beside another run
}

const near = new IntersectionObserver((seen) => { for (const e of seen) if (e.isIntersecting) { near.unobserve(e.target); draw(e.target); } }, { rootMargin: "300px" });
async function draw(li) {
  const r = li.run, el = li.querySelector(".exposure");
  try {
    mount(el, await flight(r.id), { fill: 0.84, base: 0.1, gap: 0.9, line: 0.5 }).follow((t) => visit(opens(r, `&t=${t.toFixed(1)}`)));
  } catch { el.textContent = ""; }                          // a recording without poses still has its row
}
function row(r) {
  const li = document.createElement("article");
  li.className = "run"; li.run = r;
  const old = r.state === "stale" ? `<small class="old" title="${esc(`Changed since: ${r.stale_because.join("; ")}`)}">older code</small>` : "";
  li.innerHTML = `<a class="go" href="${openUrl(r)}" aria-label="Watch ${esc(r.label)}" title="Watch">${PLAY}</a>
    <div><h3><a href="${openUrl(r)}" tabindex="-1">${esc(r.what)}</a></h3><p>${plural(r.n, "module")} ${esc(r.did)}<br>${r.many ? "" : `${simName(r.sim)}, `}${PHYSICS[r.realism] ?? esc(r.realism)}${r.seed ? `, seed ${r.seed}` : ""}</p>${r.many ? `<span class="note flights">${r.flown} flights in one picture</span>` : ""}
      ${r.notes.slice(0, 3).map((n) => `<span class="note">${esc(n)}</span>`).join("")}</div>
    <div class="exposure" aria-hidden="true"></div>
    <div class="how"><span class="end" data-r="${r.many ? "" : resultOf(r.passed)}">${esc(r.end)}</span><small>${r.many ? "up to " : ""}${r.duration_s < 1 ? "under a second" : `${Math.round(r.duration_s)} s`}, flown at ${hour(r)}</small>${old}
      <div class="acts">${r.many ? "" : '<button type="button" class="btn quiet" data-act="pick" aria-pressed="false">Compare</button><button type="button" class="btn quiet" data-act="repeat">Repeat</button>'}${r.shipped ? "" : `<button type="button" class="btn quiet" data-act="delete" aria-label="Delete ${esc(r.label)}">Delete</button>`}</div></div>`;
  lead(li); near.observe(li);
  return li;
}

const rows = new Map();
function nothing() {
  const d = document.createElement("div");
  d.className = "none";
  d.innerHTML = G.runs.length ? '<p>No run matches.</p><button type="button" class="btn" data-act="clear">Show all runs</button>'
    : '<p>Nothing has flown here yet.</p><a class="btn main" href="simulate.html">Fly something</a>';
  return d;
}
function show() {
  const text = $("search").value.trim(), q = plain(text).split(/\s+/).filter(Boolean);
  const found = G.runs.filter((r) => isKind(r, G.kind) && q.every((w) => words(r).includes(w))), out = [];
  let last = "";
  for (const r of found) {
    if (day(r) !== last) { last = day(r); out.push(Object.assign(document.createElement("h2"), { className: "day", textContent: last })); }
    if (!rows.has(r.id)) rows.set(r.id, row(r));
    out.push(rows.get(r.id));
  }
  $("list").replaceChildren(...(found.length ? out : [nothing()]));
  $("kinds").innerHTML = Object.entries(KINDS).map(([k, name]) => [k, name, G.runs.filter((r) => isKind(r, k)).length]).filter(([k, , n]) => n || k === "all" || k === G.kind)
    .map(([k, name, n]) => `<button type="button" class="opt" data-kind="${k}" aria-pressed="${G.kind === k}">${name} ${n}</button>`).join("");
  q.length ? params.set("q", text) : params.delete("q");
  G.kind === "all" ? params.delete("show") : params.set("show", G.kind);
  replaceUrl();
}
function pick(r) {
  const i = G.picked.indexOf(r.id);
  i >= 0 ? G.picked.splice(i, 1) : G.picked.push(r.id);
  if (G.picked.length > 2) G.picked.shift();
  for (const [id, li] of rows) {
    const on = G.picked.includes(id);
    li.dataset.picked = on;
    li.querySelector('[data-act="pick"]')?.setAttribute("aria-pressed", on); lead(li);
  }
  $("tray").hidden = !G.picked.length;
  $("tray").innerHTML = G.picked.length === 2
    ? `<span>${G.picked.map((id) => esc(byId(id).what)).join(" and ")}</span><a class="btn" href="${compareUrl(G.picked)}">Compare them</a>`
    : '<span>Click the run to compare it with</span><button type="button" class="btn quiet" data-act="unpick">Cancel</button>';
}
function gone(r) {
  sound("close");
  G.runs = G.runs.filter((x) => x !== r);
  if (G.picked.includes(r.id)) pick(r);
  show();
}

document.addEventListener("click", async (e) => {
  const b = e.target.closest("[data-act], [data-kind]"), r = b?.closest(".run")?.run;
  if (!b || b.closest("dialog")) return;                                      // the Repeat sheet answers its own buttons
  if (b.dataset.kind) { G.kind = b.dataset.kind; sound("press"); return show(); }
  switch (b.dataset.act) {
    case "pick": sound(G.picked.includes(r.id) ? "off" : "on"); return pick(r);
    case "unpick": sound("off"); return pick(byId(G.picked[0]));
    case "clear": $("search").value = ""; G.kind = "all"; return show();
    case "repeat": return openRepeat(r.id, r.shipped ? {} : { deleted: () => gone(r) });
    case "delete": if (await deleteRun(r.id, r.label)) gone(r);
  }
});
$("search").addEventListener("input", show);
addEventListener("keydown", (e) => {
  if (e.key === "/" && !e.target.closest("input, textarea, dialog")) { e.preventDefault(); $("search").focus(); }
  if (e.key === "Escape" && e.target === $("search")) { $("search").value = ""; show(); }
});
try {
  Object.assign(G, await load("gallery.json")); G.runs.sort((a, b) => b.mtime - a.mtime);
  $("search").value = params.get("q") ?? "";
  show();
  const first = byId(params.get("pick"));              // "Compare" on the flight page: choose the second one here
  if (first) { pick(first); params.delete("pick"); replaceUrl(); }
  await inTime(inSight(document.querySelectorAll(".run")).map((li) => { near.unobserve(li); return draw(li); }));
  $("gallery").dataset.state = "ready";
} catch (err) {
  $("list").innerHTML = `<p class="status">Could not read the runs: ${esc(err.message)}. Is the server still running?</p>`;
  $("gallery").dataset.state = "error";
}
