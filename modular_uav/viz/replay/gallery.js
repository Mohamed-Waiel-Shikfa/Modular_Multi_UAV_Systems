// Replay gallery (task: replay with a replay_dir that holds many runs). Reads gallery.json (one entry per run; the
// server, viz/gallery.py, already says which card (layout), row (variant) and section (group) each run belongs to),
// draws one card per layout (grouped in showcase sections, gallery.json "showcase", set in viz/gallery.py) with a small result grid (rows: variants, columns: simulators), and opens the viewer on
// one run (index.html?r=<id>) or two side by side (?r=a&r=b).
const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const SIM = { pybullet: "PyBullet", mujoco: "MuJoCo" };
const SIM_ORDER = ["pybullet", "mujoco"];
const VARIANT = { base: "Hover", circle: "Circle", fail: "Failure" };
const VARIANT_ORDER = ["base", "circle", "fail"];
const CAGES = ["box", "tetra", "triangle", "hex", "dodeca", "tiling"];
const PRESET = { full: "Full physics", ideal: "Ideal" };
const LABELLED = [...CAGES, "showcase"];                     // groups whose result rows are named Hover / Circle / Failure
const YOURS = { key: "simulate", title: "Your runs", about: "Started from the Simulate page, newest first." };
const RECORDED = { key: "recorded", title: "Other recorded runs", short: "Other runs", about: "Every other run found under these folders: older studies, realism benches, estimate demos, retired scenarios." };
const G = { runs: [], showcase: [], pick: [], jobs: [], compare: false, more: false, recOpen: false, f: { q: params.get("q") ?? "", failed: params.get("failed") === "1" } };

// ------------------------------------------------------------------ theme (shared with the viewer)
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
}

// ------------------------------------------------------------------ formatting
const mb = (b) => (b >= 1e9 ? `${(b / 1e9).toFixed(1)} GB` : b >= 1e6 ? `${(b / 1e6).toFixed(b >= 1e8 ? 0 : 1)} MB` : `${Math.max(1, Math.round(b / 1e3))} kB`);
const secs = (s) => (s == null ? "–" : s >= 3600 ? `${Math.floor(s / 3600)} h ${Math.round((s % 3600) / 60)} min` : s >= 60 ? `${Math.floor(s / 60)} min ${Math.round(s % 60)} s` : `${s.toFixed(1)} s`);
const result = (r) => (r.passed === true ? "pass" : r.passed === false ? "fail" : "unknown");
const MARK = { pass: "●", fail: "✕", unknown: "○" };

function schematic(s) {
  // top view of the modules at the last frame (x right, y up): cage rods, a dot per module centre
  if (!s || !s.centres.length) return `<svg class="sketch" viewBox="0 0 64 48" aria-hidden="true"><path d="M20 24h24" class="none"/></svg>`;
  const xs = [], ys = [];
  for (const [x0, y0, x1, y1] of s.rods) xs.push(x0, x1), ys.push(y0, y1);
  for (const [x, y] of s.centres) xs.push(x - s.r, x + s.r), ys.push(y - s.r, y + s.r);
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const span = Math.max(x1 - x0, ((y1 - y0) * 64) / 48, 1e-3), k = 56 / span, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const X = (x) => (32 + (x - cx) * k).toFixed(1), Y = (y) => (24 - (y - cy) * k).toFixed(1);
  const rods = s.rods.map(([a, b, c, d]) => `M${X(a)} ${Y(b)}L${X(c)} ${Y(d)}`).join("");
  const dot = Math.max(1.4, Math.min(3, s.r * k * 0.6));
  return `<svg class="sketch" viewBox="0 0 64 48" aria-hidden="true"><path d="${rods}" class="rods"/>${s.centres.map(([x, y]) =>
    `<circle cx="${X(x)}" cy="${Y(y)}" r="${dot.toFixed(1)}" class="centre"/>`).join("")}</svg>`;
}

// ------------------------------------------------------------------ runs -> cards
// A cell is the best run of one (variant, simulator) of a layout: runs from a "runs/" folder first, then the newest.
const better = (a, b) => (!b || (a.id.includes("/runs/") - b.id.includes("/runs/") || a.mtime - b.mtime) > 0);


// One card per layout of the given runs (each showcase section has already kept one preset, see buildSections).
function buildCards(runs) {
  const byLayout = new Map();
  for (const r of runs) {
    if (!byLayout.has(r.layout)) byLayout.set(r.layout, []);
    byLayout.get(r.layout).push(r);
  }
  const cards = [];
  for (let [layout, rs] of byLayout) {
    const cells = new Map();                                    // "variant|sim" -> {run, extra}
    for (const r of rs) {
      const k = `${r.variant}|${r.sim}`, c = cells.get(k);
      if (!c) cells.set(k, { run: r, extra: 0 });
      else if (better(r, c.run)) cells.set(k, { run: r, extra: c.extra + 1 });
      else c.extra += 1;
    }
    const chosen = [...cells.values()].map((c) => c.run);
    const lead = chosen.find((r) => r.variant === "base" && r.schematic) ?? chosen.find((r) => r.schematic) ?? chosen[0];
    const sims = SIM_ORDER.filter((s) => chosen.some((r) => r.sim === s)).concat([...new Set(chosen.map((r) => r.sim))].filter((s) => !SIM_ORDER.includes(s)));
    const variants = VARIANT_ORDER.filter((v) => chosen.some((r) => r.variant === v));
    cards.push({
      layout, group: lead.group, title: lead.card, blurb: lead.blurb, n: Math.max(...chosen.map((r) => r.n ?? 0)), lead, cells, sims, variants,
      wall: chosen.reduce((a, r) => a + (r.wall_s || 0), 0), size: chosen.reduce((a, r) => a + (r.size_bytes || 0), 0),
      failed: chosen.some((r) => r.passed === false), realism: lead.realism, newest: Math.max(...chosen.map((r) => r.mtime || 0)),
    });
  }
  return cards;
}

// The page's sections: Your runs, then G.showcase in order (one card per entry that has runs), then every run no
// entry shows (a layout's other variants included) under Other recorded runs. Each section: {key, title, short, about, cards}.
function buildSections() {
  const live = G.runs.filter((r) => !r.retired), covered = new Set();
  const sections = [];                   // the story first (chapter 1 at the very top), then the user's own runs
  for (const sec of G.showcase) {
    const cards = [];
    for (const e of sec.entries) {
      const rs = live.filter((r) => r.group !== "simulate" && r.layout === e.layout && (!e.variants || e.variants.includes(r.variant))
        && (!sec.realism || r.realism === sec.realism));
      if (!rs.length) continue;
      rs.forEach((r) => covered.add(`${r.layout}|${r.variant}|${r.realism}`));
      const [c] = buildCards(rs);
      cards.push({ ...c, note: e.note ?? "", sub: e.sub ?? "", section: sec.title });
    }
    sections.push({ ...sec, cards });
  }
  sections.push({ ...YOURS, chapter: YOURS.title, chapter_about: YOURS.about, cards: buildCards(live.filter((r) => r.group === "simulate")).sort((a, b) => b.newest - a.newest) });
  const rest = buildCards(live.filter((r) => r.group !== "simulate" && !covered.has(`${r.layout}|${r.variant}|${r.realism}`)));
  rest.sort((a, b) => a.group.localeCompare(b.group) || a.n - b.n || a.title.localeCompare(b.title));
  sections.push({ ...RECORDED, cards: rest.map((c) => ({ ...c, note: "", sub: "", section: RECORDED.title })) });
  return sections;
}

const hay = (c) => [c.title, c.blurb, c.note, c.layout, c.group, c.sub, c.section, `${c.n} modules`].join(" ").toLowerCase();
function visible(cards) {
  const words = G.f.q.toLowerCase().split(/\s+/).filter(Boolean);
  return cards.filter((c) => (!G.f.failed || c.failed) && words.every((w) => hay(c).includes(w)));
}

function cell(c, v, sim) {
  const hit = c.cells.get(`${v}|${sim}`);
  if (!hit) return `<span class="cell none" aria-label="No run">–</span>`;
  const r = hit.run, res = result(r), picked = G.pick.includes(r.id);
  const label = `${c.title} · ${LABELLED.includes(c.group) ? VARIANT[v] + " · " : ""}${SIM[sim] ?? sim}`;
  const tip = [`${VARIANT[v] ?? v} on ${SIM[sim] ?? sim}: ${{ pass: "every check passed", fail: r.failed?.length ? `failed ${r.failed.join("; ")}` : "failed", unknown: "no summary.json next to this replay" }[res]}`,
    `Sim time ${secs(r.duration_s)} · compute ${secs(r.wall_s)}${r.realism ? ` · ${PRESET[r.realism] ?? r.realism}` : ""}`,
    hit.extra ? `${hit.extra} other recorded ${hit.extra === 1 ? "run" : "runs"} of this not shown` : "", G.compare ? "Click to pick for side by side" : "Shift-click to pick for side by side"].filter(Boolean).join("\n");
  return `<a class="cell" data-r="${res}" data-id="${esc(r.id)}" data-label="${esc(label)}" aria-pressed="${picked}" href="index.html?r=${encodeURIComponent(r.id)}"
    title="${esc(tip)}" aria-label="${esc(`${label}: ${res === "unknown" ? "result unknown" : res === "pass" ? "passed" : "failed"}`)}"><span class="mark" aria-hidden="true">${MARK[res]}</span><span class="t">${r.duration_s != null ? `${Math.round(r.duration_s)} s` : ""}</span></a>`;
}

function card(c) {
  const single = !LABELLED.includes(c.group);
  const rows = c.variants.map((v) => `<span class="rowl">${single ? "Run" : VARIANT[v]}</span>${c.sims.map((s) => cell(c, v, s)).join("")}`).join("");
  const sub = [c.n ? `${c.n} ${c.n === 1 ? "module" : "modules"}` : "", c.group === "simulate" && c.realism ? PRESET[c.realism] ?? c.realism : ""].filter(Boolean).join(" · ");
  return `<article class="card" data-failed="${c.failed}">
    ${schematic(c.lead.schematic)}
    <div class="head"><h3>${esc(c.title)}</h3><p class="sub">${esc(sub)}</p></div>
    <p class="blurb" title="${esc(c.blurb)}">${esc(c.blurb)}</p>
    ${c.note ? `<p class="why"><b>Why:</b> ${esc(c.note)}</p>` : ""}
    <div class="grid" style="--sims:${c.sims.length}" role="group" aria-label="Results of ${esc(c.title)}">
      <span></span>${c.sims.map((s) => `<span class="colh">${esc(SIM[s] ?? s)}</span>`).join("")}${rows}</div>
    <footer><span title="Wall-clock time to simulate these runs, set-up included">${c.wall ? `${secs(c.wall)} compute` : "compute not recorded"}</span><span title="Replay files on disk">${mb(c.size)}</span>${c.group === "simulate"
      ? `<button class="del" type="button" data-del="${esc(c.lead.id)}" data-title="${esc(c.title)}" title="Move this run to the trash">Delete</button>` : ""}</footer>
  </article>`;
}

// ------------------------------------------------------------------ runs launched from the Simulate page (/api/jobs)
const JOB_LABEL = { running: "Running", passed: "Passed", failed: "Failed", cancelled: "Cancelled", error: "Error" };
function renderJobs() {
  const recent = G.jobs.filter((j) => j.status === "running" || Date.now() / 1000 - (j.started + (j.wall_s ?? 0)) < 600);
  $("jobs").hidden = !recent.length;
  $("jobs").innerHTML = recent.map((j) => {
    const pct = j.progress != null ? Math.round(100 * j.progress) : null;
    const open = j.run_id ? `<a class="btn" href="index.html?r=${encodeURIComponent(j.run_id)}">Open replay</a>` : "";
    return `<div class="job" data-status="${esc(j.status)}"><span class="job-dot" aria-hidden="true"></span>
      <b>${esc(j.name)}</b><span class="job-state">${JOB_LABEL[j.status] ?? esc(j.status)}</span>
      <span class="job-bar" ${pct == null ? 'data-unknown="true"' : ""}><i style="width:${pct ?? 100}%"></i></span>
      <span class="job-time">${j.sim_t != null && j.planned_s ? `${j.sim_t.toFixed(1)} of ${j.planned_s.toFixed(0)} s simulated · ` : ""}${secs(j.wall_s)} compute</span>
      ${j.status === "running" ? `<a class="btn" href="simulate.html">Details</a>` : open}</div>`;
  }).join("");
}
async function pollJobs() {
  let jobs;
  try { const r = await fetch("api/jobs"); if (!r.ok) return; jobs = (await r.json()).jobs ?? []; } catch { return; }
  const wasRunning = new Set(G.jobs.filter((j) => j.status === "running").map((j) => j.id));
  const finished = jobs.some((j) => wasRunning.has(j.id) && j.status !== "running");
  G.jobs = jobs; renderJobs();
  if (finished) await loadRuns();                       // a new run landed: re-read the index
  setTimeout(pollJobs, jobs.some((j) => j.status === "running") ? 2000 : 15000);
}

// ------------------------------------------------------------------ page
const SIMULATE_SHOWN = 8;
function render() {
  const sections = buildSections().map((s) => ({ ...s, all: s.cards, cards: visible(s.cards) }));
  const layouts = (k) => new Set(sections.flatMap((s) => s[k].map((c) => c.layout))).size, total = layouts("all"), shownN = layouts("cards");
  $("count").textContent = shownN === total ? `${total} ${total === 1 ? "layout" : "layouts"}` : `${shownN} of ${total} layouts`;
  if (!G.runs.length) {
    $("list").innerHTML = `<div class="empty"><p>No replays under ${esc(G.roots.join(", "))}.</p>
      <p>Every dock and hover run records one into its output folder, for example<br><code>python simulate.py --scenario scenarios/tetra/4.yaml --output_folder ${esc(G.roots[0] ?? "results")}/tetra-4</code></p></div>`;
    $("index").innerHTML = ""; return;
  }
  if (!shownN) {
    $("list").innerHTML = `<div class="empty"><p>No layouts match${G.f.failed ? " (failed runs only)" : ""}.</p><button type="button" class="btn" id="reset">Show all layouts</button></div>`;
    $("index").innerHTML = "";
    $("reset").addEventListener("click", () => { G.f.q = ""; G.f.failed = false; $("q").value = ""; update(); });
    return;
  }
  const index = [];
  let chapter = null;                    // drawn above the first section of a chapter that has cards to show
  $("list").innerHTML = sections.map((s) => {
    let cs = s.cards;
    if (s.chapter || s.key === "recorded") chapter = s.chapter ? s : null;   // an empty chapter never labels the next one
    if (!cs.length) return "";
    const ch = chapter;
    chapter = null;
    const head = ch ? `<header class="chapter" id="c-${ch.key}"><h2>${esc(ch.chapter)}</h2>${ch.chapter_about ? `<p>${esc(ch.chapter_about)}</p>` : ""}</header>` : "";
    const fails = cs.filter((c) => c.failed).length, n = cs.length;
    if (s.key === "simulate" && !G.more && n > SIMULATE_SHOWN) cs = cs.slice(0, SIMULATE_SHOWN);
    index.push([s.key, s.short ?? s.title, n, ch ? ch.chapter.split(" ")[0] : ""]);
    let last = null;
    const grid = cs.map((c) => { const h = c.sub && c.sub !== last ? `<h3 class="subhead">${esc(c.sub)}</h3>` : ""; last = c.sub; return h + card(c); }).join("");
    const badge = fails ? `<em>${fails} failing</em>` : "";
    const body = `<div class="cards-grid">${grid}</div>${s.key === "simulate" && n > cs.length ? `<button type="button" class="btn more" id="more">Show all ${n} of your runs</button>` : ""}`;
    if (s.key === "recorded")          // collapsed: nothing is lost, nothing clutters (open while searching)
      return head + `<details class="section" id="s-recorded" ${G.recOpen || G.f.q ? "open" : ""}><summary><h2 id="h-recorded">${esc(s.title)}${badge}</h2></summary><p class="about">${esc(s.about)}</p>${body}</details>`;
    if (ch && ch.chapter === s.title)    // a one-section chapter (Your runs): the chapter heading is the title
      return head + `<section class="section" id="s-${s.key}" aria-label="${esc(s.title)}">${body}</section>`;
    return head + `<section class="section" id="s-${s.key}" aria-labelledby="h-${s.key}"><h2 id="h-${s.key}">${esc(s.title)}${badge}</h2>${s.about ? `<p class="about">${esc(s.about)}</p>` : ""}${body}</section>`;
  }).join("");
  $("index").innerHTML = index.map(([key, title, n, ch]) => `${ch ? `<span class="ix-ch" aria-hidden="true">${esc(ch)}</span>` : ""}<a href="#s-${key}">${esc(title)}<small>${n}</small></a>`).join("");
}


function updateTray() {
  const n = G.pick.length, label = (id) => document.querySelector(`.cell[data-id="${CSS.escape(id)}"]`)?.dataset.label ?? id;
  $("tray").hidden = n === 0;
  $("tray-text").textContent = n === 1 ? `${label(G.pick[0])}: pick one more` : n === 2 ? `${label(G.pick[0])}  and  ${label(G.pick[1])}` : "";
  const open = $("tray-open");
  open.setAttribute("aria-disabled", String(n !== 2));
  open.href = n === 2 ? `index.html?${G.pick.map((id) => `r=${encodeURIComponent(id)}`).join("&")}` : "#";
  for (const a of document.querySelectorAll(".cell[data-id]")) a.setAttribute("aria-pressed", String(G.pick.includes(a.dataset.id)));
}

function update() {
  const set = (k, v) => (v ? params.set(k, v) : params.delete(k));
  set("q", G.f.q); set("failed", G.f.failed ? "1" : "");
  history.replaceState(null, "", `${location.pathname}${params.toString() ? `?${params}` : ""}${location.hash}`);
  $("failed").setAttribute("aria-pressed", String(G.f.failed));
  $("compare").setAttribute("aria-pressed", String(G.compare));
  $("gallery").dataset.compare = String(G.compare);
  render(); updateTray();
}

function pickRun(id) {
  G.pick = G.pick.filter((x) => x !== id).concat(G.pick.includes(id) ? [] : [id]);
  if (G.pick.length > 2) G.pick.shift();
  updateTray();
}

function wire() {
  $("theme").addEventListener("click", toggleTheme);
  $("q").value = G.f.q;
  $("q").addEventListener("input", () => { G.f.q = $("q").value.trim(); update(); });
  $("failed").addEventListener("click", () => { G.f.failed = !G.f.failed; update(); });
  $("compare").addEventListener("click", () => { G.compare = !G.compare; update(); });
  $("list").addEventListener("click", (e) => {
    if (e.target.closest("#more")) { G.more = true; render(); updateTray(); return; }
    const del = e.target.closest("[data-del]");
    if (del) { deleteRun(del.dataset.del, del.dataset.title); return; }
    const a = e.target.closest(".cell[data-id]");
    if (a && (G.compare || e.shiftKey)) { e.preventDefault(); pickRun(a.dataset.id); }
  });
  $("list").addEventListener("toggle", (e) => { if (e.target.id === "s-recorded" && !G.f.q) G.recOpen = e.target.open; }, true);
  $("index").addEventListener("click", (e) => {
    if (e.target.closest('a[href="#s-recorded"]')) { G.recOpen = true; const d = $("s-recorded"); if (d) d.open = true; }
  });
  $("tray-clear").addEventListener("click", () => { G.pick = []; updateTray(); });
  $("tray-open").addEventListener("click", (e) => { if (G.pick.length !== 2) e.preventDefault(); });
  addEventListener("keydown", (e) => {
    if (e.key === "/" && document.activeElement !== $("q")) { e.preventDefault(); $("q").focus(); }
    if (e.key === "Escape" && document.activeElement === $("q")) { $("q").value = ""; G.f.q = ""; update(); $("q").blur(); }
  });
}

async function main() {
  initTheme();
  try { await loadRuns(false); } catch (err) {
    $("summary").textContent = `Could not read the runs (${err.message}).`;
    $("gallery").dataset.state = "error";
    throw err;
  }
  wire(); update();
  $("gallery").dataset.state = "ready";
  if (location.hash) document.getElementById(location.hash.slice(1))?.scrollIntoView();
  pollJobs();
}
// Delete = move the run folder to <its root>/.trash/ (POST api/runs/delete); the gallery never lists dot folders.
async function deleteRun(id, title) {
  if (!confirm(`Delete "${title}"?\n\nIts folder moves to .trash in the results folder and leaves the gallery. Move it back to restore it.`)) return;
  const r = await fetch("api/runs/delete", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ id }) });
  const out = await r.json().catch(() => ({}));
  if (!r.ok) { alert(`Not deleted: ${out.error ?? `HTTP ${r.status}`}`); return; }
  G.pick = G.pick.filter((x) => x !== id);
  await loadRuns(); updateTray();
}
async function loadRuns(draw = true) {
  const g = await (await fetch("gallery.json")).json();
  G.runs = g.runs; G.roots = g.roots; G.showcase = g.showcase ?? [];
  const layouts = new Set(G.runs.map((r) => r.layout)).size;
  const total = G.runs.reduce((a, r) => a + (r.size_bytes || 0), 0), wall = G.runs.reduce((a, r) => a + (r.wall_s || 0), 0);
  $("summary").title = G.roots.join(", ");
  $("summary").innerHTML = `<span>${G.runs.length} runs in ${layouts} ${layouts === 1 ? "layout" : "layouts"}, ${mb(total)}${wall ? `, ${secs(wall)} of compute` : ""}</span><span class="root">‎${esc(G.roots.join(", "))}</span>`;
  if (draw) update();
}
main();
