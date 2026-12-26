// What every page shares: the bar, the theme, words and numbers, how a run ended, and the sheet that repeats and shares a run
// (the command, the settings and whether a saved result still holds, GET api/run-scenario).
import "./dropdown.js";
import { home, setVolume, sound, soundLevel, toggleSound } from "./sound.js";
export const $ = (id) => document.getElementById(id);
export const ONLINE = "online" in document.documentElement.dataset;          // on the website, where files answer instead of a server (viz/online.py)
export const params = new URLSearchParams(location.search);
export const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
export const unit = () => parseFloat(getComputedStyle(document.documentElement).fontSize) / 16;       // how far the interface is scaled (theme.css)
export const cap = (s) => s.toLowerCase().replace(/^./, (c) => c.toUpperCase());
export const plural = (n, one, many = `${one}s`) => `${n} ${n === 1 ? one : many}`;
export const simName = (s) => ({ mujoco: "MuJoCo", pybullet: "PyBullet", isaac: "Isaac Sim" })[s] ?? s;
export const PHYSICS = { full: "real physics", ideal: "ideal physics" };
export const phaseName = (p) => ({ APPROACH: "Rise and dock", DONE: "Landed", FINAL: "Hover", HOME: "Fly home", READY: "Its turn is next", WAIT: "Wait for all" })[p] ?? cap(p);

// ------------------------------------------------------------------ theme: ?theme=, else the last choice, else light (an exported video: dark)
export function initTheme(video = false) {
  let t = params.get("theme");
  if (!t && !video) { try { t = localStorage.getItem("replay-theme"); } catch { /* storage off */ } }
  if (!t) t = video ? "dark" : "light";
  document.documentElement.dataset.theme = t;
}
export function toggleTheme() {
  const next = document.documentElement.dataset.theme === "light" ? "dark" : "light";
  document.documentElement.dataset.theme = next;
  try { localStorage.setItem("replay-theme", next); } catch { /* storage off */ }
  if (params.has("theme")) { params.set("theme", next); replaceUrl(); }
  sound("switch");
}
export function replaceUrl() {
  const q = params.toString().replaceAll("%2C", ",").replaceAll("%2F", "/");
  history.replaceState(null, "", `${location.pathname}${q ? `?${q}` : ""}${location.hash}`);
  if (home !== window) home.history.replaceState(home.history.state, "", address(location.href));
}
export const address = (url) => (home === window ? url : home.replayShell.address(url));          // of a page, for others: that of the window around it
// Another page, or a place in this one: the window around the pages shows it when it is whole (shell.html). A link does the same
export const visit = (url) => { const to = new URL(url, location.href).href; home === window ? location.assign(to) : home.replayShell.visit(to); };
document.addEventListener("click", (e) => {
  const a = e.target.closest?.("a[href]"); if (!a || home === window || e.defaultPrevented || a.target || a.hasAttribute("download") || a.origin !== location.origin || e.ctrlKey || e.metaKey || e.shiftKey || e.altKey) return;
  e.preventDefault(); if (a.closest(".top nav")) for (const x of a.parentNode.children) x === a ? x.setAttribute("aria-current", "page") : x.removeAttribute("aria-current");            // at once: the page follows
  visit(a.href);
});

// ------------------------------------------------------------------ the bar: <header class="top" data-page="story|videos|gallery|fly|settings|writing|references|watch">
const PAGES = [["story", "./", "The story"], ["videos", "videos.html", "Videos"], ["gallery", "gallery.html", "Gallery"], ["fly", "simulate.html", "Fly"], ["settings", "settings.html", "Settings", "Every field of a scenario"],
  ["writing", "writing.html", "Writing"], ["references", "references.html", "References"]];
export const PLAY = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M7 4.2v15.6L20 12z"/></svg>', PAUSE = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M6 4.5h4.4v15H6zM13.6 4.5H18v15h-4.4z"/></svg>';
// A short note beside whatever has data-note, while the pointer or the keyboard is on it
function initNotes() {
  const tip = Object.assign(document.createElement("div"), { className: "tip", role: "tooltip", id: "tip", hidden: true });
  document.body.append(tip);
  const show = (e) => {
    const el = e.target.closest?.("[data-note]"); tip.hidden = !el; if (!el) return;
    tip.textContent = el.dataset.note; el.setAttribute("aria-describedby", "tip");
    const r = el.getBoundingClientRect(), w = tip.offsetWidth, h = tip.offsetHeight;
    tip.style.left = `${Math.min(Math.max(r.left + r.width / 2 - w / 2, 8), innerWidth - w - 8)}px`; tip.style.top = `${r.bottom + h + 10 > innerHeight ? r.top - h - 6 : r.bottom + 6}px`;
  };
  for (const e of ["pointerover", "focusin"]) document.addEventListener(e, show);
  for (const e of ["scroll", "pointerdown"]) addEventListener(e, () => { tip.hidden = true; }, { capture: true, passive: true });
}
export function initBar(themed = () => {}) {
  initNotes();
  const top = document.querySelector(".top"), page = top.dataset.page;
  top.insertAdjacentHTML("afterbegin", `<nav aria-label="Pages">${PAGES.map(([k, href, name, title]) => `<a href="${href}"${k === page ? ' aria-current="page"' : ""}${title ? ` title="${title}"` : ""}>${name}</a>`).join("")}</nav>`);
  top.insertAdjacentHTML("beforeend", `<div class="tools"><div class="volume"><input type="range" id="volume" min="0" max="100" aria-label="Volume"><button type="button" class="btn quiet square" id="sound" aria-label="Sound" title="Sound on or off (M)">
      <svg class="ico" viewBox="0 0 24 24" aria-hidden="true"><path class="solid" d="M4 9h3.5L13 4.5v15L7.5 15H4z"/><path class="low" d="M16.5 8.5a5 5 0 0 1 0 7"/><path class="high" d="M19 6a8.5 8.5 0 0 1 0 12"/><path class="off" d="m16.5 9.5 5 5m0-5-5 5"/></svg></button></div>
    <button type="button" class="btn quiet square" id="theme" aria-label="Switch between light and dark" title="Light or dark">
      <svg class="ico" viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="8"/><path class="solid" d="M12 4a8 8 0 0 1 0 16z"/></svg></button></div>`);
  $("theme").addEventListener("click", () => { toggleTheme(); themed(); });
  const over = () => top.toggleAttribute("data-over", scrollY > 8); over(); addEventListener("scroll", over, { passive: true });     // it stays in sight (lists.css)
  const level = () => {                                    // the icon and the slider say how loud it is
    const v = soundLevel(), slider = $("volume"); $("sound").setAttribute("aria-pressed", String(v > 0)); $("sound").dataset.level = v > 0.45 ? "high" : v > 0 ? "low" : "off";
    slider.value = Math.round(100 * v); slider.style.setProperty("--v", `${slider.value}%`); dispatchEvent(new Event("soundchange"));
  }, mute = () => { toggleSound(); level(); };
  level();
  $("volume").addEventListener("input", (e) => { setVolume(e.target.value / 100); level(); });
  $("volume").addEventListener("change", () => sound("tick"));
  $("sound").addEventListener("click", mute);
  addEventListener("keydown", (e) => { if ((e.key === "m" || e.key === "M") && !e.ctrlKey && !e.metaKey && !e.altKey && !e.target.closest?.("input, textarea, select, [contenteditable]")) mute(); });
}
export const inUrl = (id) => encodeURIComponent(id).replaceAll("%2F", "/").replaceAll("%40", "@");                 // of a run, still readable
export const watchUrl = (id, more = "") => `index.html?r=${inUrl(id)}&play=1${more}`;
export const openUrl = (run, more = "") => (run.many ? watchUrl(run.id, more).replace("index.html", "many.html") : watchUrl(run.id, more));      // many: a recording of many flights

// ------------------------------------------------------------------ how a run ended
export const resultOf = (passed) => (passed === true ? "pass" : passed === false ? "fail" : "unknown");
const SIGN = {
  pass: '<circle cx="8" cy="8" r="8" fill="currentColor"/><path d="m4.4 8.2 2.5 2.5 4.8-5.2"/>',
  fail: '<rect width="16" height="16" fill="currentColor"/><path d="m4.6 4.6 6.8 6.8m0-6.8-6.8 6.8"/>',
  unknown: '<circle cx="8" cy="8" r="7" fill="none" stroke="currentColor" stroke-width="2" stroke-dasharray="3 2.5"/>',
};
export const markHtml = (r, word = { pass: "Passed", fail: "Failed", unknown: "Not checked" }[r]) =>
  `<span class="mark" data-r="${r}"><svg viewBox="0 0 16 16" aria-hidden="true">${SIGN[r]}</svg>${word}</span>`;

// ------------------------------------------------------------------ copy and save
export async function copy(text, button) {
  try { await navigator.clipboard.writeText(text); } catch {          // no clipboard permission: the old way
    const ta = Object.assign(document.createElement("textarea"), { value: text });
    (button.closest("dialog") ?? document.body).append(ta); ta.select(); document.execCommand("copy"); ta.remove();
  }
  said(button, "Copied");
}
const words = new WeakMap();
export function said(button, text) {                                     // the button answers, then shows its name again
  if (!words.has(button)) words.set(button, button.textContent);
  button.textContent = text;
  clearTimeout(button._said);
  button._said = setTimeout(() => { button.textContent = words.get(button); }, 1600);
}
export function save(blob, name) {
  const a = Object.assign(document.createElement("a"), { href: URL.createObjectURL(blob), download: name });
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ------------------------------------------------------------------ the API
// What a page starts from is written into it by the server (tasks/replay.py), so its first picture is the whole page. It counts once: whoever
// asks again wants to know what is new.
const given = (() => { try { return JSON.parse(document.getElementById("data")?.textContent || "{}"); } catch { return {}; } })();
const start = (route) => { const data = given[route]; delete given[route]; return data; };
export const load = async (route) => start(route) ?? (await fetch(route)).json();
export async function api(path, body) {
  const data = body === undefined && start(`api/${path}`); if (data) return data;
  const r = await fetch(`api/${path}`, body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  const out = await r.json().catch(() => ({ error: `HTTP ${r.status}` }));
  if (!r.ok) throw new Error(out.error || `HTTP ${r.status}`);
  return out;
}
// The pictures in sight belong to the first picture of a page. But nobody waits longer than `ms` for them
export const inSight = (els) => [...els].filter((el) => el.getBoundingClientRect().top < innerHeight);
export const inTime = (jobs, ms = 600) => Promise.race([Promise.allSettled(jobs), new Promise((r) => { setTimeout(r, ms); })]);
export async function get(url, kind = "json") { const r = await fetch(url); if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`); return r[kind](); }
export const runInfo = (id) => (ONLINE ? get(`g/${id}/info.json`) : api(`run-scenario?id=${encodeURIComponent(id)}`));
// The numbers of a recording on the website, which has them compressed. seen: told how many bytes have come, of how many
export async function unpacked(url, seen = () => {}) {
  const r = await fetch(`${url}.gz`); if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
  const total = +r.headers.get("Content-Length") || 0; let got = 0;
  const counted = new TransformStream({ transform(part, on) { got += part.length; seen(got, total); on.enqueue(part); } });
  return new Response(r.body.pipeThrough(counted).pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
}

// A question in the look of the page, or without `yes` a message. -> whether the answer was yes. Esc, a click beside it and the button in focus say no
export function ask(title, text, yes = "") {
  const d = document.createElement("dialog"); d.className = "ask"; d.setAttribute("aria-labelledby", "ask-title"); d.setAttribute("aria-describedby", "ask-text");
  d.innerHTML = `<h2 id="ask-title">${esc(title)}</h2><p id="ask-text">${esc(text)}</p>
    <div class="acts"><button type="button" class="btn" value="no" autofocus>${yes ? "Keep it" : "Close"}</button>${yes ? `<button type="button" class="btn danger" value="yes">${esc(yes)}</button>` : ""}</div>`;
  d.addEventListener("click", (e) => { const b = e.target.closest("button"); if (b || e.target === d) d.close(b?.value ?? "no"); });
  document.body.append(d); sound("open"); d.showModal();
  return new Promise((done) => { d.addEventListener("close", () => { d.remove(); if (d.returnValue !== "yes") sound("close"); done(d.returnValue === "yes"); }); });
}

// Ask, then move a run to the trash (POST api/runs/delete). -> true when it is gone
export async function deleteRun(id, label) {
  if (!await ask(`Delete “${label}”?`, "Its folder moves to .trash in the results folder. Move it back to restore the run.", "Delete it")) return false;
  try { await api("runs/delete", { id }); return true; } catch (e) { return ask("Not deleted", e.message); }
}

// The same for a drone or an experiment of one's own (POST api/own/delete)
export async function deleteOwn(kind, name, label) {
  if (!await ask(`Delete “${label}”?`, `Its file moves to my_${kind}s/.trash. Move it back to restore it.`, "Delete it")) return false;
  try { await api("own/delete", { kind, name }); return true; } catch (e) { return ask("Not deleted", e.message); }
}
export const yours = (kind) => `<p class="yours">Yours, in my_${kind}s/. <button type="button" class="link" data-delete>Delete it</button></p>`;

// ------------------------------------------------------------------ Reproduce and share
const date = (iso) => (iso ? new Intl.DateTimeFormat(undefined, { dateStyle: "medium" }).format(new Date(iso)) : "");
function holdsHtml(info) {
  const m = info.made, by = m ? `Flown ${m.finished ? `${date(m.finished)} ` : ""}with version ${esc(m.version)}${m.commit ? `, commit ${esc(m.commit)}` : ""}.` : "";
  if (info.state === "current") return `<div class="holds" data-state="current"><p><b>This result still holds.</b> The command below runs the same code with the same settings.</p><small>${by}</small></div>`;
  if (info.state === "unknown") return `<div class="holds" data-state="stale"><p><b>It is unknown whether this result still holds.</b> The run carries no record of the version that made it. Run it again to be sure.</p></div>`;
  const dirty = m?.commit?.endsWith("+"), shown = info.reasons.slice(0, 6), more = info.reasons.length - shown.length;
  return `<div class="holds" data-state="stale"><p><b>This result no longer holds.</b> Since it flew, this changed:</p>
    <ul>${shown.map((r) => `<li>${esc(r)}</li>`).join("")}${more > 0 ? `<li>${more} more</li>` : ""}</ul>
    <p>Running it again uses today's code and may end differently.${dirty ? " It flew with changes that were never committed, so the exact code is gone." : m?.commit ? ` To get the original back, run <code>git checkout ${esc(m.commit)}</code> first.` : ""}</p><small>${by}</small></div>`;
}

// extra: {link: () => url, picture: () => Promise<Blob>} adds the Share part (the viewer has a view to share)
export async function openRepeat(id, extra = {}, known = null) {
  let info = known;
  if (!info) { try { info = await runInfo(id); } catch (e) { return void ask("This run cannot be repeated", e.message); } }
  $("repeat")?.remove();
  const d = document.createElement("dialog"), checks = Object.entries(info.checks), ok = checks.filter(([, v]) => v).length;
  d.id = "repeat"; d.className = "repeat"; d.setAttribute("aria-labelledby", "repeat-title");
  const r = resultOf(info.passed);
  d.innerHTML = `<header><h2 id="repeat-title">${esc(info.label)}</h2><button type="button" class="btn quiet square" data-act="close" aria-label="Close" title="Close (Esc)">
      <svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="m5 5 10 10m0-10L5 15"/></svg></button></header>
    <section>${markHtml(r, r === "unknown" ? "Not checked: the run saved no summary" : `${r === "pass" ? "Passed" : "Failed"}, ${ok} of ${plural(checks.length, "check")} met`)}
      ${checks.length ? `<ul class="checks">${checks.map(([k, v]) => `<li>${markHtml(resultOf(v), `<span class="sr">${v ? "Met:" : "Not met:"}</span>`)}<span>${esc(k)}</span></li>`).join("")}</ul>` : ""}
      ${holdsHtml(info)}</section>
    <section><h3>Reproduce this run</h3>
      ${info.needs_file ? `<p>Save the settings next to <code>simulate.py</code>, then run:</p>` : `<p>In the simulator's folder:</p>`}
      <pre tabindex="0" aria-label="Command">${info.command.split(" ").map((w) => `<span class="word">${esc(w)}</span>`).join(" ")}</pre>
      <div class="acts"><button type="button" class="btn main" data-act="command" autofocus>Copy command</button>${info.needs_file ? '<button type="button" class="btn" data-act="save">Save settings</button>' : ""}
        <a class="btn" href="simulate.html?run=${encodeURIComponent(id)}">Fly it differently</a></div></section>
    <section><h3>Settings</h3><p>Everything that differs from the defaults.</p>
      <pre tabindex="0" aria-label="Settings file">${esc(info.yaml.trim())}</pre>
      <div class="acts"><button type="button" class="btn" data-act="settings">Copy settings</button>${info.needs_file ? "" : '<button type="button" class="btn" data-act="save">Save settings</button>'}</div></section>
    ${extra.link ? `<section><h3>Share this view</h3><p>The link opens this moment, camera and layers for anyone${ONLINE ? "" : " who can reach this server"}. The picture works everywhere.</p>
      <div class="acts"><button type="button" class="btn" data-act="link">Copy link</button><button type="button" class="btn" data-act="picture">Save picture</button></div></section>` : ""}
    ${info.deletable && extra.deleted ? '<section><button type="button" class="btn danger" data-act="delete">Delete run</button></section>' : ""}`;
  document.body.append(d);
  d.addEventListener("click", async (e) => {
    if (e.target === d) return d.close();                                // the backdrop
    const b = e.target.closest("[data-act]");
    switch (b?.dataset.act) {
      case "close": return d.close();
      case "command": return copy(info.command, b);
      case "settings": return copy(info.yaml, b);
      case "save": save(new Blob([info.yaml], { type: "text/yaml" }), info.file); return said(b, "Saved");
      case "link": return copy(extra.link(), b);
      case "picture": save(await extra.picture(), info.file.replace(/yaml$/, "png")); return said(b, "Saved");
      case "delete": if (await deleteRun(id, info.label)) { d.close(); extra.deleted(); }
    }
  });
  d.addEventListener("close", () => { sound("close"); d.remove(); });
  sound("open");
  d.showModal();
}
