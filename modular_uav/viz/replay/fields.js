// The Settings page: every setting with what it does, its default, where the value comes from and the equations it enters. It is the
// list of the form on the Fly page (GET api/fields, from config/fields.py), so nothing is written down twice.
import { lookUp } from "./lookup.js";
import { $, api, esc, get, initBar, initTheme, ONLINE, params, plural, replaceUrl } from "./shared.js";
import { helpHtml, linked, noteHtml, tex, UNIT } from "./settings.js";

const LEVELS = { all: "All", essential: "Essential", advanced: "Advanced", expert: "For experts" }, KIND = { int: ["whole number", "list of whole numbers"], float: ["number", "list of numbers"], str: ["text", "list of words"] };
const G = { level: params.get("show") in LEVELS ? params.get("show") : "all", settings: [], groups: [], enters: new Map() };
// *unverified*: an estimate that no measurement backs. [Kiran 2025](references.html#kiran2025): the server names the place of a cited work
const sourceHtml = (t) => esc(t).replace(/`([^`]+)`/g, "<code>$1</code>").replace(/\*([a-z]+)\*/g, "<em>$1</em>").replace(/\[([^\]]+)\]\((references\.html#\w+)\)/g, '<a href="$2">$1</a>');

function setting(f, hidden) {
  const words = f.kind === "bool" ? ["true", "false"] : f.choices, kind = KIND[f.type]?.[+(f.kind === "list")] ?? f.type, enters = G.enters.get(f.name) ?? [];
  return `<article class="setting" id="${f.name}">
    <header><h3>${esc(f.label)}</h3><a href="#${f.name}" title="The address of this setting"><code>${f.name}</code></a>${f.symbol ? ` <span class="symbol" data-tex="${esc(f.symbol)}"></span>` : ""}
      <p><span>default</span> <b>${esc(f.default_text) || "empty"}${f.unit ? ` ${esc(f.unit)}` : ""}</b></p>${f.auto ? `<p>ideal physics <b>${esc(f.auto.ideal)}</b>, real <b>${esc(f.auto.full)}</b></p>` : ""}${words.length ? "" : `<p>${kind}</p>`}</header>
    <div><p>${helpHtml(f)}</p>${words.length ? `<p class="choices">${words.map((w) => `<code>${esc(w)}</code>`).join("")}</p>` : ""}
      ${f.when_text ? `<p class="fine">Has an effect only with ${esc(f.when_text)}.</p>` : ""}${f.source ? `<p class="fine details"><b>Details.</b> ${sourceHtml(f.source)}</p>` : ""}
      ${enters.length ? `<p class="fine"><b>Enters.</b> ${enters.map((q) => `<a href="#${q.id}">${noteHtml(q.note.split(/[.:;(]/)[0].trim())}</a>`).join("; ")}.</p>` : ""}${hidden ? `<p class="fine">Not on the Fly page: ${esc(hidden)}.</p>` : ""}</div></article>`;
}
const equation = (q) => `<div class="equation" id="${q.id}"><div class="eq-tex" data-tex="${esc(q.tex)}"></div><p>${noteHtml(q.note)}</p><p class="fine choices">${q.fields.map((n) => `<a href="#${n}"><code>${n}</code></a>`).join("")}</p></div>`;

function draw({ fields, ui }) {
  for (const g of ui.groups) g.equations.forEach((q, i) => { q.id = `eq-${g.id}-${i}`; for (const n of q.fields) (G.enters.get(n) ?? G.enters.set(n, []).get(n)).push(q); });
  $("groups").innerHTML = ui.groups.map((g) => `<a href="#sec-${g.id}">${esc(g.title)}<small></small></a>`).join("");
  $("list").innerHTML = ui.groups.map((g) => {
    const of = (level) => fields.filter((f) => f.group === g.id && f.level === level).map((f) => setting(f, ui.hidden[f.name])).join(""), expert = of("expert");
    return `<section class="group" id="sec-${g.id}"><h2>${esc(g.title)}</h2><p class="about">${esc(g.about)} In the terminal: <code>--help ${g.id}</code></p>${of("essential")}${of("advanced")}
      ${expert ? `<h4 class="level">For experts</h4>${expert}` : ""}${g.equations.length ? `<details><summary>${plural(g.equations.length, "equation")} behind these settings</summary>${g.equations.map(equation).join("")}</details>` : ""}</section>`;
  }).join("");
  G.settings = fields.map((f) => ({ f, el: $(f.name), words: `${f.name} ${f.label} ${f.help} ${f.source}` }));
  G.groups = ui.groups.map((g, i) => ({ el: $(`sec-${g.id}`), link: $("groups").children[i], own: G.settings.filter((s) => s.f.group === g.id) }));
  for (const el of document.querySelectorAll("[data-tex]")) tex(el, el.dataset.tex);
}
// The numbers of another drone, and the sizes that follow from its size, take the place of the defaults, each with where it is from
const written = (v) => (Array.isArray(v) ? v.join(", ") : String(v)), DEFAULT = "crazyflie";
async function numbersOf(key) {
  const r = key === DEFAULT ? null : await (ONLINE ? get(`api/drone/${key}.json`) : api(`drone?name=${encodeURIComponent(key)}`));
  for (const { f, el } of G.settings) {
    if (!f.drone && !f.grows) continue;
    const v = r && (r.values.find((x) => x.name === f.name) ?? { value: r.around[f.name], source: "Derived. The default for the Crazyflie 2.x, which grows with the drone." }), [whose, value] = el.querySelectorAll("header p > span, header p > b"), details = el.querySelector(".details");
    whose.textContent = r ? r.name : "default"; value.textContent = `${r ? written(v.value) : f.default_text}${f.unit ? ` ${r ? UNIT[f.unit] ?? f.unit : f.unit}` : ""}`;
    if (details) details.innerHTML = `<b>Details.</b> ${r ? linked(v.source) : sourceHtml(f.source)}`;
  }
  key === DEFAULT ? params.delete("drone") : params.set("drone", key); replaceUrl();
}
// a level that is chosen filters what the search found, and the chips say how many each would show
function chips(found, shown, searching) {
  for (const g of G.groups) {
    const level = g.el.querySelector(".level"), equations = g.el.querySelector("details");
    if (level) level.hidden = !g.own.some((s) => shown.has(s) && s.f.level === "expert");
    if (equations) equations.hidden = searching || G.level !== "all";
  }
  $("levels").innerHTML = Object.entries(LEVELS).map(([k, name]) => `<button type="button" class="opt" data-level="${k}" aria-pressed="${G.level === k}">${name} ${k === "all" ? found.length : found.filter((s) => s.f.level === k).length}</button>`).join("");
  G.level === "all" ? params.delete("show") : params.set("show", G.level);
}

initTheme(); initBar();
try {
  const [fields, { drones }] = await Promise.all([api("fields"), api("drones")]);
  draw(fields); $("count").textContent = `, ${G.settings.length} in all`;
  $("numbers-of").innerHTML = drones.filter((d) => !d.error).map((d) => `<option value="${esc(d.key)}">${esc(d.name)}</option>`).join("");
  if (drones.some((d) => d.key === params.get("drone") && !d.error)) { $("numbers-of").value = params.get("drone"); await numbersOf(params.get("drone")).catch(() => {}); }
  $("numbers-of").addEventListener("change", (e) => numbersOf(e.target.value).catch((err) => { $("count").textContent = `. Could not read this drone: ${err.message}`; }));
  const show = lookUp({ items: G.settings, groups: G.groups, none: "No setting matches.", keep: (s) => G.level === "all" || s.f.level === G.level, reset: () => { G.level = "all"; }, after: chips });
  $("levels").addEventListener("click", (e) => { const b = e.target.closest("[data-level]"); if (b) { G.level = b.dataset.level; show(); } });
  $("reference").dataset.state = "ready";
} catch (e) { $("reference").dataset.state = "error"; $("list").innerHTML = `<p class="status">Could not read the settings (${esc(e.message)}). Check that the server is still running, then reload.</p>`; throw e; }
