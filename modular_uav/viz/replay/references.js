// The References page: every work the project cites, by topic, with a link to where it was published, and what the project takes from it
// (kind used, with the settings that do) or how it touches the project (kind related). The list is docs/references.md (GET api/references), so a new
// work is added there.
import { lookUp } from "./lookup.js";
import { $, api, esc, initBar, initTheme, params } from "./shared.js";

const SHOW = { all: "All", used: "Used here" }, KIND = { used: "Used here", related: "Related" }, G = { show: params.get("show") === "used" ? "used" : "all" };
const out = (address, text) => `<a href="${esc(address)}" target="_blank" rel="noopener">${text}</a>`;
const work = (w) => `<article class="work" id="${w.id}"><time datetime="${w.year}">${w.year}</time><div>
    <h3>${out(w.links[0][1], esc(w.title))}</h3><p>${esc(w.authors)}</p>
    <p class="fine">${[esc(w.venue), ...w.links.map(([name, address]) => out(address, esc(name)))].join(" · ")}</p>
    <p class="fine used"><b>${KIND[w.kind]}:</b> ${esc(w.note)}${w.settings.map((n) => ` <a href="settings.html#${n}"><code>${n}</code></a>`).join("")}</p></div></article>`;

initTheme(); initBar();
try {
  const { topics } = await api("references");
  $("groups").innerHTML = topics.map((t) => `<a href="#sec-${t.id}">${esc(t.title)}<small></small></a>`).join("");
  $("list").innerHTML = topics.map((t) => `<section class="group" id="sec-${t.id}"><h2>${esc(t.title)}</h2><p class="about">${esc(t.about)}</p>${t.works.map(work).join("")}</section>`).join("");
  const groups = topics.map((t, i) => ({ el: $(`sec-${t.id}`), link: $("groups").children[i], own: t.works.map((w) => ({ w, el: $(w.id), words: `${w.authors} ${w.year} ${w.title} ${w.venue} ${w.note} ${w.links.map(([name]) => name).join(" ")} ${w.settings.join(" ")}` })) }));
  const items = groups.flatMap((g) => g.own), show = lookUp({ items, groups, none: "No work matches.", keep: (s) => G.show === "all" || s.w.kind === G.show, reset: () => { G.show = "all"; },
    after: (found) => {
      $("levels").innerHTML = Object.entries(SHOW).map(([k, name]) => `<button type="button" class="opt" data-show="${k}" aria-pressed="${G.show === k}">${name} ${k === "all" ? found.length : found.filter((s) => s.w.kind === k).length}</button>`).join("");
      G.show === "all" ? params.delete("show") : params.set("show", G.show);
    } });
  $("levels").addEventListener("click", (e) => { const b = e.target.closest("[data-show]"); if (b) { G.show = b.dataset.show; show(); } });
  $("count").textContent = items.length;
  $("reference").dataset.state = "ready";
} catch (e) { $("reference").dataset.state = "error"; $("list").innerHTML = `<p class="status">Could not read the references (${esc(e.message)}). Check that the server is still running, then reload.</p>`; throw e; }
