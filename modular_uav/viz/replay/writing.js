// The Writing page: what has been written about the project, each work with some of its pages beside its label, as on a wall. writing.json says
// what there is, newest first. A page is [picture, page number, width, height]; the documents and the pictures lie in writing/. A poster hangs
// whole, with parts of it beside it that are large enough to read.
import { $, esc, initBar, initTheme } from "./shared.js";

const NEW = 'target="_blank" rel="noopener"', open = (w, page) => `writing/${w.file}.pdf${page > 1 ? `#page=${page}` : ""}`;
const sheet = (w, [picture, page, width, height]) => `<a class="sheet" href="${open(w, page)}" ${NEW} title="Open at page ${page}"><img src="writing/${picture}" width="${width}" height="${height}" alt="${esc(`${w.kind}, page ${page}`)}" loading="lazy" decoding="async"></a>`;
const work = (w) => `<article class="work" id="${w.file}" data-kind="${esc(w.kind)}">
    <header><p>${esc(w.kind)}, ${esc(w.date)}</p><h2>${esc(w.title)}</h2><p>${esc(w.about)}</p><a class="btn" href="${open(w)}" ${NEW}>${esc(w.open)} <small>${esc(w.length)}</small></a></header>
    <div class="wall" style="--n: ${w.sheets.length / w.rows}">${w.sheets.map((s) => sheet(w, s)).join("")}${w.parts ? `<div class="parts">${w.parts.map((s) => sheet(w, s)).join("")}</div>` : ""}</div></article>`;

initTheme(); initBar();
try {
  const r = await fetch("writing.json");
  $("list").innerHTML = (await r.json()).map(work).join("");
  $("writing").dataset.state = "ready";
} catch (e) { $("writing").dataset.state = "error"; $("list").innerHTML = `<p class="status">Could not read the list (${esc(e.message)}).</p>`; throw e; }
