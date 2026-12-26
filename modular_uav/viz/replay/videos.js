// The Videos page: the explainers in their order, one at a time on the stage, with its chapters. videos.json says what there is and
// where it lies on YouTube; the texts for YouTube are made from the same file. Nothing is loaded from there before a click.
import { $, esc, initBar, initTheme, PLAY } from "./shared.js";
import { sound } from "./sound.js";

const PARTS = [[0, "Using the simulator"], [6, "How it works"]], V = { list: [], playlist: "", at: 0 };
const clock = (s) => `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`, nr = (i) => String(i + 1).padStart(2, "0");
const chapters = (v) => `<ol class="chapters">${v.chapters.map(([t, name]) => (v.youtube ? `<li><button type="button" data-from="${t}"><time>${clock(t)}</time>${esc(name)}</button></li>` : `<li><span><time>${clock(t)}</time>${esc(name)}</span></li>`)).join("")}</ol>`;
const works = (v) => (v.works ? `<p class="works">${v.works.length > 1 ? "Sources" : "Source"}: ${v.works.map(([name, id]) => `<a href="references.html#${id}">${esc(name)}</a>`).join(", ")}</p>` : "");

// On the left what the chosen video is about, with its chapters. The screen shows its drawing, until someone starts the video there.
function show() {
  const v = V.list[V.at];
  $("says").innerHTML = `<h2>${esc(v.name)}</h2><p class="sub">${esc(v.sub)}</p><p class="about">${esc(v.about)}</p>${works(v)}${chapters(v)}`;
  $("screen").toggleAttribute("data-from", !!v.youtube);
  $("screen").innerHTML = `<img src="videos/${nr(V.at)}.webp" alt="" width="1920" height="1080">
    <button type="button" class="btn main" data-from="0"${v.youtube ? "" : " disabled"}>${v.youtube ? `${PLAY}Watch` : "Soon on YouTube"} <small>${clock(v.seconds)}</small></button>`;
  fit();
}
// A low window has no room for the text about some videos. Then it goes, so that the page never scrolls.
function fit() {
  const about = $("says").querySelector(".about"); if (!about) return;
  about.hidden = false; about.hidden = innerWidth > 860 && document.documentElement.scrollHeight > innerHeight;
}
function play(from) {
  const v = V.list[V.at], src = `https://www.youtube-nocookie.com/embed/${v.youtube}?autoplay=1&rel=0&start=${from}`, there = $("screen").querySelector("iframe");
  if (there) { there.src = src; return; }
  $("screen").removeAttribute("data-from");
  $("screen").innerHTML = `<iframe src="${src}" title="${esc(`${v.name}: ${v.sub}`)}" allow="autoplay; fullscreen; picture-in-picture" allowfullscreen referrerpolicy="strict-origin-when-cross-origin"></iframe>`;
}
function choose() {                                         // the one the address names, else the first
  V.at = Math.max(V.list.findIndex((v) => v.file === location.hash.slice(1)), 0);
  for (const a of $("list").querySelectorAll("a")) a.hash.slice(1) === V.list[V.at].file ? a.setAttribute("aria-current", "true") : a.removeAttribute("aria-current");
  document.title = `${V.list[V.at].name}, video`; show();
}

initTheme(); initBar();
document.querySelector(".programme").addEventListener("click", (e) => { const b = e.target.closest("[data-from]"); if (b) { sound("press"); play(+b.dataset.from); } });
addEventListener("hashchange", choose);
new ResizeObserver(fit).observe($("screen"));               // its size follows the window, and not the text
try {
  const r = await fetch("videos.json"), all = await r.json(); V.list = all.videos; V.playlist = all.playlist;
  const minutes = Math.round(V.list.reduce((a, v) => a + v.seconds, 0) / 60);
  $("lead").innerHTML = `How to use the simulator, and the physics inside it: eleven short videos, ${minutes} minutes in all.${V.playlist ? ` <a href="https://www.youtube.com/playlist?list=${V.playlist}" target="_blank" rel="noopener">All on YouTube</a>` : ""}`;
  const link = (v, i) => `<a href="#${v.file}"><i>${nr(i)}</i><span>${esc(v.name)}</span><small>${clock(v.seconds)}</small></a>`;
  $("list").innerHTML = PARTS.map(([from, title], n) => `<div><h2>${title}</h2>${V.list.slice(from, PARTS[n + 1]?.[0]).map((v, i) => link(v, from + i)).join("")}</div>`).join("");
  choose(); $("videos").dataset.state = "ready";
} catch (e) { $("videos").dataset.state = "error"; $("says").innerHTML = `<p class="status">Could not read the videos (${esc(e.message)}).</p>`; throw e; }
