// The research story (viz/story.py): a chosen list of flights, each one long picture with its words in the empty part of it.
import { $, copy, esc, initBar, initTheme, inSight, inTime, inUrl, load, openUrl, PLAY, plural, unit, visit, watchUrl } from "./shared.js";
import { flight, mount, redrawAll } from "./exposures.js";
import { sound } from "./sound.js";

initTheme();
initBar(redrawAll);
const T = (html) => { const t = document.createElement("template"); t.innerHTML = html.trim(); return t.content.firstElementChild; };
// "They [dock](5.4) in midair": the words in brackets open the flight at that moment
const told = (text, run, show = "") => noted(esc(text).replace(/\[([^\]^]+)\]\(([\d.]+)\)/g, (_, words, t) => {
  const to = run && openUrl(run, `&t=${Math.max(t - 0.6, 0).toFixed(1)}${show}`); return run ? `<a class="moment" data-t="${t}"${to ? ` href="${to}"` : ""}>${words}</a>` : words;
}));
const opens = (run, more) => visit(openUrl(run, more)), button = (run, show) => `<a class="btn main" href="${openUrl(run, show)}">${PLAY}Watch</a>`;
// "[^2]": a footnote, listed at the end of the page. The way back leads to where it was first used
const met = new Set();
const noted = (html) => html.replace(/\[\^(\d+)\]/g, (_, n) => { const id = met.has(n) ? "" : ` id="from-${n}"`; met.add(n); return `<sup><a class="note"${id} href="#note-${n}" aria-label="Footnote ${n}">${n}</a></sup>`; });
const end = (run) => `<span class="end" data-r="${run.passed ? "pass" : "fail"}">${esc(run.end)}</span>`;
const links = (text) => esc(text).replace(/https:\/\/\S+/g, (url) => `<a href="${url}" target="_blank" rel="noopener">${url.replace("https://", "")}</a>`);

function plate(f, run, opening, part = false) {              // part: one of several flights that are told together
  if (!run) {
    return T(`<article class="missing"><h3>${esc(f.title)}</h3><p>${told(f.text)}</p>
      <p>The recording of this flight is not here. To fly it again, run this in the simulator's folder:</p><p><code>${esc(f.command)}</code></p>
      <button type="button" class="btn">Copy command</button></article>`);
  }
  const h = opening ? "h1" : part ? "h4" : "h3", result = opening ? "" : end(run);
  return T(`<article class="plate ${opening ? "opening" : part ? "part" : ""}">
    <div class="exposure" role="img" aria-label="${esc(`${run.what}: ${run.did}. ${run.end}.`)}"></div>
    <div class="words"><${h}>${esc(f.title).replace(/\. (?=\S)/, ".<br>")}</${h}><p>${told(f.text, run, f.show)}</p>
      <div class="acts">${button(run, f.show)}${result}</div></div>${opening ? `<p class="reads">Every picture is one recorded flight, from take-off on the left to landing on the right.</p>` : ""}</article>`);
}

// Two flights that answer the same question, next to each other: they open next to each other as well
const second = (runs) => `&r=${inUrl(runs[1].id)}`;
function beside(f, runs) {
  const both = second(runs) + f.show;
  return T(`<article class="beside"><div class="words set"><h3>${esc(f.title)}</h3><p>${told(f.text, runs[0], both)}</p>
      <div class="acts"><a class="btn main" href="${watchUrl(runs[0].id, both)}">${PLAY}Watch both</a></div></div>
    ${runs.map((run, i) => `<figure><figcaption><b>${esc(f.flights[i].title)}</b>${end(run)}</figcaption><div class="exposure" role="img" aria-label="${esc(`${f.flights[i].title}: ${run.what}. ${run.end}.`)}"></div></figure>`).join("")}</article>`);
}
async function fillBeside(article, f, runs) {
  const low = [], pictures = await Promise.all(runs.map(async (run, i) => mount(article.querySelectorAll(".exposure")[i], await flight(run.id), { fill: 0.5, base: 0.12, gap: 0.8, drawn: (p) => { low[i] = p.el.clientHeight - inked(p)[1]; trim(article, 0, Math.min(...low.filter((x) => x != null))); } })));
  pictures.forEach((p, i) => p.follow((t) => opens(runs[i], `&t=${t.toFixed(1)}${f.show}`)));                // a picture opens its own flight, the button both
  light(article, pictures);
}

// The largest empty place of a picture that holds the words, near its left third: on a grid of 14 px, grown until it touches
// something. Where nothing is empty, they may cover what is faint: the shadows between two pictures of a flight, or what the lost ones of many
// flights scatter in colour. Only when that is not enough do they go under the picture.
const GRID = 14, FAINT = 100, MARGIN = () => 36 * unit();
function place(picture, words) {
  words.classList.add("set");
  if (innerWidth <= 860) { words.classList.remove("over"); words.style.cssText = ""; return trim(picture.el.parentElement, 0, 0); }         // below each other (lists.css), whatever a wider window had set
  const nx = Math.floor(picture.el.clientWidth / GRID), ny = Math.floor(picture.el.clientHeight / GRID);
  const small = Object.assign(document.createElement("canvas"), { width: nx, height: ny }).getContext("2d", { willReadFrequently: true });
  small.imageSmoothingQuality = "high"; small.drawImage(picture.all, 0, 0, nx, ny);              // else a thin line can fall between two samples
  const px = small.getImageData(0, 0, nx, ny).data, row = nx + 1, below = picture.el.closest(".opening") ? 5 : 0;
  Object.assign(words.style, { position: "absolute", width: "" });
  let best = null;
  for (const least of [3, FAINT]) {
    const sum = new Int32Array(row * (ny + 1));                                                  // sums of what is taken
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) sum[(j + 1) * row + i + 1] = (px[4 * (j * nx + i) + 3] > least) + sum[j * row + i + 1] + sum[(j + 1) * row + i] - sum[j * row + i];
    const taken = (x0, y0, x1, y1) => {
      const a = Math.max(x0, 0), b = Math.max(y0, 0), c = Math.min(x1, nx), d = Math.min(y1, ny);
      return sum[d * row + c] - sum[b * row + c] - sum[d * row + a] + sum[b * row + a];
    };
    for (const [size, air] of [[1, 1], [0.9, 1], [0.8, 1], [1, 0], [0.9, 0], [0.8, 0], [0.7, 0]]) {      // smaller words before words that touch the picture
      words.style.setProperty("--size", size);
      const w = Math.ceil(words.offsetWidth / GRID), h = Math.ceil(words.offsetHeight / GRID);
      for (let j = below; j + h <= ny; j++) for (let i = Math.ceil(MARGIN() / GRID); i + w <= nx - 1; i++) {
        let free = -1;
        while (free < 6 && !taken(i - free - 1, j - free - 1, i + w + free + 1, j + h + free + 1)) free++;
        if (free < air) continue;
        const score = 3 * Math.min(free, 4) - 0.16 * Math.abs(i - 0.3 * nx) - 0.12 * Math.abs(j + h / 2 - 0.6 * ny);
        if (!best || score > best.score) best = { i, j, score };
      }
      if (best) break;
    }
    words.classList.toggle("over", !!best && least === FAINT);
    if (best) break;
  }
  if (!best) words.style.setProperty("--size", 1);
  const [first, last] = inked(picture), h = picture.el.clientHeight;
  Object.assign(words.style, best ? { padding: "", margin: "", left: `${best.i * GRID}px`, top: `${best.j * GRID}px` }
    : { position: "static", width: "auto", padding: `0 ${MARGIN()}px`, margin: `${Math.round(last - h + 2 * MARGIN())}px 0 0`, left: "", top: "" });
  const a = best ? best.j * GRID : Infinity, b = best ? a + words.offsetHeight : h;
  trim(picture.el.parentElement, Math.min(first, a), best ? h - Math.max(last, b) : 0);
}
// How far apart two things on the page look is decided by what is drawn, not by the empty edge of a picture: the space above and
// below it is taken back, and the distances in lists.css hold from ink to ink
function inked(picture) {
  const n = 160, c = Object.assign(document.createElement("canvas"), { width: n, height: n }).getContext("2d", { willReadFrequently: true }); c.drawImage(picture.all, 0, 0, n, n);
  const px = c.getImageData(0, 0, n, n).data, h = picture.el.clientHeight; let a = n, b = 0;
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) if (px[4 * (y * n + x) + 3] > 10) { a = Math.min(a, y); b = y + 1; }
  return b ? [(a * h) / n, (b * h) / n] : [0, h];
}
function trim(article, above, below) { article.style.setProperty("--above", `${Math.max(above, 0)}px`); article.style.setProperty("--below", `${Math.max(below, 0)}px`); }

// Tall stacks get a taller picture with free ground for the words, and a group of structures one that comes closer
function shape(run, opening, part) {
  if (opening) return { options: { fill: 0.84, base: 0.09, gap: 0.74, span: 0.88 } };
  if (run.group === "world") return { h: 480, options: { fill: 0.5, base: 0.1, gap: 0.8 } };
  if (run.many) return { h: 520, options: { fill: 0.9, base: 0.05 } };
  const tall = run.n > 9 && /^(tetra|dodeca|showcase\/tetra)/.test(run.layout);
  if (part) return tall ? { h: 480, options: { fill: 0.68, base: 0.25 } } : { h: 330, options: { fill: 0.86, base: 0.08 } };
  return tall ? { h: 560, options: { fill: 0.72, base: 0.24 } } : { h: 430, options: { fill: 0.86, base: 0.08 } };
}
function light(article, pictures) {                          // the moment a word points at lights up in the picture
  for (const a of article.querySelectorAll(".moment")) {
    for (const on of ["pointerenter", "focus"]) a.addEventListener(on, () => { for (const p of pictures) if (+a.dataset.t <= p.f.T) p.at(+a.dataset.t, true); });
    for (const off of ["pointerleave", "blur"]) a.addEventListener(off, () => { for (const p of pictures) p.at(null); });
  }
}
async function fill(article, run, opening, show, part) {
  const el = article.querySelector(".exposure"), words = article.querySelector(".words"), { h, options } = shape(run, opening, part);
  if (h) article.style.setProperty("--h", `${h / 16}rem`);
  const [f] = await Promise.all([flight(run.id), document.fonts.ready]), circle = run.group !== "world" && f.phases.find((p) => p.phase === "CIRCLE"), laps = +/(\d+) lap/.exec(run.did)?.[1] || 1;
  if (circle) { options.lap = [circle.t0, circle.t0 + (circle.t1 - circle.t0) / laps]; options.fill = 0.9; article.style.setProperty("--h", "34rem"); }                                // one lap, where it was flown
  const picture = mount(el, f, { ...options, drawn: (p) => place(p, words) });
  picture.follow((t) => opens(run, `&t=${t.toFixed(1)}${show}`));
  light(article, [picture]);
}

const main = $("story");
try {
  const { runs, story } = await load("gallery.json"), by = Object.fromEntries(runs.map((r) => [r.id, r])), jobs = [], found = (f) => by[f.run];
  const add = (parent, f, opening = false, part = false) => {
    if (f.flights) {
      const all = f.flights.map(found);
      if (f.beside && all.every(Boolean)) { const article = beside(f, all); parent.append(article); return jobs.push([article, () => fillBeside(article, f, all)]); }
      parent.append(T(`<div class="together"><h3>${esc(f.title)}</h3><p>${told(f.text)}</p></div>`));
      for (const one of f.flights) add(parent, one, false, true);
      return;
    }
    const run = found(f), article = plate(f, run, opening, part);
    parent.append(article);
    if (run) jobs.push([article, () => fill(article, run, opening, f.show, part)]);
    article.querySelector("button")?.addEventListener("click", (e) => copy(f.command, e.currentTarget));
  };
  main.replaceChildren();
  add(main, story.opening, true);
  for (const c of story.chapters) {
    const s = T(`<section><div class="chapter"><h2>${esc(c.title)}</h2><p>${noted(esc(c.about))}</p></div></section>`);
    for (const f of c.flights) add(s, f);
    main.append(s);
  }
  main.append(T(`<section class="own"><h2>Now fly your own</h2><p>Pick a drone and a structure, give them a mission and watch it happen. It lands in the Gallery${runs.length ? `, next to the ${plural(runs.length, "flight")} already there` : ""}.</p>
    <a class="btn main" href="simulate.html">Open Fly</a></section>`));
  main.append(T(`<footer class="notes"><h2>Sources</h2><ol>${story.notes.map((n, i) => `<li id="note-${i + 1}">${links(n)} <a href="#from-${i + 1}" aria-label="Back to the text">↩</a></li>`).join("")}</ol><p>The <a href="references.html">References</a> page has every work that this project cites.</p></footer>`));
  const draw = (article) => article.job().catch((err) => {       // without its picture, such as in a browser that has no WebGL, the words stand alone
    const words = article.querySelector(".words"); words.classList.add("set"); console.error(err);
    if (article.matches(".plate")) { article.querySelector(".exposure").hidden = true; words.style.cssText = `position: static; width: auto; padding: ${article.matches(".opening") ? 6 : 0}rem 2.25rem 0`; }
  });
  for (const [article, job] of jobs) article.job = job;
  const first = inSight(jobs.map(([article]) => article)); await inTime(first.map(draw));
  main.dataset.state = "ready";
  const near = new IntersectionObserver((seen) => { for (const e of seen) if (e.isIntersecting) { near.unobserve(e.target); draw(e.target); } }, { rootMargin: "700px" });
  for (const [article] of jobs) if (!first.includes(article)) near.observe(article);
  main.addEventListener("click", (e) => { if (e.target.closest(".btn")) sound("press"); });
} catch (e) {
  main.innerHTML = `<p class="status">Could not read the flights: ${esc(e.message)}. Is the server still running?</p>`;
  main.dataset.state = "error";
}
