// The list of a <select> in the look of the pages (theme.css, .list). The element stays what it is: it has the value, the label, the focus and
// the events, and a page writes a plain <select>. Only the list that the browser would open is another one, and a finger still gets the
// browser's. A long list has a field to search in. On an <option>, data-says is a line under its name. Around a <select> that lies unseen over
// other words, data-list marks what the list belongs to.
import { sound } from "./sound.js";

const LONG = 14, GAP = 6, EDGE = 8, CHECK = '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="m3.2 8.4 3.2 3.2 6.6-7.2"/></svg>';
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const plain = (s) => s.toLowerCase().replaceAll("×", "x");
let now = null, finger = false;                               // the list that is open: {select, box, list, find, rows, at, word, press}

const row = (o) => `<div role="option" class="list-row" id="list-${o.index}" data-i="${o.index}" aria-selected="${o.selected}"${o.disabled ? ' aria-disabled="true"' : ""}${o.title ? ` title="${esc(o.title)}"` : ""}><span>${esc(o.label)}${o.dataset.says ? `<small>${esc(o.dataset.says)}</small>` : ""}</span>${CHECK}</div>`;
function rows(select) {
  const l = (some) => [...some].filter((x) => x.localName === "option" && !x.hidden).map(row).join("");
  return [...select.children].map((c) => (c.localName === "optgroup" ? `<div role="group" aria-label="${esc(c.label)}"><p class="list-group" aria-hidden="true">${esc(c.label)}</p>${l(c.children)}</div>` : l([c]))).join("");
}
function show(select, { keys = false, press = null } = {}) {
  hide(); if (select.disabled || !select.options.length) return;
  const long = select.options.length > LONG, name = select.labels?.[0]?.textContent.trim() || select.ariaLabel || "", box = document.createElement("div");
  box.className = "list"; box.popover = "manual"; if (keys) box.dataset.now = "";
  box.innerHTML = `${long ? `<input class="list-find" type="search" placeholder="Search" aria-label="Search" role="combobox" aria-expanded="true" aria-controls="list" autocomplete="off" spellcheck="false">` : ""}<div class="list-rows" role="listbox" id="list" tabindex="-1" aria-label="${esc(name)}">${rows(select)}</div>`;
  document.body.append(box); box.showPopover?.();
  now = { select, box, list: box.querySelector(".list-rows"), find: box.querySelector(".list-find"), at: -1, word: "", press, anchor: select.closest("[data-list]") ?? select };
  select.dataset.open = ""; now.anchor.dataset.open = ""; place(); sound("open", { level: 0.7 });
  (now.find ?? now.list).focus({ preventScroll: true }); void box.offsetWidth; box.dataset.in = "";
  move(Math.max(select.selectedIndex, 0), "center");
}
// Under the control, or above it when there is more room, as wide as it is or wider
function place() {
  const { box, anchor, list } = now, r = anchor.getBoundingClientRect(); now.top = r.top;
  const below = innerHeight - r.bottom - GAP - EDGE, above = r.top - GAP - EDGE;
  Object.assign(box.style, { minWidth: `${r.width}px`, maxWidth: `min(max(${r.width}px, 21rem), 100vw - 1rem)` }); list.style.maxHeight = ""; const extra = box.offsetHeight - list.offsetHeight, want = Math.min(list.scrollHeight, 0.52 * innerHeight, 26 * parseFloat(getComputedStyle(document.documentElement).fontSize)) + extra;
  const up = want > below && above > below, height = Math.min(want, up ? above : below); list.style.maxHeight = `${Math.max(height - extra, 60)}px`;
  const left = r.left + box.offsetWidth < innerWidth - EDGE ? r.left : Math.max(r.right - box.offsetWidth, EDGE);          // else the right edges meet
  Object.assign(box.style, { left: `${left}px`, top: `${up ? r.top - GAP - box.offsetHeight : r.bottom + GAP}px` }); box.style.setProperty("--from", `${Math.min(Math.max(r.left + r.width / 2 - left, 0), box.offsetWidth)}px ${up ? "100%" : "0"}`);
}
function hide(back = false) {
  if (!now) return; const { box, select, anchor } = now, el = live(select); now = null;
  delete select.dataset.open; delete anchor.dataset.open; delete box.dataset.in; if (back) el?.focus({ preventScroll: true });
  setTimeout(() => box.remove(), 100);
}
// A page may draw a control again while its list is open: then the one in its place counts
const live = (select) => (select.isConnected ? select : select.id ? document.getElementById(select.id) : null);
const seen = () => [...now.list.querySelectorAll(".list-row:not([hidden], [aria-disabled])")];
function move(i, block = "nearest") {                         // i: of the option; the row it goes to is the one that Enter takes
  const el = now.list.querySelector(`[data-i="${i}"]:not([hidden])`) ?? seen()[0]; now.list.querySelector("[data-at]")?.removeAttribute("data-at"); now.at = el ? +el.dataset.i : -1;
  const reads = now.find ?? now.list; if (!el) return reads.removeAttribute("aria-activedescendant");
  el.dataset.at = ""; reads.setAttribute("aria-activedescendant", el.id); if (block) el.scrollIntoView({ block });
}
function by(step) { const l = seen(), k = l.findIndex((x) => +x.dataset.i === now.at); if (l.length) move(+l[Math.min(Math.max(k + step, 0), l.length - 1)].dataset.i); }
function take(i) {
  const { select } = now, el = live(select), o = el?.options[i]; if (!o || o.disabled) return;
  hide(true); if (i === el.selectedIndex) return sound("close", { level: 0.6 });
  el.selectedIndex = i; sound("tick"); for (const kind of ["input", "change"]) el.dispatchEvent(new Event(kind, { bubbles: true }));
}
function search(q) {
  const words = plain(q).split(/\s+/).filter(Boolean);
  for (const x of now.list.querySelectorAll(".list-row")) x.hidden = !words.every((w) => plain(`${x.textContent} ${x.closest("[role=group]")?.ariaLabel ?? ""}`).includes(w));
  for (const g of now.list.querySelectorAll("[role=group]")) g.hidden = !g.querySelector(".list-row:not([hidden])");
  now.list.querySelector(".list-none")?.remove(); if (!seen().length) now.list.insertAdjacentHTML("beforeend", '<p class="list-none" role="status">Nothing matches.</p>');
  now.list.scrollTop = 0; move(words.length ? -1 : now.select.selectedIndex);
}

// ---- the events, once for all lists of a page
const of = (e) => { const s = e.target.closest?.("select"); return s && !s.multiple && s.size < 2 ? s : null; };
addEventListener("pointerdown", (e) => { finger = e.pointerType === "touch"; if (now && !now.box.contains(e.target) && !of(e)) hide(); }, true);
addEventListener("mousedown", (e) => {
  const s = of(e); if (!s || finger || e.button) return;
  e.preventDefault(); if (now?.select === s) return hide(true);                            // a second press closes it
  s.focus({ preventScroll: true }); show(s, { press: [e.clientX, e.clientY] });
}, true);
addEventListener("mouseup", (e) => {                          // pressed, drawn over the list and let go: it takes what is under it
  const r = e.target.closest?.(".list-row"), p = now?.press; if (now) now.press = null;
  if (r && p && Math.hypot(e.clientX - p[0], e.clientY - p[1]) > 8) take(+r.dataset.i);
}, true);
addEventListener("click", (e) => { const r = now && e.target.closest?.(".list-row"); if (r) take(+r.dataset.i); }, true);
addEventListener("mousemove", (e) => { const r = now && e.target.closest?.(".list-row:not([aria-disabled])"); if (r && +r.dataset.i !== now.at) move(+r.dataset.i, null); }, { passive: true });
addEventListener("input", (e) => { if (now && e.target === now.find) { e.stopPropagation(); search(e.target.value); } }, true);
addEventListener("keydown", (e) => {
  if (!now) { const s = of(e); if (s && (e.key === " " || e.key === "Enter" || e.key === "F4" || (e.altKey && /^Arrow(Up|Down)$/.test(e.key)))) { e.preventDefault(); e.stopPropagation(); show(s, { keys: true }); } return; }
  if (!now.box.contains(e.target)) return;
  now.box.dataset.now = "";                                                                     // by keys: a ring around the row, and nothing moves
  const act = { ArrowDown: () => by(1), ArrowUp: () => by(-1), PageDown: () => by(8), PageUp: () => by(-8), Home: () => by(-1e4), End: () => by(1e4), Enter: () => (now.at >= 0 ? take(now.at) : null), Escape: () => { hide(true); sound("close", { level: 0.6 }); }, Tab: () => hide(true) }[e.key];
  if (now.find && /^(Home|End)$/.test(e.key) && !e.ctrlKey) return e.stopPropagation();                                   // they belong to what was typed
  e.stopPropagation();
  if (act) { if (e.key !== "Tab") e.preventDefault(); return act(); }
  if (now.find || e.key.length > 1 || e.ctrlKey || e.metaKey) return;
  if (e.key === " " && !now.word) { e.preventDefault(); return take(now.at); }
  e.preventDefault(); clearTimeout(now.wait); now.word += plain(e.key); const l = seen(), all = [...now.word].every((c) => c === now.word[0]), w = all ? now.word[0] : now.word, k = l.findIndex((x) => +x.dataset.i === now.at);       // the same letter again: the next one with it
  const hit = [...l.slice(k + (all ? 1 : 0)), ...l].find((x) => plain(x.textContent).startsWith(w)); if (hit) move(+hit.dataset.i); const mine = now; now.wait = setTimeout(() => { mine.word = ""; }, 700);
}, true);
// When what it belongs to moves away under it, it closes. A scroll that is only coming to rest does not count
addEventListener("scroll", (e) => { if (!now || now.box.contains(e.target)) return; const el = now.anchor.isConnected ? now.anchor : live(now.select); if (!el || Math.abs(el.getBoundingClientRect().top - now.top) > 4) hide(); }, { capture: true, passive: true });
addEventListener("resize", () => hide());
addEventListener("blur", (e) => { if (e.target === window) hide(); });
