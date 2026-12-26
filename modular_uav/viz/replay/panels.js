// What the steps of the Fly page draw their two panels with: lists to pick from on the left, and on the right the controls of what was
// picked. Every setting has one control, made for the last step (settings.js). The other steps borrow the ones they show and give them back.
import { S } from "./settings.js";
import { esc } from "./shared.js";

export const T = (html) => { const t = document.createElement("template"); t.innerHTML = html.trim(); return t.content.firstElementChild; };
export const PLUS = '<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="M10 4.5v11M4.5 10h11"/></svg>', NEXT = '<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="M4 10h11m-4.5-4.5L15 10l-4.5 4.5"/></svg>';
export const attr = (o) => Object.entries(o).filter(([, v]) => v != null).map(([k, v]) => ` ${k}="${esc(v)}"`).join("");
export const weight = (kg) => (kg < 0.9995 ? `${Math.round(1000 * kg)}\u00a0g` : `${+kg.toPrecision(kg < 10 ? 2 : 3)}\u00a0kg`);

// ---- the left panel. Everything that can be picked is a button with a key, data-k
export const pick = (k, name, { says = "", now = "", c = null } = {}) => `<button type="button" class="pickrow" data-k="${esc(k)}"${c ? ` style="--c:var(${c})"` : ""}>${c ? "<i></i>" : ""}<b>${esc(name)}</b>${now ? `<small>${esc(now)}</small>` : ""}${says ? `<span>${esc(says)}</span>` : ""}</button>`;
export const add = (k, name, c = "--ink") => `<button type="button" class="add" data-k="${esc(k)}" style="--c:var(${c})">${esc(name)}</button>`;
export const family = (name, body) => `<h3 class="family">${esc(name)}</h3>${body}`;
// Draw a list again. The buttons that are already there stay the same elements when nothing but the choice has changed, and the
// one with the focus keeps it when they have to be made anew.
export function fill(el, html, chosen) {
  if (el._html !== html) {
    const held = el.contains(document.activeElement) ? document.activeElement.dataset.k : null, top = el.scrollTop;
    el.innerHTML = el._html = html; el.scrollTop = top;
    if (held != null) el.querySelector(`[data-k="${CSS.escape(held)}"]`)?.focus({ preventScroll: true });
  }
  for (const b of el.querySelectorAll("[data-k]")) b.setAttribute("aria-pressed", String(!!chosen(b.dataset.k)));
}

// ---- the right panel
let out = [];
export function borrow(names, into, keep = "") {                             // keep: shown also while it has no effect, "why" with the reason, "quiet" without
  let n = 0;
  for (const name of names) {
    const r = S.rows.get(name); if (!r) continue;
    r.home ??= r.el.parentNode.insertBefore(document.createComment(name), r.el);
    if (keep) r.el.dataset.keep = keep; into.append(r.el); out.push(r); n++;
  }
  return n;
}
export function giveBack() { for (const r of out) { r.el.removeAttribute("data-keep"); r.home.after(r.el); } out = []; }
export function fold(names, title, keep) { const d = T(`<details class="more"><summary>${esc(title)}</summary></details>`); return borrow(names, d, keep) ? d : ""; }
export function group(names, { title = "", folds = [] } = {}) {             // folds: [[title, names]]
  const g = T(`<div class="group">${title ? `<h4>${esc(title)}</h4>` : ""}</div>`); borrow(names, g);
  g.append(...folds.map(([t, l]) => fold(l, t)).filter(Boolean));
  return g;
}
export const about = (name, says, { c = null, button = "" } = {}) => T(`<header class="about"${c ? ` style="--c:var(${c})"` : ""}>${c ? "<i></i>" : ""}<h3>${esc(name)}</h3>${button}<p>${esc(says)}</p></header>`);
