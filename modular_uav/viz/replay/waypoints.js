// The control of a path: its points one below the other, each with x, y and height, moved by its handle or by buttons, and ready
// ones to start from. The value is the numbers of all points in a row (config/fields.py, waypoints). In m; x and y count from where it docked.
import { eff, S, setValue } from "./settings.js";
import { sound } from "./sound.js";

const ICON = (d) => `<svg class="ico" viewBox="0 0 20 20" aria-hidden="true"><path d="${d}"/></svg>`, AXES = [["x", "x"], ["y", "y"], ["z", "height"]];
const split = (v) => Array.from({ length: Math.floor((v?.length ?? 0) / 3) }, (_, i) => v.slice(3 * i, 3 * i + 3)), tidy = (x) => +(+x).toFixed(3);
// Ready ones, as wide as the structure needs them to be
const READY = {
  square: ["A square", (a, z) => [[a, 0, z], [a, a, z], [0, a, z], [0, 0, z]]], climb: ["A climb", (a, z) => [[0, 0, z + 1], [a, 0, z + 1], [a, 0, z]]],
  back: ["There and back", (a, z) => [[2 * a, 0, z], [0, 0, z]]], eight: ["A figure of eight", (a, z) => [[a, a / 2, z], [2 * a, 0, z], [a, -a / 2, z], [0, 0, z], [-a, a / 2, z], [-2 * a, 0, z], [-a, -a / 2, z], [0, 0, z]]],
};
export const ready = (name) => READY[name][1](Math.max(1, Math.round(S.pv?.missions[0]?.wide_m ?? 1)), eff("meet_z")).flat().map(tidy);

export function pathControl(f, wrap, commit) {
  wrap.className = "ctl wide path";
  wrap.innerHTML = `<div class="chips" role="group" aria-label="Start from">${Object.entries(READY).map(([k, [name]]) => `<button type="button" class="chip" data-ready="${k}">${name}</button>`).join("")}</div><ol class="points"></ol><button type="button" class="add" data-point>Add a point</button>`;
  const list = wrap.querySelector(".points"), points = () => split(eff(f.name));
  const put = (p, i = null) => { setValue(f.name, p.flat().map(tidy)); if (i != null) list.children[Math.min(i, p.length - 1)]?.querySelector("input").focus({ preventScroll: true }); };
  const draw = (v) => {
    const p = split(v);
    if (list.children.length !== p.length) list.innerHTML = p.map((_, i) => `<li data-i="${i}"><button type="button" class="grip" tabindex="-1" aria-hidden="true" title="Drag it to another place"><i>${i + 1}</i></button>${
      AXES.map(([a, name], k) => `<label class="num" data-axis="${a}"><input class="field" type="text" inputmode="decimal" autocomplete="off" data-a="${k}" aria-label="Point ${i + 1}, ${name}, in metres"></label>`).join("")}
      <button type="button" class="info" data-move="-1" aria-label="Move point ${i + 1} up" title="Earlier"${i ? "" : " disabled"}>${ICON("m5.5 12 4.5-4.5 4.5 4.5")}</button><button type="button" class="info" data-move="1" aria-label="Move point ${i + 1} down" title="Later"${i < p.length - 1 ? "" : " disabled"}>${ICON("m5.5 8 4.5 4.5L14.5 8")}</button><button type="button" class="info" data-out aria-label="Remove point ${i + 1}" title="Remove"${p.length > 1 ? "" : " disabled"}>${ICON("m6 6 8 8m0-8-8 8")}</button></li>`).join("");
    list.querySelectorAll("input").forEach((x, n) => { if (document.activeElement !== x) x.value = p[Math.floor(n / 3)][n % 3]; });
  };
  let later = null;
  const read = () => {
    clearTimeout(later); const all = [...list.querySelectorAll("input")], wrong = all.find((x) => x.value.trim() === "" || !Number.isFinite(+x.value)), low = all.find((x) => x.dataset.a === "2" && +x.value <= 0);
    commit(wrong ? { err: `Point ${Math.floor(all.indexOf(wrong) / 3) + 1} needs a number in every field.` } : low ? { err: `Point ${Math.floor(all.indexOf(low) / 3) + 1} has to be above the ground.` } : { v: all.map((x) => tidy(x.value)) });
  };
  list.addEventListener("input", () => { clearTimeout(later); later = setTimeout(read, 450); });
  list.addEventListener("change", read);
  list.addEventListener("focusin", (e) => S.scene?.point(+e.target.closest("li").dataset.i)); list.addEventListener("focusout", () => S.scene?.point(null));
  list.addEventListener("click", (e) => {
    const b = e.target.closest("button:not(.grip)"), i = +e.target.closest("li")?.dataset.i, p = points(); if (!b) return;
    if (b.dataset.move) { const to = i + +b.dataset.move; p.splice(to, 0, p.splice(i, 1)[0]); sound("tick"); put(p); (list.children[to].querySelector(`[data-move="${b.dataset.move}"]:not(:disabled)`) ?? list.children[to].querySelector("input")).focus({ preventScroll: true }); }
    else { p.splice(i, 1); sound("off"); put(p, i); }
  });
  wrap.addEventListener("click", (e) => {
    const b = e.target.closest("[data-ready], [data-point]"); if (!b) return; sound("on");
    if (b.dataset.ready) return setValue(f.name, ready(b.dataset.ready));
    const p = points(), [x, y, z] = p.at(-1) ?? [0, 0, eff("meet_z")]; put([...p, [x + 1, y, z]], p.length);
  });
  // the handle: the row follows the pointer, and lands where it is let go
  list.addEventListener("pointerdown", (e) => {
    const grip = e.target.closest(".grip"), li = grip?.closest("li"); if (!li) return;
    e.preventDefault(); grip.setPointerCapture(e.pointerId); const rows = [...list.children], from = rows.indexOf(li), y0 = e.clientY, step = li.offsetHeight + 6; let to = from;
    li.dataset.held = "";
    const move = (m) => {
      const dy = m.clientY - y0; to = Math.min(Math.max(from + Math.round(dy / step), 0), rows.length - 1); li.style.translate = `0 ${dy}px`;
      rows.forEach((r, i) => { if (r !== li) r.style.translate = i > from && i <= to ? `0 ${-step}px` : i < from && i >= to ? `0 ${step}px` : ""; });
    }, end = () => {
      grip.removeEventListener("pointermove", move); delete li.dataset.held; for (const r of rows) r.style.translate = "";
      if (to !== from) { const p = points(); p.splice(to, 0, p.splice(from, 1)[0]); sound("snap"); put(p); }
    };
    grip.addEventListener("pointermove", move); grip.addEventListener("pointerup", end, { once: true }); grip.addEventListener("pointercancel", end, { once: true });
  });
  return { el: wrap, set: draw };
}
