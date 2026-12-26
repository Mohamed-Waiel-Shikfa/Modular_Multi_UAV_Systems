// One measurement over time: a row of the timeline. Its value at the playhead (or under the pointer) stands in front, its
// curve is drawn on a canvas in the measurement's own colour. All rows share the time axis of the flight.
import { esc, unit as scaled } from "./shared.js";
import { clamp, css, fmt, huge, S } from "./state.js";
import { COLOUR, PANELS, panelSeries } from "./measures.js";

const LOG_FLOOR = 1e-3, LOG_DECADES = 4;      // a log track: values below the floor sit on it; decades shown below the top one
const DASH = { dashed: [5, 4], dotted: [1.5, 3.5], dashdot: [8, 3, 1.5, 3], long: [12, 4], limit: [2, 4] };
const BAND = { faint: 0.2, half: 0.3 };       // how dark a band is: from the smallest to the largest, and the middle half
const rank = (s) => (s.read ? 3 : BAND[s.style] || s.style === "thin" ? 1 : s.style === "limit" ? 0 : 2);         // in the legend: numbers first
const swatch = (s) => (BAND[s.style] || s.style === "thin" ? `<i style="opacity:${s.style === "half" ? 0.55 : 0.35}"></i>` : `<svg viewBox="0 0 16 4" aria-hidden="true"><path d="M0 2h16" stroke-dasharray="${DASH[s.style] ?? "none"}"/></svg>`);
const fade = (hex, a) => hex + Math.round(255 * a).toString(16).padStart(2, "0");             // the colours of theme.css are #rrggbb
const short = (x) => (x == null ? "" : Math.abs(x) >= 1e5 ? huge(x) : Math.abs(x) >= 1000 ? Math.round(x).toLocaleString("en") : String(+x.toPrecision(3)));

function range(lo, hi, zero) {
  if (!isFinite(lo) || !isFinite(hi)) return [0, 1];
  if (zero) lo = Math.min(lo, 0);
  if (hi - lo < 1e-9) hi = lo + (Math.abs(lo) || 1) * 0.1;
  const pad = 0.08 * (hi - lo);
  return [zero && lo >= 0 ? 0 : lo - pad, hi + pad];
}
function logRange(lo, hi) {                    // whole decades, at most LOG_DECADES of them
  if (!isFinite(lo) || !isFinite(hi)) return [LOG_FLOOR, 1];
  const top = Math.ceil(Math.log10(Math.max(hi, LOG_FLOOR * 10)) - 1e-9);
  return [10 ** Math.max(Math.floor(Math.log10(Math.max(lo, LOG_FLOOR))), top - LOG_DECADES), 10 ** top];
}

export class Track {
  constructor(key, root, remove) {
    this.key = key; this.panel = PANELS[key]; this.log = !!this.panel.log;
    const { title, unit, about } = this.panel;
    this.el = Object.assign(document.createElement("section"), { className: "track" });
    this.el.style.setProperty("--c", `var(${COLOUR[key]})`);
    this.el.innerHTML = `<div class="t-head"><h2>${title}</h2><p class="t-val"></p><p class="t-more"></p>
        <div class="t-tools">${this.panel.log ? `<button type="button" data-act="log" aria-label="${title}: logarithmic axis" title="Logarithmic axis: small and large errors in one curve">log</button>` : ""}
          <button type="button" data-act="about" aria-expanded="false" aria-label="${title}: what it shows" title="What it shows">?</button>
          <button type="button" data-act="remove" aria-label="Remove ${title}" title="Remove">×</button></div></div>
      <div class="t-plot"><canvas role="img" aria-label="${title} over time, ${unit}"></canvas></div><p class="t-about" hidden></p>`;
    root.append(this.el);
    [this.val, this.more, this.canvas, this.about] = [".t-val", ".t-more", "canvas", ".t-about"].map((s) => this.el.querySelector(s));
    this.about.textContent = typeof about === "function" ? about(S.runs[0]) : about;
    this.el.querySelector(".t-tools").addEventListener("click", (e) => {
      const act = e.target.closest("button")?.dataset.act;
      if (act === "log") { this.log = !this.log; this.draw(); }
      if (act === "about") { this.about.hidden = !this.about.hidden; e.target.setAttribute("aria-expanded", String(!this.about.hidden)); }
      if (act === "remove") remove(key);
    });
    this.size = new ResizeObserver(() => this.draw());
    this.size.observe(this.canvas.parentElement);
  }

  draw() {
    const box = this.canvas.parentElement, w = box.clientWidth, h = box.clientHeight, dpr = Math.min(devicePixelRatio || 1, 2), two = S.runs.length > 1;
    if (!w || !h) return;
    this.more.style.setProperty("--lines", Math.max(1, Math.floor((h - 26 * scaled()) / (16 * scaled()))));
    this.el.querySelector('[data-act="log"]')?.setAttribute("aria-pressed", String(this.log));
    Object.assign(this.canvas, { width: Math.round(w * dpr), height: Math.round(h * dpr) });
    const c = this.canvas.getContext("2d"), all = S.runs.map((r) => panelSeries(this.key, r)), floor = (v) => (this.log ? Math.max(v, LOG_FLOOR) : v);
    c.scale(dpr, dpr);
    let lo = Infinity, hi = -Infinity;
    for (const s of all.flat()) if (s.style !== "limit") for (const v of s.values) if (v != null) { lo = Math.min(lo, floor(v)); hi = Math.max(hi, floor(v)); }
    if (!this.log) for (const s of all.flat()) if (s.style === "limit" && s.values[0] < 1.6 * hi) hi = Math.max(hi, s.values[0]);
    [lo, hi] = this.log ? logRange(lo, hi) : range(lo, hi, this.panel.zero);
    const top = 7, low = h - 5, scale = this.log ? Math.log10 : (v) => v, y = (v) => low - ((scale(floor(v)) - scale(lo)) / (scale(hi) - scale(lo))) * (low - top);
    const ink = css("--ink-3"), line = css("--line");
    // the scale: a few faint lines with their values
    const ticks = this.log ? Array.from({ length: Math.round(Math.log10(hi / lo)) + 1 }, (_, i) => lo * 10 ** i).filter((_, i, a) => a.length < 4 || i % 2 === (a.length - 1) % 2) : [lo <= 0 && hi > 0 ? 0 : null, hi - 0.08 * (hi - lo)].filter((v) => v != null);
    if (h < 60 && ticks.length > 2) ticks.splice(1, ticks.length - 2);                        // a low row keeps the ends of its scale
    const u = scaled(); c.font = `500 ${11 * u}px ${css("--font")}`; c.textAlign = "right"; c.textBaseline = "middle";
    for (const v of ticks) { const py = clamp(y(v), 1, h - 1); c.strokeStyle = line; c.lineWidth = 1; c.beginPath(); c.moveTo(0, Math.round(py) + 0.5); c.lineTo(w, Math.round(py) + 0.5); c.stroke(); }
    all.forEach((list, ri) => {
      const r = S.runs[ri], colour = two ? css(ri ? "--run-b" : "--run-a") : css(COLOUR[this.key]), x = (k) => ((k / r.rate) / S.T) * w;
      const path = (values) => { let pen = false; c.beginPath(); const step = Math.max(1, Math.floor(values.length / (w * 2)));
        for (let k = 0; k < values.length; k += step) { const v = values[k]; if (v == null) { pen = false; continue; } pen ? c.lineTo(x(k), y(v)) : c.moveTo(x(k), y(v)); pen = true; } };
      list.forEach((s, j) => {
        if (BAND[s.style]) {                                                                  // two lines of this style are a band
          if (!s.label) return;
          const a = s.values, b = list[j + 1].values; c.beginPath();
          a.forEach((v, k) => { if (v != null) c.lineTo(x(k), y(v)); });
          for (let k = b.length - 1; k >= 0; k--) if (b[k] != null) c.lineTo(x(k), y(b[k]));
          c.closePath(); c.fillStyle = fade(colour, two ? BAND[s.style] / 2 : BAND[s.style]); c.fill(); return;
        }
        if (s.style === "solid" && !two && s.read) {
          path(s.values); const n = s.values.findLastIndex((v) => v != null), first = s.values.findIndex((v) => v != null);
          if (n > 0) { c.lineTo(x(n), low + 5); c.lineTo(x(first), low + 5); c.closePath(); c.fillStyle = fade(colour, 0.13); c.fill(); }
        }
        path(s.values); c.setLineDash(DASH[s.style] ?? []); c.lineWidth = s.style === "solid" ? 2 : s.style === "thin" ? 1 : 1.5; c.strokeStyle = s.style === "limit" ? ink : s.style === "thin" ? fade(colour, clamp(5 / s.many, 0.22, 0.6)) : s.style === "dashed" ? fade(colour, 0.85) : colour; c.stroke(); c.setLineDash([]);
      });
    });
    c.lineJoin = "round";
    for (const v of ticks) { const py = clamp(y(v), 8 * u, h - 8 * u), text = this.log && v < 1 ? String(+v.toPrecision(1)) : short(v); c.fillStyle = css("--panel"); const tw = c.measureText(text).width; c.globalAlpha = 0.8; c.fillRect(w - tw - 8, py - 7 * u, tw + 6, 14 * u); c.globalAlpha = 1; c.fillStyle = ink; c.fillText(text, w - 5, py); }
    S.runs.forEach((r, ri) => { for (const e of r.man.events) { const px = Math.round((e.t / S.T) * w) + 0.5; c.strokeStyle = /FAIL|BREAK|STOP|GAVE UP|NO SNAP/.test(e.label) ? css("--fail") : two ? css(ri ? "--run-b" : "--run-a") : ink; c.lineWidth = 1; c.setLineDash([3, 3]); c.beginPath(); c.moveTo(px, 0); c.lineTo(px, h); c.stroke(); } });
    this.last = null; this.update(S.t);
  }

  update(t) {
    const P = this.panel, two = S.runs.length > 1, at = (r, s) => (t > (s.values.length - 1) / r.rate + 0.5 / r.rate ? null : s.values[Math.round(clamp(t * r.rate, 0, s.values.length - 1))]);
    const all = S.runs.map((r) => ({ r, list: panelSeries(this.key, r) })), unit = `<small>${P.short ?? P.unit}</small>`;
    const main = all.map(({ r, list }, i) => { const s = list.find((x) => x.read); return s ? `<span${two ? ` style="color:var(${i ? "--run-b" : "--run-a"})"` : ""}>${fmt(at(r, s), P.digits)}${unit}</span>` : ""; }).join(" ");
    const { r, list } = all[0], named = list.filter((s) => s.label).sort((a, b) => rank(b) - rank(a));                 // the number in front says what it is
    const more = named.map((s) => `<span${s.style === "limit" ? ' data-limit=""' : ""}>${swatch(s)}${esc(s.label)}${s.read || two || BAND[s.style] || s.style === "thin" ? "" : ` ${fmt(at(r, s), P.digits)}`}</span>`).join("");
    const sig = main + more; if (sig === this.last) return; this.last = sig;
    this.val.innerHTML = main; this.more.innerHTML = more;
  }
  destroy() { this.size.disconnect(); this.el.remove(); }
}
