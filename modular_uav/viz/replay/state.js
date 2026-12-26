// The flight page's state, and how to read a recording (viz/export.py, format modular_uav.replay/2). World frame z up; m, s, N.
import * as THREE from "three";
import { params, PHYSICS, simName } from "./shared.js";

export const VIDEO = params.get("video") === "1", REDUCED = matchMedia("(prefers-reduced-motion: reduce)").matches;
export const S = {
  runs: [], views: [], tracks: [], t: 0, T: 0, playing: false, speed: 1, back: 1, frame: 1, cam: params.get("cam") || "follow",
  on: new Set(), plots: [], who: "", stats: ["auto"], dirty: true, vmax: 1,
};
export const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
export const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
export const sizeOf = (m) => (m.arm ? m.arm / 0.046 : m.scale ?? 1);            // how many times as large as a Crazyflie a module's drone is drawn
export const huge = (x) => x.toExponential(1).replace("e+", "e");                // a flight that has blown up: 2.2e5, not a line of digits
export const fmt = (x, d = 2) => (x == null || !isFinite(x) ? "–" : Math.abs(x) >= 1e5 ? huge(x) : x !== 0 && Math.abs(x) < 10 ** -d * 10 ? x.toPrecision(2) : x.toFixed(d));

// ---- one block of a frame, and a value between two frames
export const base = (r, name, k) => k * r.F + r.blocks[name].off;           // index of a block's first float in frame k
export const block = (r, name, k) => r.data.subarray(base(r, name, k), base(r, name, k) + r.blocks[name].size);
export const at = (r, t, s) => { const f = clamp(t * r.rate, 0, r.K - 1), k0 = Math.floor(f); s.k0 = k0; s.k1 = Math.min(k0 + 1, r.K - 1); s.a = f - k0; return s; };
export function lerpVec(r, name, s, j, out) {     // the 3-vector at float j of a block, interpolated between frames
  const A = base(r, name, s.k0) + j, B = base(r, name, s.k1) + j, d = r.data, a = s.a;
  return out.set(d[A] + a * (d[B] - d[A]), d[A + 1] + a * (d[B + 1] - d[A + 1]), d[A + 2] + a * (d[B + 2] - d[A + 2]));
}
export const lerp1 = (r, name, s, j) => { const d = r.data, A = d[base(r, name, s.k0) + j], B = d[base(r, name, s.k1) + j]; return A + s.a * (B - A); };

// Two runs are named by what differs: their own names, else the settings (summary.json's, or the fewer the manifest keeps).
export const IGNORE = new Set(["output_folder", "summary_json", "print_every", "layers", "record", "save_log", "smoke_flow", "plume", "include"]);
export const FOLLOWS = ["aero", "structure", "actuators", "sensing", "wind", "freq", "physics_hz", "motor_lag_comp"];      // from realism
export function differing(a, b) {
  const [x, y] = [a, b].map((r) => r.info?.settings ?? r.man.fields ?? {}), rank = (k) => (["sim", "realism", "seed"].indexOf(k) + 4) % 4;
  let keys = Object.keys(x).filter((k) => k in y && !IGNORE.has(k) && !k.startsWith("replay_") && JSON.stringify(x[k]) !== JSON.stringify(y[k]));
  if (keys.includes("realism")) keys = keys.filter((k) => !FOLLOWS.includes(k));
  return keys.sort((p, q) => rank(p) - rank(q)).map((k) => ({ key: k, values: [x[k], y[k]] }));
}
export const value = (k, v) => (k === "sim" ? simName(v) : k === "realism" ? PHYSICS[v] ?? v : k === "wind" ? { ou: "random drafts", dryden: "outdoor gusts", mean: "steady" }[v] ?? v : typeof v === "boolean" ? (v ? "on" : "off") : v == null ? "auto" : typeof v === "number" && Math.abs(v) >= 1e5 ? huge(v) : Array.isArray(v) ? v.join(", ") : String(v));
export const setting = (k, v) => (k === "sim" || k === "realism" ? value(k, v) : `${k} ${value(k, v)}`);
export const nameOf = (r) => r.info?.label ?? r.man.title;
export function runLabels(runs) {
  if (runs.length === 1) return [nameOf(runs[0])];
  const own = runs.map(nameOf), diff = differing(...runs);
  if (own[0] !== own[1]) return own.map((n, i) => (runs[0].man.sim !== runs[1].man.sim ? `${n}, ${simName(runs[i].man.sim)}` : n));
  if (!diff.length) return runs.map((r, i) => `Recording ${i + 1}`);
  return runs.map((r, i) => diff.slice(0, 2).map((d) => setting(d.key, d.values[i])).join(", "));
}
