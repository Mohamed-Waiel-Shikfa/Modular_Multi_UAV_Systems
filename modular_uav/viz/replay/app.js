// Flight replay viewer (task: replay). Loads runs.json -> replay.json + replay.bin per run (viz/export.py,
// format modular_uav.replay/2), draws the recorded layers in 3-D and the series in synced uPlot panels, on one
// clock. Two runs: side by side, one camera, one clock. The layer panel is generated from manifest.layers; what
// each layer draws (its views) is the table VIEWS below. World frame z up, metres, seconds, newtons.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const params = new URLSearchParams(location.search);
const VIDEO = params.get("video") === "1";
const REDUCED = matchMedia("(prefers-reduced-motion: reduce)").matches;
const GHOST_GAIN = 10;                 // the estimate's offset from the truth is drawn x10 (mm are invisible)
const INPLANE_GAIN = 10;               // a rotor's in-plane force (drag, H-force) is drawn x10 beside its thrust
const SPEED_SPAN = 0.2;                // rotor-speed tint: hover +- 20 % spans the ramp
const ARROW_MAX = 0.6;                 // m, longest force arrow (longer ones are clipped, head kept)
const ORBIT_RATE = THREE.MathUtils.degToRad(7);   // rad per second of sim time, camera "Orbit"
const GRID_X = 16, GRID_Z = 12;        // in-plane air arrows on the vertical slice
const $ = (id) => document.getElementById(id);
const app = $("app");
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
const fmt = (x, d = 2) => (x == null || !isFinite(x) ? "–" : x !== 0 && Math.abs(x) < 10 ** -d * 10 ? x.toPrecision(2) : x.toFixed(d));
const cap = (s) => s.toLowerCase().replace(/^./, (c) => c.toUpperCase());
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const ZUP = new THREE.Vector3(0, 0, 1);

// ------------------------------------------------------------------ layers and their views
// One row per recorded layer (manifest.layers, in its order); its views are the sub-toggles. `needs`: the blocks a
// view draws from; a view is offered when some run has them. `plot`: the view is a group of plot panels.
const VIEWS = {
  core: [{ key: "bodies", label: "Bodies", needs: ["pose"] }, { key: "target", label: "Setpoints", needs: ["target"] }],
  estimate: [{ key: "est", label: "Estimate", needs: ["est"] }],
  rotors: [{ key: "thrust", label: "Thrust", needs: ["thrust"] }, { key: "speed", label: "Speed vs hover", needs: ["omega", "thrust"] },
    { key: "rforce", label: "Rotor force", needs: ["rotor_force"] }],
  forces: [{ key: "air", label: "Air", needs: ["aero"] }, { key: "total", label: "Total", needs: ["total"] },
    { key: "weld", label: "Weld", needs: ["bushing"] }],
  smoke: [{ key: "smoke", label: "Smoke", needs: ["smoke"] }],
  flow: [{ key: "slice", label: "Vertical slice", needs: ["flow_xz", "flow_origin"] }, { key: "ground", label: "Ground", needs: ["flow_ground", "flow_origin"] },
    { key: "arrows", label: "Arrows", needs: ["flow_xz", "flow_origin"] }],
  welds: [{ key: "strain", label: "Strain", needs: ["weld"] }],
  sensors: [{ key: "sensors", label: "Plots", needs: ["gyro"], plots: ["gyro", "acc"] }],
  power: [{ key: "power", label: "Plots", needs: ["vbat"], plots: ["vbat"] }],
};
const DEFAULT_ON = ["bodies", "slice", "thrust", "strain"];
const LABELS = { core: "Bodies and setpoints", estimate: "Onboard estimate", rotors: "Rotors", forces: "Forces on each module",
  smoke: "Wake smoke", flow: "Air-flow slices", welds: "Weld strain", sensors: "IMU output", power: "Battery" };
const LEGACY = { smoke: ["smoke"], forces: ["thrust", "air"], ghost: ["est"], stress: ["strain"] };   // old ?smoke=0 etc.
const VIEW_OF = Object.fromEntries(Object.entries(VIEWS).flatMap(([layer, vs]) => vs.map((v) => [v.key, { ...v, layer }])));

const S = {
  runs: [], views: [], charts: [], t: 0, T: 0, playing: false, speed: 1, cam: params.get("cam") || "follow",
  on: new Set(), plots: [], focus: null, dirty: true, vmax: 1,
};

// ------------------------------------------------------------------ theme
function initTheme() {
  let t = params.get("theme");
  if (!t && !VIDEO) { try { t = localStorage.getItem("replay-theme"); } catch { /* storage off */ } }
  if (!t) t = VIDEO || !matchMedia("(prefers-color-scheme: light)").matches ? "dark" : "light";
  document.documentElement.dataset.theme = t;
}
function toggleTheme() {
  const next = document.documentElement.dataset.theme === "light" ? "dark" : "light";
  const style = document.createElement("style");                       // no colour transitions on the swap
  style.textContent = "*{transition:none!important}";
  document.head.appendChild(style);
  document.documentElement.dataset.theme = next;
  try { localStorage.setItem("replay-theme", next); } catch { /* storage off */ }
  getComputedStyle(document.body).color;
  requestAnimationFrame(() => style.remove());
  if (params.has("theme")) { params.set("theme", next); writeUrl(); }
  applyTheme();
}
function readTheme() {
  return {
    dark: document.documentElement.dataset.theme !== "light", ink: css("--ink"), ink2: css("--ink-2"), ink3: css("--ink-3"),
    line: css("--line"), accent: css("--accent"), thrust: css("--thrust"), runA: css("--run-a"), runB: css("--run-b"),
    cage: css("--cage"), body: css("--body"), grid: css("--grid"), gridMajor: css("--grid-major"), phase: css("--phase-a"),
    stress0: css("--stress-0"), stress1: css("--stress-1"), smoke: [0, 1, 2, 3, 4].map((i) => css(`--smoke-${i}`)),
    rpm: [css("--rpm-lo"), css("--disc"), css("--rpm-hi")], rforce: css("--rforce"), total: css("--total"),
    weldForce: css("--weld-force"), target: css("--target"), focus: css("--focus"), contour: css("--contour"),
    font: css("--font-cond"),
  };
}
function applyTheme() {
  S.theme = readTheme();
  if (S.rampTex) S.rampTex.dispose();
  S.rampTex = rampTexture(S.theme.smoke);
  for (const v of S.views) v.applyTheme(S.theme);
  if (S.runs.length) { buildHeader(); buildTimeline(); buildLayers(); for (const c of S.charts) c.build(); }
  S.dirty = true;
}

// ------------------------------------------------------------------ data
async function get(u, kind) { const r = await fetch(u); if (!r.ok) throw new Error(`${u}: HTTP ${r.status}`); return r[kind](); }
const progress = { got: [], total: [] };
function showProgress() {
  const got = progress.got.reduce((a, b) => a + b, 0), tot = progress.total.reduce((a, b) => a + b, 0), mb = (x) => (x / 1e6).toFixed(0);
  $("status").textContent = tot ? `Loading the replay, ${mb(got)} of ${mb(tot)} MB` : "Loading the replay";
}
async function fetchFloats(url, i) {
  // the .bin once, streamed into one buffer (progress in the status line); a view on it, never copied again
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
  const total = +r.headers.get("Content-Length") || 0;
  if (!r.body || !total) return new Float32Array(await r.arrayBuffer());
  let buf = new Uint8Array(total), got = 0;
  progress.total[i] = total; progress.got[i] = 0;
  const reader = r.body.getReader();
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    if (got + value.length > buf.length) { const b = new Uint8Array(2 * (got + value.length)); b.set(buf.subarray(0, got)); buf = b; }
    buf.set(value, got); got += value.length;
    progress.got[i] = got; showProgress();
  }
  return new Float32Array(buf.buffer, 0, Math.floor(got / 4));
}
function synthLayers(man, blocks) {             // format 1 replays have no manifest.layers: infer them from the blocks
  const has = (b) => b in blocks, out = {};
  const add = (name, bs) => { const got = bs.filter(has); if (got.length) out[name] = { label: LABELS[name], blocks: got, units: {}, note: "" }; };
  add("core", ["t", "pose", "target"]); add("estimate", ["est"]); add("rotors", ["thrust", "omega", "cmd", "rotor_force"]);
  add("forces", ["aero", "total", "bushing"]); add("smoke", ["smoke"]); add("flow", ["flow_xz", "flow_origin", "flow_ground"]);
  add("welds", ["weld"]); add("sensors", ["gyro", "acc"]); add("power", ["vbat", "current"]);
  return out;
}
async function loadRuns() {
  const r = params.getAll("r");
  let list = await get("runs.json" + (r.length ? "?" + r.map((x) => `r=${encodeURIComponent(x)}`).join("&") : ""), "json");
  if (params.has("run")) list = list.filter((_, i) => params.getAll("run").includes(String(i)));   // ?run=1: one of the served runs
  if (!list.length) throw new Error(r.length ? `no run named ${r.join(", ")}` : "no runs served");
  showProgress();
  return Promise.all(list.map(async (x, i) => {
    const [man, data] = await Promise.all([get(x.url + "replay.json", "json"), fetchFloats(x.url + "replay.bin", i)]);
    const F = man.frame.floats, K = Math.floor(data.length / F), blocks = {};
    for (const [name, off, shape] of man.frame.blocks) blocks[name] = { off, shape, size: shape.reduce((a, b) => a * b, 1) };
    if (!man.layers) { man.layers = synthLayers(man, blocks); man.layers_skipped = {}; }
    return { man, data, F, K, blocks, index: i, folder: x.folder, id: x.id, rate: man.rate_hz, duration: (K - 1) / man.rate_hz,
      n: man.n, cache: new Map() };
  }));
}
const base = (r, name, k) => k * r.F + r.blocks[name].off;           // index of a block's first float in frame k
const block = (r, name, k) => r.data.subarray(base(r, name, k), base(r, name, k) + r.blocks[name].size);
const at = (r, t, s) => { const f = clamp(t * r.rate, 0, r.K - 1), k0 = Math.floor(f); s.k0 = k0; s.k1 = Math.min(k0 + 1, r.K - 1); s.a = f - k0; return s; };
function lerpVec(r, name, s, j, out) {     // the 3-vector at float j of a block, interpolated between frames
  const A = base(r, name, s.k0) + j, B = base(r, name, s.k1) + j, d = r.data, a = s.a;
  return out.set(d[A] + a * (d[B] - d[A]), d[A + 1] + a * (d[B + 1] - d[A + 1]), d[A + 2] + a * (d[B + 2] - d[A + 2]));
}
const lerp1 = (r, name, s, j) => { const d = r.data, A = d[base(r, name, s.k0) + j], B = d[base(r, name, s.k1) + j]; return A + s.a * (B - A); };

// Two runs are named by the fields that differ between them (else by folder).
const IGNORE = new Set(["output_folder", "gui", "record", "plot", "save_log", "print_every", "replay_dir",
  "replay_port", "replay_video", "replay_video_speed", "replay_show", "live_plot", "live_plot_rate", "plume", "smoke_flow",
  "layers", "summary_json"]);
function runLabels(runs) {
  if (runs.length === 1) return [""];
  const [a, b] = runs.map((r) => r.man.fields);
  const first = ["realism", "sim", "aero", "structure", "actuators", "sensing", "wind", "seed"];
  const rank = (k) => (first.includes(k) ? first.indexOf(k) : first.length);
  let keys = Object.keys(a).filter((k) => !IGNORE.has(k) && JSON.stringify(a[k]) !== JSON.stringify(b[k]));
  if (keys.includes("realism")) keys = keys.filter((k) => k !== "freq" && k !== "physics_hz");   // follow from realism
  keys.sort((x, y) => rank(x) - rank(y));
  if (!keys.length) return runs.map((r) => (r.id && isNaN(+r.id) ? r.id : r.folder.split("/").pop()));
  const name = (k, v) => (k === "sim" ? { mujoco: "MuJoCo", pybullet: "PyBullet" }[v] ?? v : `${k} ${v}`);
  return [a, b].map((f) => keys.slice(0, 2).map((k) => name(k, f[k])).join(", "));
}
const runHas = (r, view) => view.needs.every((b) => r.blocks[b]) && (view.key !== "smoke" || r.man.smoke?.on !== false)
  && (view.key !== "strain" || r.man.welds?.length);
const offered = (key) => S.runs.some((r) => runHas(r, VIEW_OF[key]));

// ------------------------------------------------------------------ 3-D parts
const UNIT_CYL = new THREE.CylinderGeometry(1, 1, 1, 10, 1).rotateX(Math.PI / 2).translate(0, 0, 0.5);   // z 0..1
const UNIT_CONE = new THREE.ConeGeometry(1, 1, 14, 1).rotateX(Math.PI / 2).translate(0, 0, -0.5);       // tip at 0
const _q = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _v = new THREE.Vector3(), _w = new THREE.Vector3();
const _u = new THREE.Vector3(), _c = new THREE.Color(), _s = { k0: 0, k1: 0, a: 0 };

const _m = new THREE.Matrix4(), _m2 = new THREE.Matrix4(), _one = new THREE.Vector3(1, 1, 1), _sc = new THREE.Vector3(), _tip = new THREE.Vector3();
const ZERO = new THREE.Matrix4().makeScale(0, 0, 0);

// Arrows of one kind for a whole run: two instanced meshes (shafts, heads), so 12 modules x 4 rotors is 2 draw
// calls. set(i, origin, dir, length) per arrow and frame, commit() once per frame. Radius and head per arrow.
class ArrowSet {
  constructor(scene, material, radius, head) {
    const n = radius.length;
    this.r = radius; this.h = head;
    this.shaft = new THREE.InstancedMesh(UNIT_CYL, material, n);
    this.head = new THREE.InstancedMesh(UNIT_CONE, material, n);
    for (const m of [this.shaft, this.head]) { m.frustumCulled = false; m.instanceMatrix.setUsage(THREE.DynamicDrawUsage); scene.add(m); }
    for (let i = 0; i < n; i++) this.hide(i);
    this.commit();
  }
  set(i, origin, dir, length) {               // dir: unit vector (not kept)
    const r = this.r[i], h = this.h[i];
    if (!(length > 0.6 * h)) return this.hide(i);
    length = Math.min(length, ARROW_MAX);
    _q2.setFromUnitVectors(ZUP, dir);
    this.shaft.setMatrixAt(i, _m.compose(origin, _q2, _sc.set(r, r, Math.max(length - h, 1e-4))));
    _tip.copy(origin).addScaledVector(dir, length);
    this.head.setMatrixAt(i, _m.compose(_tip, _q2, _sc.set(2.6 * r, 2.6 * r, h)));
    this.dirty = true;
  }
  hide(i) { this.shaft.setMatrixAt(i, ZERO); this.head.setMatrixAt(i, ZERO); this.dirty = true; }
  commit() { if (this.dirty) { this.shaft.instanceMatrix.needsUpdate = this.head.instanceMatrix.needsUpdate = true; this.dirty = false; } }
  set visible(v) { this.shaft.visible = this.head.visible = v; }
}

function mergeGeoms(list) {                   // [[geometry, matrix]] -> one non-indexed geometry (positions, normals)
  const parts = list.map(([g, M]) => g.clone().applyMatrix4(M).toNonIndexed());
  const n = parts.reduce((a, g) => a + g.attributes.position.count, 0), pos = new Float32Array(3 * n), nor = new Float32Array(3 * n);
  let o = 0;
  for (const g of parts) { pos.set(g.attributes.position.array, 3 * o); nor.set(g.attributes.normal.array, 3 * o); o += g.attributes.position.count; g.dispose(); }
  const out = new THREE.BufferGeometry();
  out.setAttribute("position", new THREE.BufferAttribute(pos, 3)); out.setAttribute("normal", new THREE.BufferAttribute(nor, 3));
  return out;
}

function rampTexture(stops) {                  // raw sRGB bytes; the shaders output them unconverted
  const n = 256, px = new Uint8Array(4 * n), cols = stops.map((s) => new THREE.Color(s).getHex());
  const ch = (c, k) => (c >> (16 - 8 * k)) & 255;
  for (let i = 0; i < n; i++) {
    const x = (i / (n - 1)) * (cols.length - 1), j = Math.min(Math.floor(x), cols.length - 2), f = x - j;
    for (let k = 0; k < 3; k++) px[4 * i + k] = Math.round(ch(cols[j], k) + f * (ch(cols[j + 1], k) - ch(cols[j], k)));
    px[4 * i + 3] = 255;
  }
  const tex = new THREE.DataTexture(px, n, 1);
  tex.magFilter = tex.minFilter = THREE.LinearFilter; tex.needsUpdate = true;
  return tex;
}
const SHADOW = (() => {
  const c = document.createElement("canvas"); c.width = c.height = 128;
  const g = c.getContext("2d"), grad = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  grad.addColorStop(0, "rgba(0,0,0,0.5)"); grad.addColorStop(0.5, "rgba(0,0,0,0.16)"); grad.addColorStop(1, "rgba(0,0,0,0)");
  g.fillStyle = grad; g.fillRect(0, 0, 128, 128);
  return new THREE.CanvasTexture(c);
})();

const SMOKE_VERT = `
attribute float speed; attribute float age;
uniform float uSize, uScale, uLife, uVmax;
varying float vS; varying float vA;
void main() {
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mv;
  gl_PointSize = max(uSize * uScale / -mv.z, 1.5);
  vS = clamp(speed / uVmax, 0.0, 1.0);
  vA = (age < 0.0 || age > uLife) ? 0.0 : clamp(age / 0.015, 0.0, 1.0) * (1.0 - age / uLife);
}`;
const STREAK_FRAMES = 2;               // a streak is the tracer's path over the last 2 frames (1/30 s)
const STREAK_VERT = `
attribute float speed; attribute float age; attribute float end;
uniform float uLife, uVmax;
varying float vS; varying float vA;
void main() {
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  vS = clamp(speed / uVmax, 0.0, 1.0);
  vA = (age < 0.0 || age > uLife) ? 0.0 : end * clamp(age / 0.015, 0.0, 1.0) * (1.0 - age / uLife);
}`;
const STREAK_FRAG = `
uniform sampler2D uRamp; uniform float uOpacity;
varying float vS; varying float vA;
void main() {
  if (vA <= 0.0) discard;
  gl_FragColor = vec4(texture2D(uRamp, vec2(vS, 0.5)).rgb, vA * uOpacity);
}`;
const SMOKE_FRAG = `
uniform sampler2D uRamp; uniform float uOpacity;
varying float vS; varying float vA;
void main() {
  float r = length(gl_PointCoord - 0.5);
  if (r > 0.5 || vA <= 0.0) discard;
  gl_FragColor = vec4(texture2D(uRamp, vec2(vS, 0.5)).rgb, vA * uOpacity * smoothstep(0.5, 0.1, r));
}`;
// Flow slice: speed / vmax in a half-float texture (bilinear), coloured by the air-speed ramp; alpha rises with speed
// so still air is clear; thin contours at the legend's ticks; the rectangle's edges fade out.
const SLICE_VERT = `
varying vec2 vUv;
void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`;
const SLICE_FRAG = `
uniform sampler2D uSpeed, uRamp; uniform float uOpacity, uSteps; uniform vec3 uContour;
varying vec2 vUv;
void main() {
  float s = clamp(texture2D(uSpeed, vUv).r, 0.0, 1.0);
  float a = 0.9 * pow(smoothstep(0.01, 0.55, s), 0.75);
  vec3 c = texture2D(uRamp, vec2(s, 0.5)).rgb;
  float f = s * uSteps, d = abs(fract(f + 0.5) - 0.5) / max(fwidth(f), 1e-4);
  float line = (1.0 - smoothstep(0.4, 1.4, d)) * step(0.5, f);
  c = mix(c, uContour, 0.3 * line);
  a = max(a, 0.22 * line);
  vec2 e = smoothstep(vec2(0.0), vec2(0.035), vUv) * smoothstep(vec2(0.0), vec2(0.035), 1.0 - vUv);
  float A = a * uOpacity * e.x * e.y;
  if (A < 0.004) discard;
  gl_FragColor = vec4(c, A);
}`;
function niceStep(x) { const e = 10 ** Math.floor(Math.log10(x)), m = x / e; return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 2.5 ? 2.5 : m <= 5 ? 5 : 10) * e; }
const airTicks = () => { const st = niceStep(S.vmax / 4), out = []; for (let v = 0; v <= S.vmax + 1e-9; v += st) out.push(+v.toPrecision(3)); return { st, out }; };

class FlowView {
  constructor(view, run) {
    const fl = run.man.flow, sc = view.scene;
    this.run = run; this.fl = fl; this.nx = fl.nx; this.nz = fl.nz; this.ng = fl.ng;
    this.W = fl.width_m; this.H = fl.z1_m - fl.z0_m;
    const tex = (w, h) => {
      const t = new THREE.DataTexture(new Uint16Array(w * h), w, h, THREE.RedFormat, THREE.HalfFloatType);
      t.magFilter = t.minFilter = THREE.LinearFilter; t.generateMipmaps = false; t.unpackAlignment = 2; t.needsUpdate = true;
      return t;
    };
    const mat = (t) => new THREE.ShaderMaterial({ vertexShader: SLICE_VERT, fragmentShader: SLICE_FRAG, transparent: true,
      depthWrite: false, side: THREE.DoubleSide,
      uniforms: { uSpeed: { value: t }, uRamp: { value: null }, uOpacity: { value: 0.9 }, uSteps: { value: 4 }, uContour: { value: new THREE.Color() } } });
    if (run.blocks.flow_xz) {
      this.vTex = tex(this.nx, this.nz);
      this.slice = new THREE.Mesh(new THREE.PlaneGeometry(this.W, this.H).rotateX(Math.PI / 2), mat(this.vTex));
      this.slice.renderOrder = 1; this.slice.frustumCulled = false; sc.add(this.slice);
      this.u = new Float32Array(2 * this.nx * this.nz);                 // interpolated (u_x, u_z), reused every frame
      const n = GRID_X * GRID_Z, g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(18 * n), 3));
      g.setAttribute("color", new THREE.BufferAttribute(new Float32Array(24 * n), 4));
      this.arrowMat = new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false });
      this.arrows = new THREE.LineSegments(g, this.arrowMat); this.arrows.renderOrder = 2; this.arrows.frustumCulled = false;
      sc.add(this.arrows);
    }
    if (run.blocks.flow_ground) {
      this.gTex = tex(this.ng, this.ng);
      this.ground = new THREE.Mesh(new THREE.PlaneGeometry(this.W, this.W), mat(this.gTex));
      this.ground.renderOrder = 0; this.ground.frustumCulled = false; sc.add(this.ground);
    }
  }
  applyTheme(th) {
    for (const m of [this.slice, this.ground]) if (m) {
      const u = m.material.uniforms; u.uRamp.value = S.rampTex; u.uSteps.value = S.vmax / airTicks().st;
      u.uContour.value.set(th.contour); u.uOpacity.value = th.dark ? 0.92 : 0.85;
    }
    if (this.arrowMat) this.arrowCol = new THREE.Color(th.ink);
  }
  update(s, on) {
    const r = this.run, d = r.data, a = s.a, inv = 1 / S.vmax, toHalf = THREE.DataUtils.toHalfFloat;
    const showS = !!this.slice && on.has("slice"), showA = !!this.slice && on.has("arrows"), showG = !!this.ground && on.has("ground");
    if (this.slice) { this.slice.visible = showS; this.arrows.visible = showA; }
    if (this.ground) this.ground.visible = showG;
    if (!showS && !showA && !showG) return;
    lerpVec(r, "flow_origin", s, 0, _v);
    if (showS || showA) {
      const A = base(r, "flow_xz", s.k0), B = base(r, "flow_xz", s.k1), N = this.nx * this.nz, u = this.u;
      for (let i = 0; i < 2 * N; i++) u[i] = d[A + i] + a * (d[B + i] - d[A + i]);
      if (showS) {
        const px = this.vTex.image.data;
        for (let i = 0; i < N; i++) px[i] = toHalf(Math.hypot(u[2 * i], u[2 * i + 1]) * inv);
        this.vTex.needsUpdate = true;
        this.slice.position.copy(_v);
      }
      if (showA) this.updateArrows(_v);
    }
    if (showG) {
      const A = base(r, "flow_ground", s.k0), B = base(r, "flow_ground", s.k1), N = this.ng * this.ng, px = this.gTex.image.data;
      for (let i = 0; i < N; i++) px[i] = toHalf((d[A + i] + a * (d[B + i] - d[A + i])) * inv);
      this.gTex.needsUpdate = true;
      this.ground.position.set(_v.x, _v.y, this.fl.ground_z_m);
    }
  }
  sample(fx, fz, k) {                         // bilinear sample of component k at fractional cell (fx, fz)
    const nx = this.nx, nz = this.nz, x = clamp(fx, 0, nx - 1), z = clamp(fz, 0, nz - 1);
    const x0 = Math.min(Math.floor(x), nx - 2), z0 = Math.min(Math.floor(z), nz - 2), ax = x - x0, az = z - z0, u = this.u;
    const g = (i, j) => u[2 * (j * nx + i) + k];
    return (1 - az) * ((1 - ax) * g(x0, z0) + ax * g(x0 + 1, z0)) + az * ((1 - ax) * g(x0, z0 + 1) + ax * g(x0 + 1, z0 + 1));
  }
  updateArrows(o) {
    const P = this.arrows.geometry.attributes.position, C = this.arrows.geometry.attributes.color, p = P.array, c = C.array;
    const cw = this.W / GRID_X, ch = this.H / GRID_Z, Lmax = 0.85 * Math.min(cw, ch), col = this.arrowCol, y = o.y - 0.002;
    let v = 0, al = 0;
    const put = (x, z) => {                   // one vertex: position on the slice plane, ink colour, alpha al
      p[3 * v] = x; p[3 * v + 1] = y; p[3 * v + 2] = z;
      c[4 * v] = col.r; c[4 * v + 1] = col.g; c[4 * v + 2] = col.b; c[4 * v + 3] = al; v++;
    };
    for (let j = 0; j < GRID_Z; j++) for (let i = 0; i < GRID_X; i++) {
      const fx = ((i + 0.5) / GRID_X) * this.nx - 0.5, fz = ((j + 0.5) / GRID_Z) * this.nz - 0.5;
      const ux = this.sample(fx, fz, 0), uz = this.sample(fx, fz, 1), sp = Math.hypot(ux, uz);
      const x = o.x - this.W / 2 + (i + 0.5) * cw, z = o.z - this.H / 2 + (j + 0.5) * ch;
      const L = Lmax * Math.min(sp / (0.5 * S.vmax), 1);
      al = clamp((sp / S.vmax - 0.04) * 4, 0, 0.9);            // clear below 4 % of the top speed (wind, eddies)
      const dx = sp > 1e-9 ? ux / sp : 0, dz = sp > 1e-9 ? uz / sp : 0;
      const x0 = x - 0.5 * L * dx, z0 = z - 0.5 * L * dz, x1 = x + 0.5 * L * dx, z1 = z + 0.5 * L * dz, hl = 0.32 * L;
      put(x0, z0); put(x1, z1);
      put(x1, z1); put(x1 - hl * (dx * 0.87 - dz * 0.5), z1 - hl * (dz * 0.87 + dx * 0.5));
      put(x1, z1); put(x1 - hl * (dx * 0.87 + dz * 0.5), z1 - hl * (dz * 0.87 - dx * 0.5));
    }
    P.needsUpdate = C.needsUpdate = true;
  }
}

// ------------------------------------------------------------------ one run's scene
class RunView {
  constructor(run) {
    this.run = run;
    this.scene = new THREE.Scene();
    this.hemi = new THREE.HemisphereLight(0xffffff, 0x404850, 1.4);
    const sun = new THREE.DirectionalLight(0xffffff, 1.8); sun.position.set(-2, -3, 6);
    this.scene.add(this.hemi, sun);
    this.mats = {
      cage: new THREE.MeshStandardMaterial({ roughness: 0.55, metalness: 0.15 }),     // white: instance colours tint
      body: new THREE.MeshStandardMaterial({ roughness: 0.7, metalness: 0.1 }),
      thrust: new THREE.MeshBasicMaterial(), aero: new THREE.MeshBasicMaterial(), rforce: new THREE.MeshBasicMaterial(),
      total: new THREE.MeshBasicMaterial(), weld: new THREE.MeshBasicMaterial(),
      disc: new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false }),
      ghost: new THREE.LineDashedMaterial({ dashSize: 0.012, gapSize: 0.008, transparent: true, opacity: 0.85 }),
      target: new THREE.LineBasicMaterial({ transparent: true, opacity: 0.9 }),
      bond: new THREE.LineBasicMaterial({ vertexColors: true }),
      minor: new THREE.LineBasicMaterial(), major: new THREE.LineBasicMaterial(),
    };
    this.bounds = new THREE.Box3();
    if (run.blocks.pose) for (let k = 0; k < run.K; k += 5) {
      for (let i = 0; i < run.n; i++) { const o = base(run, "pose", k) + 7 * i; this.bounds.expandByPoint(_v.set(run.data[o], run.data[o + 1], run.data[o + 2])); }
    }
    this.makeFloor();
    this.hoverOmega = this.hoverSpeeds();
    this.modules = run.man.modules.map((m, i) => this.makeModule(m, i));
    this.makeInstanced();
    this.makeSmoke();
    this.makeBonds();
    if (run.man.flow && (run.blocks.flow_xz || run.blocks.flow_ground)) this.flow = new FlowView(this, run);
    this.strainMax = this.strainScale();
    this.modStrain = new Float32Array(run.n);
    this.lastCol = [];
  }

  makeFloor() {
    const c = this.bounds.getCenter(new THREE.Vector3()), s = this.bounds.getSize(new THREE.Vector3());
    const E = Math.ceil(Math.max(s.x, s.y, 1) / 2 + 1.5), cx = Math.round(c.x * 2) / 2, cy = Math.round(c.y * 2) / 2;
    const minor = [], major = [];
    for (let i = -10 * E; i <= 10 * E; i++) {
      const v = i / 10;
      (i % 5 === 0 ? major : minor).push(cx + v, cy - E, 0, cx + v, cy + E, 0, cx - E, cy + v, 0, cx + E, cy + v, 0);
    }
    for (const [pts, mat] of [[minor, this.mats.minor], [major, this.mats.major]]) {
      const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
      this.scene.add(new THREE.LineSegments(g, mat));
    }
  }

  hoverSpeeds() {
    // krpm each module's rotors would turn at hover: median over frames of omega sqrt(T_hover / T), T > 0.3 T_hover
    const r = this.run, out = new Float32Array(r.n).fill(NaN);
    if (!r.blocks.omega || !r.blocks.thrust) return out;
    r.man.modules.forEach((m, i) => {
      const v = [], Th = m.hover_thrust_n;
      for (let k = 0; k < r.K; k += 2) for (let j = 0; j < 4; j++) {
        const T = r.data[base(r, "thrust", k) + 4 * i + j], w = r.data[base(r, "omega", k) + 4 * i + j];
        if (T > 0.3 * Th && w > 0) v.push(w * Math.sqrt(Th / T));
      }
      if (v.length) { v.sort((a, b) => a - b); out[i] = v[v.length >> 1]; }
    });
    return out;
  }

  makeModule(mod, idx) {
    const g = new THREE.Group(), k = mod.scale ?? 1, out = { mod, idx, group: g };
    const rods = mod.rods || [], rr = Math.max(mod.rod_radius ?? 0.001, 0.0012);
    if (rods.length) {
      const inst = new THREE.InstancedMesh(UNIT_CYL, this.mats.cage, rods.length), M = new THREE.Matrix4(), d = new THREE.Vector3();
      rods.forEach(([a, b], i) => {
        const A = new THREE.Vector3(...a); d.set(...b).sub(A); const L = d.length();
        M.compose(A, new THREE.Quaternion().setFromUnitVectors(ZUP, d.normalize()), new THREE.Vector3(rr, rr, L));
        inst.setMatrixAt(i, M); inst.setColorAt(i, new THREE.Color(1, 1, 1));
      });
      g.add(inst); out.rods = inst;
      const lg = new THREE.BufferGeometry(); lg.setAttribute("position", new THREE.Float32BufferAttribute(rods.flat(2), 3));
      out.ghost = new THREE.LineSegments(lg, this.mats.ghost); out.ghost.computeLineDistances(); out.ghost.visible = false;
      this.scene.add(out.ghost);
    }
    // Crazyflie 2.1, simplified and merged into one mesh: board, arms, motors (x Froude scale k)
    const M = (x, y, z, rz = 0) => new THREE.Matrix4().compose(new THREE.Vector3(x, y, z), new THREE.Quaternion().setFromAxisAngle(ZUP, rz), _one);
    const frame = [[new THREE.BoxGeometry(0.034 * k, 0.034 * k, 0.004 * k), M(0, 0, -0.006 * k)]];
    const L0 = this.run.man.arrows.thrust_m_at_hover * k;
    out.rot = mod.rotors.map(([x, y, z]) => {
      frame.push([new THREE.BoxGeometry(Math.hypot(x, y), 0.006 * k, 0.003 * k), M(x / 2, y / 2, -0.006 * k, Math.atan2(y, x))]);
      frame.push([new THREE.CylinderGeometry(0.0045 * k, 0.0045 * k, 0.012 * k, 14).rotateX(Math.PI / 2), M(x, y, z - 0.004 * k)]);
      return {
        base: new THREE.Vector3(x, y, z + 0.004 * k),
        disc: M(x, y, z + 0.003 * k).scale(_sc.set(mod.prop_radius, mod.prop_radius, 1)),
        tick: M(x, y, z + 0.004 * k + L0, Math.atan2(y, x) + Math.PI / 2).scale(_sc.set(0.014 * k, 0.0014 * k, 0.0014 * k)),
      };
    });
    g.add(new THREE.Mesh(mergeGeoms(frame), this.mats.body));
    out.shadow = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: SHADOW, transparent: true, depthWrite: false }));
    out.shadow.renderOrder = -1; this.scene.add(out.shadow);
    out.radius = rods.length ? Math.max(...rods.flat().map((p) => Math.hypot(p[0], p[1]))) : 0.06 * k;
    out.pick = Math.max(0.7 * out.radius, 0.05 * k);
    this.scene.add(g);
    return out;
  }

  makeInstanced() {
    // every rotor's disc, tick and arrows, and every module's force arrows and setpoint: a few draw calls per run
    const sc = this.scene, mo = this.modules, k = (m) => m.mod.scale ?? 1, R = mo.flatMap((m) => m.rot.map(() => m));
    let o = 0;
    for (const m of mo) { m.r0 = o; o += m.rot.length; }
    this.thrustSet = new ArrowSet(sc, this.mats.thrust, R.map((m) => 0.0011 * k(m)), R.map((m) => 0.009 * k(m)));
    this.rforceSet = new ArrowSet(sc, this.mats.rforce, R.map((m) => 0.0009 * k(m)), R.map((m) => 0.008 * k(m)));
    this.aeroSet = new ArrowSet(sc, this.mats.aero, mo.map((m) => 0.0024 * k(m)), mo.map((m) => 0.018 * k(m)));
    this.totalSet = new ArrowSet(sc, this.mats.total, mo.map((m) => 0.0019 * k(m)), mo.map((m) => 0.016 * k(m)));
    this.weldSet = new ArrowSet(sc, this.mats.weld, mo.map((m) => 0.0019 * k(m)), mo.map((m) => 0.016 * k(m)));
    this.discs = new THREE.InstancedMesh(new THREE.CircleGeometry(1, 32), this.mats.disc, R.length);
    this.ticks = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), this.mats.thrust, R.length);
    for (const m of [this.discs, this.ticks]) { m.frustumCulled = false; m.instanceMatrix.setUsage(THREE.DynamicDrawUsage); sc.add(m); }
    for (let i = 0; i < R.length; i++) this.discs.setColorAt(i, _c.set(1, 1, 1));
    const oct = mo.map((m) => new THREE.EdgesGeometry(new THREE.OctahedronGeometry(0.013 * k(m))).attributes.position.array);
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(oct.reduce((a, x) => a + x.length, 0)), 3));
    this.targets = new THREE.LineSegments(g, this.mats.target); this.targets.frustumCulled = false; this.targets.visible = false;
    this.targetShape = oct; sc.add(this.targets);
  }

  makeSmoke() {
    const r = this.run;
    if (!r.blocks.smoke || !r.man.smoke?.on) return;
    const n = r.blocks.smoke.size / 5, g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * n), 3));
    g.setAttribute("speed", new THREE.BufferAttribute(new Float32Array(n), 1));
    g.setAttribute("age", new THREE.BufferAttribute(new Float32Array(n), 1));
    this.smokeMat = new THREE.ShaderMaterial({
      vertexShader: SMOKE_VERT, fragmentShader: SMOKE_FRAG, transparent: true, depthWrite: false,
      uniforms: { uSize: { value: 0.007 }, uScale: { value: 600 }, uLife: { value: r.man.smoke.life_s },
        uVmax: { value: S.vmax }, uRamp: { value: null }, uOpacity: { value: 0.6 } },
    });
    this.smoke = new THREE.Points(g, this.smokeMat); this.smoke.frustumCulled = false; this.smokeN = n;
    // streaks: each tracer's path over the last STREAK_FRAMES frames, fading to its tail (length = speed x time)
    const sg = new THREE.BufferGeometry(), end = new Float32Array(2 * n);
    for (let i = 0; i < n; i++) end[2 * i + 1] = 1;
    sg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * n), 3));
    sg.setAttribute("speed", new THREE.BufferAttribute(new Float32Array(2 * n), 1));
    sg.setAttribute("age", new THREE.BufferAttribute(new Float32Array(2 * n), 1));
    sg.setAttribute("end", new THREE.BufferAttribute(end, 1));
    this.streakMat = new THREE.ShaderMaterial({ vertexShader: STREAK_VERT, fragmentShader: STREAK_FRAG, transparent: true,
      depthWrite: false, uniforms: this.smokeMat.uniforms });
    this.streaks = new THREE.LineSegments(sg, this.streakMat); this.streaks.frustumCulled = false;
    this.smoke.renderOrder = this.streaks.renderOrder = 3;
    this.scene.add(this.smoke, this.streaks);
  }

  makeBonds() {
    const w = this.run.man.welds || [];
    if (!w.length || !this.run.blocks.weld) return;
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * w.length), 3));
    g.setAttribute("color", new THREE.BufferAttribute(new Float32Array(6 * w.length), 3));
    this.bonds = new THREE.LineSegments(g, this.mats.bond); this.bonds.frustumCulled = false; this.bonds.visible = false;
    this.scene.add(this.bonds);
  }

  strainScale() {
    // mm at the top of the strain colours: the 98th percentile once the pairs have settled (the snap
    // itself closes up to snap_gap and would dominate), rounded up to 1, 2 or 5 x 10^k.
    const r = this.run, vals = [];
    if (!r.man.welds?.length || !r.blocks.weld) return 1;
    for (let k = 0; k < r.K; k++) for (const v of block(r, "weld", k)) if (isFinite(v)) vals.push(v);
    if (!vals.length) return 1;
    vals.sort((a, b) => a - b);
    const v = Math.max(vals[Math.floor(0.98 * (vals.length - 1))], 0.05), e = 10 ** Math.floor(Math.log10(v));
    return [1, 2, 5, 10].map((m) => +(m * e).toPrecision(2)).find((x) => x >= v);
  }

  applyTheme(th) {
    this.th = th;
    const m = this.mats;
    m.body.color.set(th.body); m.thrust.color.set(th.thrust); m.aero.color.set(th.accent); m.rforce.color.set(th.rforce);
    m.total.color.set(th.total); m.weld.color.set(th.weldForce); m.ghost.color.set(th.ink); m.target.color.set(th.target);
    m.minor.color.set(th.grid); m.major.color.set(th.gridMajor); this.hemi.intensity = th.dark ? 1.3 : 1.7;
    this.cageCol = new THREE.Color(th.cage); this.focusCol = new THREE.Color(th.focus);
    this.stressCols = [new THREE.Color(th.stress0), new THREE.Color(th.stress1)];
    this.rpmCols = th.rpm.map((c) => new THREE.Color(c));
    this.lastCol = [];
    if (this.smoke) {
      this.smokeMat.uniforms.uRamp.value = S.rampTex;
      this.smokeMat.blending = this.streakMat.blending = th.dark ? THREE.AdditiveBlending : THREE.NormalBlending;
      this.streakMat.needsUpdate = true;
      this.smokeMat.uniforms.uOpacity.value = th.dark ? 0.75 : 0.85;
      this.smokeMat.needsUpdate = true;
    }
    if (this.flow) this.flow.applyTheme(th);
  }

  pose(i, s, name, pos, quat) {               // module i at sample s, interpolated
    const r = this.run, d = r.data, A = base(r, name, s.k0) + 7 * i, B = base(r, name, s.k1) + 7 * i, a = s.a;
    pos.set(d[A] + a * (d[B] - d[A]), d[A + 1] + a * (d[B + 1] - d[A + 1]), d[A + 2] + a * (d[B + 2] - d[A + 2]));
    quat.set(d[A + 3], d[A + 4], d[A + 5], d[A + 6]).slerp(_q2.set(d[B + 3], d[B + 4], d[B + 5], d[B + 6]), a);
  }

  centre(t, out) {
    const s = at(this.run, t, _s);
    out.set(0, 0, 0);
    for (let i = 0; i < this.run.n; i++) { this.pose(i, s, "pose", _w, _q); out.add(_w); }
    return out.divideScalar(Math.max(this.run.n, 1));
  }

  strainColour(v, out) { return out.copy(this.stressCols[0]).lerp(this.stressCols[1], clamp(v / this.strainMax, 0, 1)); }
  rpmColour(ratio, out) {
    const x = clamp((ratio - 1) / SPEED_SPAN, -1, 1), [lo, mid, hi] = this.rpmCols;
    return x < 0 ? out.copy(mid).lerp(lo, -x) : out.copy(mid).lerp(hi, x);
  }

  update(t, on) {
    const r = this.run, m = r.man, s = at(r, t, (this.s ??= { k0: 0, k1: 0, a: 0 })), d = r.data, B = r.blocks;
    const hasW = !!(m.welds?.length && B.weld), strainOn = on.has("strain") && hasW;
    const ms = this.modStrain.fill(-1);
    if (hasW) {
      const W = base(r, "weld", s.k1);
      m.welds.forEach((w, j) => { const v = d[W + j]; if (isFinite(v)) { ms[w.i] = Math.max(ms[w.i], v); ms[w.j] = Math.max(ms[w.j], v); } });
    }
    const pos = this.tmpPos ??= new THREE.Vector3(), quat = this.tmpQuat ??= new THREE.Quaternion();
    const pe = this.tmpPe ??= new THREE.Vector3(), qe = this.tmpQe ??= new THREE.Quaternion(), axis = this.tmpAxis ??= new THREE.Vector3();
    const bodies = on.has("bodies"), thrustOn = on.has("thrust") && B.thrust, speedOn = on.has("speed") && B.omega && B.thrust;
    const rfOn = on.has("rforce") && B.rotor_force, airOn = on.has("air") && B.aero, totOn = on.has("total") && B.total;
    const weldOn = on.has("weld") && B.bushing, tgtOn = on.has("target") && B.target, estOn = on.has("est") && B.est;
    const A0 = m.arrows.thrust_m_at_hover;
    this.mats.disc.opacity = speedOn ? 0.62 : 0.16;
    this.discs.visible = bodies; this.ticks.visible = this.thrustSet.visible = !!thrustOn;
    this.rforceSet.visible = !!rfOn; this.aeroSet.visible = !!airOn; this.totalSet.visible = !!totOn; this.weldSet.visible = !!weldOn;
    this.targets.visible = !!tgtOn;
    const TP = this.targets.geometry.attributes.position.array;
    let tp = 0;
    this.modules.forEach((mo, i) => {
      this.pose(i, s, "pose", pos, quat);
      mo.group.position.copy(pos); mo.group.quaternion.copy(quat);
      mo.group.visible = bodies;
      _m2.compose(pos, quat, _one);
      const k = mo.mod.scale ?? 1, L0 = A0 * k, Th = mo.mod.hover_thrust_n, Wt = mo.mod.weight_n;
      axis.copy(ZUP).applyQuaternion(quat);
      mo.rot.forEach((rt, j) => {
        const ri = mo.r0 + j;
        if (bodies) {
          this.discs.setMatrixAt(ri, _m.multiplyMatrices(_m2, rt.disc));
          if (speedOn && isFinite(this.hoverOmega[i])) this.rpmColour(lerp1(r, "omega", s, 4 * i + j) / this.hoverOmega[i], _c);
          else _c.set(this.th.ink2);
          this.discs.setColorAt(ri, _c);
        }
        _v.copy(rt.base).applyQuaternion(quat).add(pos);              // rotor hub, world
        if (thrustOn) {
          const T = lerp1(r, "thrust", s, 4 * i + j);
          if (T > 1e-6) { this.thrustSet.set(ri, _v, axis, (L0 * T) / Th); this.ticks.setMatrixAt(ri, _m.multiplyMatrices(_m2, rt.tick)); }
          else { this.thrustSet.hide(ri); this.ticks.setMatrixAt(ri, ZERO); }
        }
        if (rfOn) {
          lerpVec(r, "rotor_force", s, 12 * i + 3 * j, _u);
          const par = _u.dot(axis); _w.copy(axis).multiplyScalar(par); _u.sub(_w).multiplyScalar(INPLANE_GAIN).add(_w);   // in-plane x gain
          const len = _u.length();
          if (len > 1e-9) this.rforceSet.set(ri, _v, _u.divideScalar(len), (L0 * len) / Th); else this.rforceSet.hide(ri);
        }
      });
      if (airOn) {
        lerpVec(r, "aero", s, 3 * i, _u); const frac = _u.length() / Wt;
        if (frac > 1e-4) this.aeroSet.set(i, pos, _u.normalize(), (m.arrows.aero_m_per_10pct_weight * frac) / 0.1); else this.aeroSet.hide(i);
      }
      if (totOn) { lerpVec(r, "total", s, 3 * i, _u); const f = _u.length(); if (f > 1e-9) this.totalSet.set(i, pos, _u.normalize(), (L0 * f) / Th); else this.totalSet.hide(i); }
      if (weldOn) { lerpVec(r, "bushing", s, 3 * i, _u); const f = _u.length(); if (f > 1e-9) this.weldSet.set(i, pos, _u.normalize(), (L0 * f) / Th); else this.weldSet.hide(i); }
      if (tgtOn) {
        lerpVec(r, "target", s, 3 * i, _u);
        const sh = this.targetShape[i];
        for (let e = 0; e < sh.length; e += 3) { TP[tp++] = sh[e] + _u.x; TP[tp++] = sh[e + 1] + _u.y; TP[tp++] = sh[e + 2] + _u.z; }
      }
      const h = Math.max(pos.z, 0), rad = 2.4 * mo.radius * (1 + 0.8 * h);
      mo.shadow.visible = bodies;
      mo.shadow.position.set(pos.x, pos.y, 0.0008); mo.shadow.scale.set(rad, rad, 1);
      mo.shadow.material.opacity = (this.th.dark ? 0.75 : 0.45) / (1 + 1.5 * h);
      if (mo.ghost) {
        mo.ghost.visible = !!estOn;
        if (estOn) {
          this.pose(i, s, "est", pe, qe);
          mo.ghost.position.copy(pos).addScaledVector(pe.sub(pos), GHOST_GAIN);
          const dq = _q.copy(quat).invert().multiply(qe), sgn = dq.w < 0 ? -1 : 1, ang = 2 * Math.acos(clamp(sgn * dq.w, -1, 1));
          mo.ghost.quaternion.copy(quat);
          if (ang > 1e-9) mo.ghost.quaternion.multiply(_q2.setFromAxisAngle(_w.set(sgn * dq.x, sgn * dq.y, sgn * dq.z).normalize(), Math.min(GHOST_GAIN * ang, Math.PI)));
        }
      }
      if (mo.rods && bodies) {
        const focused = S.focus === i;
        const c = focused ? this.focusCol : strainOn ? this.strainColour(Math.max(ms[i], 0), _c) : this.cageCol;
        const key = c.getHex();
        if (this.lastCol[i] !== key) {
          for (let j = 0; j < mo.rods.count; j++) mo.rods.setColorAt(j, c);
          mo.rods.instanceColor.needsUpdate = true; this.lastCol[i] = key;
        }
      }
    });
    if (bodies) { this.discs.instanceMatrix.needsUpdate = true; this.discs.instanceColor.needsUpdate = true; }
    if (thrustOn) this.ticks.instanceMatrix.needsUpdate = true;
    if (tgtOn) this.targets.geometry.attributes.position.needsUpdate = true;
    for (const a of [this.thrustSet, this.rforceSet, this.aeroSet, this.totalSet, this.weldSet]) a.commit();
    if (this.bonds) {
      this.bonds.visible = strainOn;
      if (strainOn) {
        const P = this.bonds.geometry.attributes.position.array, C = this.bonds.geometry.attributes.color.array, W = base(r, "weld", s.k1);
        m.welds.forEach((w, j) => {
          this.pose(w.i, s, "pose", pe, quat); this.pose(w.j, s, "pose", pos, quat);
          P[6 * j] = pe.x; P[6 * j + 1] = pe.y; P[6 * j + 2] = pe.z; P[6 * j + 3] = pos.x; P[6 * j + 4] = pos.y; P[6 * j + 5] = pos.z;
          const v = d[W + j], live = isFinite(v);
          if (live) this.strainColour(v, _c);
          for (let e = 0; e < 2; e++) { C[6 * j + 3 * e] = live ? _c.r : 0; C[6 * j + 3 * e + 1] = live ? _c.g : 0; C[6 * j + 3 * e + 2] = live ? _c.b : 0; }
        });
        this.bonds.geometry.attributes.position.needsUpdate = this.bonds.geometry.attributes.color.needsUpdate = true;
      }
    }
    if (this.smoke) { this.smoke.visible = this.streaks.visible = on.has("smoke"); if (on.has("smoke")) this.updateSmoke(s); }
    if (this.flow) this.flow.update(s, on);
  }

  updateSmoke(s) {
    const r = this.run, d = r.data, oA = base(r, "smoke", s.k0), oB = base(r, "smoke", s.k1), at_ = this.smoke.geometry.attributes;
    const P = at_.position.array, V = at_.speed.array, G = at_.age.array, a = s.a;
    const st = this.streaks.geometry.attributes, SP = st.position.array, SV = st.speed.array, SG = st.age.array;
    for (let i = 0; i < this.smokeN; i++) {
      const A = oA + 5 * i, B = oB + 5 * i, aLive = d[A] === d[A], bLive = d[B] === d[B];   // NaN rows are empty slots
      let X = -1, f = -1;
      if (aLive && bLive && d[B + 4] >= d[A + 4]) f = a;                       // the same tracer in both frames
      else if (bLive && (a >= 0.5 || !aLive)) X = B;
      else if (aLive && a < 0.5) X = A;
      if (f < 0 && X < 0) { G[i] = SG[2 * i] = SG[2 * i + 1] = -1; continue; }
      for (let k = 0; k < 3; k++) P[3 * i + k] = f >= 0 ? d[A + k] + f * (d[B + k] - d[A + k]) : d[X + k];
      V[i] = f >= 0 ? d[A + 3] + f * (d[B + 3] - d[A + 3]) : d[X + 3];
      G[i] = f >= 0 ? d[A + 4] + f * (d[B + 4] - d[A + 4]) : d[X + 4];
      const back = f >= 0 ? Math.min(STREAK_FRAMES, G[i] * r.rate) : 0;      // frames of path behind the head
      for (let k = 0; k < 3; k++) {
        SP[6 * i + 3 + k] = P[3 * i + k];
        SP[6 * i + k] = P[3 * i + k] - back * (f >= 0 ? d[B + k] - d[A + k] : 0);
      }
      SV[2 * i] = SV[2 * i + 1] = V[i]; SG[2 * i] = SG[2 * i + 1] = G[i];
    }
    at_.position.needsUpdate = at_.speed.needsUpdate = at_.age.needsUpdate = true;
    st.position.needsUpdate = st.speed.needsUpdate = st.age.needsUpdate = true;
  }

  pickModule(ray, t) {                        // nearest module whose pick sphere the ray hits -> index or -1
    const s = at(this.run, t, _s), sph = new THREE.Sphere(), hit = new THREE.Vector3();
    let best = -1, bestD = Infinity;
    this.modules.forEach((mo, i) => {
      this.pose(i, s, "pose", sph.center, _q); sph.radius = mo.pick;
      if (ray.intersectSphere(sph, hit)) { const dd = hit.distanceTo(ray.origin); if (dd < bestD) { bestD = dd; best = i; } }
    });
    return best;
  }
}

// ------------------------------------------------------------------ renderer and camera
let renderer, camera, controls, offset = null, camAnim = null;
const dirFrom = (az, el) => new THREE.Vector3(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el));
const D = THREE.MathUtils.degToRad;
const PRESETS = { follow: () => dirFrom(D(-118), D(24)), orbit: () => dirFrom(D(-118), D(24)),
  side: () => dirFrom(D(-90), D(6)), top: () => dirFrom(D(-90), D(88)) };
const targets = [];

function initRenderer() {
  renderer = new THREE.WebGLRenderer({ canvas: $("canvas"), antialias: true, alpha: true, preserveDrawingBuffer: VIDEO });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setScissorTest(true);
  camera = new THREE.PerspectiveCamera(34, 1, 0.01, 200);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = !REDUCED && !VIDEO; controls.dampingFactor = 0.12;
  controls.maxPolarAngle = D(89); controls.minDistance = 0.15; controls.maxDistance = 40;
  controls.addEventListener("change", () => { S.dirty = true; });
  controls.addEventListener("start", () => { camAnim = null; if (S.cam === "orbit") setCam("follow", false, true); });
  new ResizeObserver(resize).observe($("view"));
}

function frameDistance() {
  let R = 0.35;
  for (const v of S.views) { const s = v.bounds.getSize(new THREE.Vector3()); R = Math.max(R, 0.5 * Math.hypot(s.x, s.y), 0.4 * s.z); }
  const fit = R / Math.tan(D(camera.fov / 2)) / Math.min(1, camera.aspect);
  return clamp(1.0 * fit + 0.25, 0.8, 30);
}

function setCam(name, animate = true, keep = false) {
  S.cam = name;
  for (const b of document.querySelectorAll(".cams button")) b.setAttribute("aria-pressed", String(b.dataset.cam === name));
  if (!keep) {
    const to = PRESETS[name]().multiplyScalar(frameDistance());
    if (!animate || REDUCED || VIDEO || !offset) { offset = to; camAnim = null; }
    else camAnim = { from: offset.clone(), to, t0: performance.now(), dur: 450 };
  }
  S.orbit = { t: S.t, offset: (camAnim ? camAnim.to : offset).clone() };
  S.dirty = true;
}

function resize() {
  const el = $("view"), w = el.clientWidth, h = el.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / Math.max(S.views.length, 1) / h; camera.updateProjectionMatrix();
  for (const c of S.charts) c.resize();
  S.dirty = true;
}

const _orb = new THREE.Vector3();
function currentOffset() {
  if (camAnim) {
    const f = clamp((performance.now() - camAnim.t0) / camAnim.dur, 0, 1), e = 1 - (1 - f) ** 3;
    const len = THREE.MathUtils.lerp(camAnim.from.length(), camAnim.to.length(), e);
    offset = camAnim.from.clone().normalize().lerp(camAnim.to.clone().normalize(), e).setLength(len);
    if (f >= 1) { camAnim = null; S.orbit = { t: S.t, offset: offset.clone() }; }
    S.dirty = true;
    return offset;
  }
  if (S.cam === "orbit" && !REDUCED) return _orb.copy(S.orbit.offset).applyAxisAngle(ZUP, ORBIT_RATE * (S.t - S.orbit.t));
  return offset;
}

function viewTargets() {
  S.views.forEach((v, i) => { const c = (targets[i] ??= new THREE.Vector3()); v.centre(S.t, c); c.z = Math.max(c.z, 0.3); });
  return targets;
}

function render() {
  const el = $("view"), w = el.clientWidth, h = el.clientHeight, n = S.views.length;
  const tg = viewTargets();
  if (!camAnim && S.cam !== "orbit") offset = (offset ?? new THREE.Vector3()).copy(camera.position).sub(controls.target);   // keep the user's orbit
  const off = currentOffset();
  S.views.forEach((v, i) => {
    v.update(S.t, S.on);
    camera.position.copy(tg[i]).add(off); camera.lookAt(tg[i]);
    renderer.setViewport((i * w) / n, 0, w / n, h); renderer.setScissor((i * w) / n, 0, w / n, h);
    if (v.smoke) v.smokeMat.uniforms.uScale.value = (renderer.getPixelRatio() * h) / (2 * Math.tan(D(camera.fov / 2)));
    renderer.render(v.scene, camera);
  });
  controls.target.copy(tg[0]); camera.position.copy(tg[0]).add(off); camera.lookAt(tg[0]);
}

function pick(ev) {                             // click on a module: focus the plots on it; elsewhere: all modules
  const el = $("view"), rect = el.getBoundingClientRect(), n = S.views.length;
  const x = ev.clientX - rect.left, y = ev.clientY - rect.top, w = rect.width / n, i = clamp(Math.floor(x / w), 0, n - 1);
  const tg = viewTargets(), off = currentOffset();
  camera.position.copy(tg[i]).add(off); camera.lookAt(tg[i]); camera.updateMatrixWorld();
  const ray = new THREE.Raycaster();
  ray.setFromCamera(new THREE.Vector2(((x - i * w) / w) * 2 - 1, -(y / rect.height) * 2 + 1), camera);
  const hit = S.views[i].pickModule(ray.ray, S.t);
  setFocus(hit >= 0 ? hit : null);
}

// ------------------------------------------------------------------ layer panel
function catalog() {
  // rows: every layer some run recorded (manifest order), then those only skipped; the views each can show
  const rows = [], byName = {};
  const row = (name) => (byName[name] ??= rows[rows.push({ name, label: LABELS[name] ?? cap(name), units: {}, notes: [], runs: [], skipped: [] }) - 1]);
  S.runs.forEach((r, ri) => {
    for (const [name, L] of Object.entries(r.man.layers || {})) {
      const x = row(name); x.label = L.label || x.label; Object.assign(x.units, L.units || {}); x.runs.push(ri);
      if (L.note) x.notes.push(L.note);
    }
  });
  S.runs.forEach((r, ri) => { for (const [name, why] of Object.entries(r.man.layers_skipped || {})) row(name).skipped.push({ run: ri, why }); });
  const known = Object.keys(VIEWS), rank = (x) => (known.includes(x.name) ? known.indexOf(x.name) : known.length);
  rows.sort((a, b) => rank(a) - rank(b));                  // one order for every run (unknown layers last, as found)
  for (const x of rows) {
    x.views = (VIEWS[x.name] || []).filter((v) => S.runs.some((r) => runHas(r, v)));
    x.enabled = x.runs.length > 0 && x.views.length > 0;
    const u = [];
    for (const s of Object.values(x.units)) for (const m of String(s).matchAll(/m\/s\^2|m\/s|rad\/s|krpm|mm|\bN\b|\bV\b|\bA\b|\bm\b|\bs\b/g)) {
      const t = m[0].replace("^2", "²"); if (!u.includes(t)) u.push(t);
    }
    x.unitText = u.join(", ");
  }
  return rows;
}
function initLayers() {
  const avail = Object.keys(VIEW_OF).filter(offered);
  let on;
  if (params.has("layers")) {
    on = new Set();
    for (let tok of params.get("layers").split(",").map((s) => s.trim()).filter(Boolean)) {
      const neg = tok.startsWith("-"); if (neg) tok = tok.slice(1);
      const keys = tok === "default" ? DEFAULT_ON : tok === "all" ? avail : VIEWS[tok] ? VIEWS[tok].map((v) => v.key) : VIEW_OF[tok] ? [tok] : [];
      for (const k of keys) neg ? on.delete(k) : on.add(k);
    }
  } else on = new Set(DEFAULT_ON);
  for (const [p, keys] of Object.entries(LEGACY)) if (params.has(p)) for (const k of keys) params.get(p) === "1" ? on.add(k) : on.delete(k);
  S.on = new Set([...on].filter((k) => avail.includes(k) && !VIEW_OF[k].plots));
  // plot panels: plots= list, else the classic four; layers=sensors/power add their panels
  const plotsAvail = Object.keys(PANELS).filter((k) => PANELS[k].avail());
  S.plots = [...new Set((params.has("plots") ? params.get("plots").split(",").map((k) => PLOT_ALIAS[k] ?? k) : DEFAULT_PLOTS))].filter((k) => plotsAvail.includes(k));
  for (const k of on) if (VIEW_OF[k]?.plots) for (const p of VIEW_OF[k].plots) if (plotsAvail.includes(p) && !S.plots.includes(p)) S.plots.push(p);
}
const viewOn = (v) => (v.plots ? v.plots.some((p) => S.plots.includes(p)) : S.on.has(v.key));
function setView(key, state) {
  const v = VIEW_OF[key];
  if (v.plots) {
    for (const p of v.plots) {
      const i = S.plots.indexOf(p);
      if (state && i < 0 && PANELS[p].avail()) S.plots.push(p); else if (!state && i >= 0) S.plots.splice(i, 1);
    }
    buildCharts();
  } else state ? S.on.add(key) : S.on.delete(key);
}
function toggleLayer(name) {
  const x = S.catalog.find((r) => r.name === name);
  if (!x || !x.enabled) return;
  const any = x.views.some(viewOn);
  if (any) for (const v of x.views) setView(v.key, false);
  else { const def = x.views.filter((v) => DEFAULT_ON.includes(v.key)); for (const v of def.length ? def : x.views.slice(0, 1)) setView(v.key, true); }
  changed();
}
function changed() { buildLayers(); writeUrl(); S.dirty = true; }
function writeUrl() {
  if (VIDEO) return;
  params.set("layers", [...S.on, ...Object.keys(VIEW_OF).filter((k) => VIEW_OF[k].plots && viewOn(VIEW_OF[k]))].join(",") || "none");
  params.set("plots", S.plots.join(","));
  params.delete("smoke"); params.delete("forces"); params.delete("ghost"); params.delete("stress");
  history.replaceState(null, "", `${location.pathname}?${params.toString().replaceAll("%2C", ",").replaceAll("%2F", "/")}`);
}

const glyph = {
  arrow: (cls, tick) => `<svg class="glyph" viewBox="0 0 28 12" aria-hidden="true"><path d="M2 6h18" class="${cls}"/><path d="M18 2.5 25 6l-7 3.5z" class="${cls}-head"/>${tick ? `<path d="M14 2v8" class="${cls}"/>` : ""}</svg>`,
  line: (cls) => `<svg class="glyph" viewBox="0 0 28 12" aria-hidden="true"><path d="M2 6h24" class="${cls}"/></svg>`,
  diamond: () => `<svg class="glyph" viewBox="0 0 28 12" aria-hidden="true"><path d="M14 1.5 18.5 6 14 10.5 9.5 6z" class="target"/></svg>`,
  cage: () => `<svg class="glyph" viewBox="0 0 28 12" aria-hidden="true"><path d="M5 10.5 14 1.5l9 9z" class="cage"/></svg>`,
  plot: () => `<svg class="glyph" viewBox="0 0 28 12" aria-hidden="true"><path d="M2 9l6-4 5 3 6-6 7 4" class="plot"/></svg>`,
};
function ramp(cls, ticks) { return `<div class="ramp-block"><span class="ramp ${cls}"></span><span class="ramp-ticks">${ticks.map((t) => `<span>${t}</span>`).join("")}</span></div>`; }
function legendFor(key) {
  const a = S.runs[0].man.arrows, ideal = S.runs.every((r) => r.man.realism === "ideal"), cm = (m) => Math.round(100 * m);
  const thr = `${cm(a.thrust_m_at_hover)} cm per hover thrust (W/4)`;
  switch (key) {
    case "bodies": return null;
    case "target": return [glyph.diamond(), "Position setpoint of each module"];
    case "est": return [glyph.line("ghost"), `Onboard estimate (EKF); offset from the truth ×${GHOST_GAIN}`];
    case "thrust": return [glyph.arrow("thrust", true), `Thrust, ${cm(a.thrust_m_at_hover)} cm at hover (tick)`];
    case "speed": return [null, "Disc tint: rotor speed vs hover", ramp("rpm", [`−${100 * SPEED_SPAN} %`, "hover", `+${100 * SPEED_SPAN} %`])];
    case "rforce": return [glyph.arrow("rforce"), `Rotor force, thrust scale; in-plane part ×${INPLANE_GAIN}`];
    case "air": return [glyph.arrow("aero"), `${ideal ? "Downwash (simulator model)" : "Air beyond isolated rotors"}, ${cm(a.aero_m_per_10pct_weight)} cm per 10 % weight`];
    case "total": return [glyph.arrow("total"), `Total force, thrust scale (${4 * cm(a.thrust_m_at_hover)} cm at hover)`];
    case "weld": return [glyph.arrow("weld"), "Weld connector force, thrust scale"];
    case "smoke": return [null, `Tracers coloured by air speed${S.runs.some((r) => r.man.smoke?.flow === "jet") ? " (stand-alone rotor jets)" : ""}`];
    case "slice": return null;
    case "ground": return null;
    case "arrows": return [glyph.arrow("flowarrow"), "In-plane air direction"];
    case "strain": return [null, "", ramp("stress", ["0", `${Math.max(...S.views.map((v) => v.strainMax))} mm off the slot`])];
    case "sensors": return [glyph.plot(), "Gyro and accelerometer, in the plots"];
    case "power": return [glyph.plot(), "Battery voltage, in the plots"];
    default: return [null, ""];
  }
}
function buildLayers() {
  S.catalog = catalog();
  const { out } = airTicks(), airRamp = ramp("air", out.map((v, i) => (i === out.length - 1 ? `${v} m/s` : `${v}`)));
  const anyFlow = ["slice", "ground"].some((k) => S.on.has(k));
  $("layer-list").innerHTML = S.catalog.map((x) => {
    const on = x.views.some(viewOn), note = [...x.notes, ...x.skipped.map((s) => (S.runs.length > 1 ? `${runLabels(S.runs)[s.run]}: ` : "") + s.why)].join("; ");
    const tip = x.enabled ? (x.runs.length < S.runs.length && S.runs.length > 1 ? `Recorded in ${x.runs.map((i) => runLabels(S.runs)[i]).join(", ")} only. ` : "") + note
      : note || "Not recorded in this replay";
    const head = `<button type="button" class="layer-switch" data-layer="${x.name}" aria-pressed="${on}" ${x.enabled ? "" : "disabled"}
      title="${esc(tip)}"><span class="dot"></span><span class="layer-name">${esc(x.label)}</span><span class="layer-units">${esc(x.unitText)}</span></button>`;
    const chips = x.enabled && on && x.views.length > 1 ? `<div class="chips">${x.views.map((v) =>
      `<button type="button" class="chip" data-view="${v.key}" aria-pressed="${viewOn(v)}">${v.label}</button>`).join("")}</div>` : "";
    const legends = x.enabled ? x.views.filter((v) => viewOn(v) && legendFor(v.key)).map((v) => {
      const [g, text, extra] = legendFor(v.key);
      return `<div class="legend-line">${g ?? ""}${text ? `<span${g ? "" : ' class="span"'}>${text}</span>` : ""}${extra ?? ""}</div>`;
    }).join("") + (x.name === "flow" && anyFlow ? `<div class="legend-line"><span class="span">Air speed${S.on.has("slice") ? ", vertical slice through the centroid" : ""}</span>${airRamp}</div>` : x.name === "smoke" && on && !anyFlow ? `<div class="legend-line">${airRamp}</div>` : "") : "";
    return `<div class="layer-row" data-on="${on}" data-enabled="${x.enabled}">${head}${chips}${legends ? `<div class="legend">${legends}</div>` : ""}</div>`;
  }).join("");
}

// ------------------------------------------------------------------ plots
// Each panel returns its lines per run, for all modules (focus null) or one module, computed from the frames (so old
// and new replays plot the same way). A line: {label, values (one per frame, null = no data), style, read}. Styles:
// solid (the quantity), dashed (its reference: a target, a prediction), faint (two faint lines = a min-max band, the
// first carries the label), limit (a constant bound). `read`: the line the header reads out. Every panel has an
// `about` text (the i button): what is plotted, how it is computed, how to read it.
const perFrame = (r, fn) => { const out = new Array(r.K); for (let k = 0; k < r.K; k++) { const v = fn(k); out[k] = v == null || !isFinite(v) ? null : v; } return out; };
const norm3 = (r, name, k, j) => { const o = base(r, name, k) + j, d = r.data; return Math.hypot(d[o], d[o + 1], d[o + 2]); };
const dist3 = (r, a, sa, b, sb, k, i) => { const d = r.data, p = base(r, a, k) + sa * i, q = base(r, b, k) + sb * i; return Math.hypot(d[p] - d[q], d[p + 1] - d[q + 1], d[p + 2] - d[q + 2]); };
const modules = (r, f) => (f == null || f >= r.n ? [...Array(r.n).keys()] : [f]);
const groupsOf = (r) => (r.man.missions?.length ? r.man.missions : [{ name: "all modules", ids: [...Array(r.n).keys()] }]);
function reduce(r, f, perModule) {        // [max, mean] over the modules (or the focused one) -> two per-frame arrays
  const ids = modules(r, f);
  const vals = ids.map((i) => perFrame(r, (k) => perModule(k, i)));
  const red = (op) => perFrame(r, (k) => { let acc = op === "max" ? -Infinity : 0, n = 0; for (const v of vals) if (v[k] != null) { acc = op === "max" ? Math.max(acc, v[k]) : acc + v[k]; n++; } return n ? (op === "max" ? acc : acc / n) : null; });
  return [red("max"), red("mean")];
}
function rotorStats(r, f, name) {          // [max, min, mean] over the rotors of the modules
  const ids = modules(r, f);
  const st = (op) => perFrame(r, (k) => {
    const o = base(r, name, k), d = r.data; let acc = op === "min" ? Infinity : op === "max" ? -Infinity : 0, n = 0;
    for (const i of ids) for (let j = 0; j < 4; j++) { const v = d[o + 4 * i + j]; if (!isFinite(v)) continue; acc = op === "min" ? Math.min(acc, v) : op === "max" ? Math.max(acc, v) : acc + v; n++; }
    return n ? (op === "mean" ? acc / n : acc) : null;
  });
  return [st("max"), st("min"), st("mean")];
}
function comError(r, k, ids, axis) {       // cm, |mass-weighted centre - mass-weighted setpoint|: all axes, or z only
  let m = 0, ex = 0, ey = 0, ez = 0; const d = r.data;
  for (const i of ids) {
    const w = r.man.modules[i]?.mass_kg ?? 1, p = base(r, "pose", k) + 7 * i, q = base(r, "target", k) + 3 * i;
    ex += w * (d[p] - d[q]); ey += w * (d[p + 1] - d[q + 1]); ez += w * (d[p + 2] - d[q + 2]); m += w;
  }
  return (100 * (axis === "z" ? Math.abs(ez) : Math.hypot(ex, ey, ez))) / m;
}
function speed(r, k, i) {                  // m/s, |velocity| of module i from the poses, central difference
  const a = Math.max(k - 1, 0), b = Math.min(k + 1, r.K - 1);
  return b > a ? (r.rate * dist3k(r, b, a, i)) / (b - a) : 0;
}
function dist3k(r, k1, k2, i) { const d = r.data, p = base(r, "pose", k1) + 7 * i, q = base(r, "pose", k2) + 7 * i; return Math.hypot(d[p] - d[q], d[p + 1] - d[q + 1], d[p + 2] - d[q + 2]); }
function positioning(r) {                  // the estimator's external fix: {source, hz, latency_s} (manifest fields)
  const f = r.man.fields || {}, src = f.positioning ?? "mocap";
  if (src === "none") return { source: "none" };
  const words = Array.isArray(f.sensor_effects) ? f.sensor_effects : f.sensor_effects?.split(/[\s,]+/);
  const latencyOn = words ? words.includes("all") || words.includes("pos_latency")
    || (words[0]?.startsWith("-") && !words.includes("-pos_latency")) : f.positioning_latency !== false;
  const late = latencyOn ? f[`${src}_latency`] : 0;
  return { source: src, hz: f[`${src}_hz`], latency: late ?? null };
}
const LOG_FLOOR = 1e-3;                    // log panels: values below this (in the panel's unit) sit on the floor
const LOG_DECADES = 4;                     // log panels: decades shown below the top one
const anyRun = (b) => () => S.runs.some((r) => b.every((x) => r.blocks[x]));
const focusable = (b) => (r) => b.every((x) => r.blocks[x]);
const SOURCE = { mocap: "motion capture", lighthouse: "Lighthouse", uwb: "UWB" };
const PANELS = {
  height: { title: "Height", unit: "m", digits: 3, avail: () => true, focus: focusable(["pose", "target"]),
    about: "Height of the mass-weighted centre of each assembly (one line per mission) and of its setpoint. With a module in focus: that module's body origin and its own setpoint.",
    series: (r, f) => f == null
      ? groupsOf(r).flatMap((g, n) => {
        const w = g.ids.map((i) => r.man.modules[i]?.mass_kg ?? 1), m = w.reduce((a, b) => a + b, 0);
        const z = (name, s) => perFrame(r, (k) => g.ids.reduce((a, i, j) => a + w[j] * r.data[base(r, name, k) + s * i + 2], 0) / m);
        return [{ label: n ? null : "centre", values: z("pose", 7), style: "solid", read: n === 0 }, { label: n ? null : "setpoint", values: z("target", 3), style: "dashed" }];
      })
      : [{ label: "module", values: perFrame(r, (k) => r.data[base(r, "pose", k) + 7 * f + 2]), style: "solid", read: true },
        { label: "setpoint", values: perFrame(r, (k) => r.data[base(r, "target", k) + 3 * f + 2]), style: "dashed" }] },
  error: { title: "Tracking error", unit: "cm", digits: 2, log: true, avail: () => true, focus: focusable(["pose", "target"]),
    about: "How far the structure is from where the controller is sending it: |centre − setpoint| of the mass-weighted centre, the worst mission when several fly; dashed: the vertical part alone. Log scale, so millimetre hover errors and a 20 cm upset are both readable. With a module in focus: that module against its own slot setpoint. The setpoint moves along the mission, so a step in it (a new target) shows as a spike that the controller then closes.",
    series: (r, f) => {
      const per = (axis) => f == null
        ? perFrame(r, (k) => Math.max(...groupsOf(r).map((g) => comError(r, k, g.ids, axis))))
        : perFrame(r, (k) => comError(r, k, [f], axis));
      return [{ label: "total", values: per("xyz"), style: "solid", read: true }, { label: "vertical", values: per("z"), style: "dashed" }];
    } },
  esterr: { title: "Estimate error", unit: "cm", digits: 2, log: true, avail: anyRun(["est"]), focus: focusable(["est"]),
    about: (r) => {
      const p = positioning(r);
      if (p.source === "none") return "|onboard estimate − true position|, worst module. positioning: none, so the estimator integrates the IMU with no external fix: the error grows without bound (dead reckoning).";
      const late = p.latency ? `${(1000 * p.latency).toFixed(0)} ms` : "no";
      return `|onboard estimate − true position|, worst module at each instant. The estimator fuses an external ${SOURCE[p.source] ?? p.source} position fix${p.hz ? ` at ${p.hz} Hz` : ""} with ${late} latency, as if it were current (the Crazyflie firmware does the same). So the error cannot accumulate: every fix pulls the estimate back to the truth. What remains is mostly lag: a fix that is ${late} old places a moving module where it was, so the estimate trails by about speed × latency (dashed, for the same module). The error rises while modules fly fast and falls when they slow down; that is the lag shrinking, not drift being undone. ${p.source === "lighthouse" ? "Lighthouse adds a slowly varying calibration bias (lighthouse_bias), which stays as an offset. " : ""}Set positioning: none to see unbounded drift.`;
    },
    series: (r, f) => {
      if (!r.blocks.est) return [];
      const ids = modules(r, f), p = positioning(r), err = [], lag = [];
      for (let k = 0; k < r.K; k++) {
        let e = -1, at = -1;
        for (const i of ids) { const x = dist3(r, "pose", 7, "est", 7, k, i); if (isFinite(x) && x > e) { e = x; at = i; } }
        err.push(at < 0 ? null : 100 * e);
        lag.push(at < 0 || !p.latency ? null : 100 * speed(r, k, at) * p.latency);
      }
      return [{ label: f == null ? "worst module" : "this module", values: err, style: "solid", read: true },
        ...(p.latency ? [{ label: "speed × latency", values: lag, style: "dashed" }] : [])];
    } },
  rotor: { title: "Rotor speed", unit: "krpm", digits: 1, avail: anyRun(["cmd"]), focus: focusable(["cmd"]),
    about: "Rotor speed over all rotors of all modules (or of the focused module): the mean, and the band from the slowest to the fastest rotor. Dashed: the mean command, when the motor model is on (the actual speed lags it). A band that touches the rotor limit means a rotor is saturated and the controller has no authority left on that axis.",
    series: (r, f) => {
      const act = r.blocks.omega ? "omega" : "cmd", [mx, mn, mean] = rotorStats(r, f, act);
      const out = [{ label: "slowest to fastest", values: mx, style: "faint" }, { values: mn, style: "faint" }, { label: "mean", values: mean, style: "solid", read: true }];
      if (act === "omega" && r.blocks.cmd) out.push({ label: "command", values: rotorStats(r, f, "cmd")[2], style: "dashed" });
      const lim = Math.max(...modules(r, f).map((i) => r.man.modules[i]?.max_rpm ?? NaN));
      if (isFinite(lim)) out.push({ label: "limit", values: perFrame(r, () => lim / 1000), style: "limit" });
      return out;
    } },
  air: { title: "Air's force", unit: "% of weight", short: "%", digits: 1, zero: true, avail: anyRun(["aero"]), focus: focusable(["aero"]),
    about: "The air's force on a module beyond its own rotors' thrust in still air (downwash from neighbours, ground effect, drag, wind), as a percentage of the module's weight: the largest over modules, and the mean. 10 % means the air pushes with a tenth of the module's weight, which its controller must cancel.",
    series: (r, f) => {
      const [mx, mean] = reduce(r, f, (k, i) => (100 * norm3(r, "aero", k, 3 * i)) / r.man.modules[i].weight_n);
      return [{ label: f == null ? "largest" : "this module", values: mx, style: "solid", read: true }, ...(f == null ? [{ label: "mean", values: mean, style: "dashed" }] : [])];
    } },
  strain: { title: "Weld strain", unit: "mm", digits: 2, zero: true, avail: () => S.runs.some((r) => r.blocks.weld && r.man.welds?.length), focus: focusable(["weld"]),
    about: "How far each docked pair sits from its designed slot offset (mm), from its snap on: the largest weld and the mean. Rigid engine welds stay near 0; compliant connectors stretch under load.",
    series: (r, f) => {
      if (!r.blocks.weld || !r.man.welds?.length) return [];
      const js = r.man.welds.map((w, j) => (f == null || w.i === f || w.j === f ? j : -1)).filter((j) => j >= 0), d = r.data;
      const mx = perFrame(r, (k) => { let v = -Infinity; for (const j of js) { const x = d[base(r, "weld", k) + j]; if (isFinite(x)) v = Math.max(v, x); } return v; });
      const mean = perFrame(r, (k) => { let v = 0, n = 0; for (const j of js) { const x = d[base(r, "weld", k) + j]; if (isFinite(x)) { v += x; n++; } } return n ? v / n : null; });
      return [{ label: "largest weld", values: mx, style: "solid", read: true }, { label: "mean", values: mean, style: "dashed" }];
    } },
  vbat: { title: "Battery", unit: "V", digits: 2, avail: anyRun(["vbat"]), focus: focusable(["vbat"]),
    about: "Battery terminal voltage: the lowest module and the mean. It sags under current (internal resistance) and falls as the charge drains.",
    series: (r, f) => {
      if (!r.blocks.vbat) return [];
      const ids = modules(r, f), d = r.data;
      const mn = perFrame(r, (k) => { let v = Infinity; for (const i of ids) { const x = d[base(r, "vbat", k) + i]; if (isFinite(x)) v = Math.min(v, x); } return v; });
      const mean = perFrame(r, (k) => { let v = 0, n = 0; for (const i of ids) { const x = d[base(r, "vbat", k) + i]; if (isFinite(x)) { v += x; n++; } } return n ? v / n : null; });
      return [{ label: f == null ? "lowest module" : "this module", values: mn, style: "solid", read: true }, ...(f == null ? [{ label: "mean", values: mean, style: "dashed" }] : [])];
    } },
  gyro: { title: "Gyro |ω|", unit: "rad/s", digits: 2, zero: true, avail: anyRun(["gyro"]), focus: focusable(["gyro"]),
    about: "Magnitude of the body rates the IMU reports (noise, bias and filtering included): the largest module and the mean.",
    series: (r, f) => { if (!r.blocks.gyro) return []; const [mx, mean] = reduce(r, f, (k, i) => norm3(r, "gyro", k, 3 * i)); return [{ label: f == null ? "largest" : "this module", values: mx, style: "solid", read: true }, ...(f == null ? [{ label: "mean", values: mean, style: "dashed" }] : [])]; } },
  acc: { title: "Accelerometer |a|", unit: "m/s²", digits: 2, avail: anyRun(["acc"]), focus: focusable(["acc"]),
    about: "Magnitude of the specific force the IMU reports (about 9.81 m/s² in hover): the largest module and the mean.",
    series: (r, f) => { if (!r.blocks.acc) return []; const [mx, mean] = reduce(r, f, (k, i) => norm3(r, "acc", k, 3 * i)); return [{ label: f == null ? "largest" : "this module", values: mx, style: "solid", read: true }, ...(f == null ? [{ label: "mean", values: mean, style: "dashed" }] : [])]; } },
};
const PLOT_ALIAS = { rpm: "rotor" };       // old ?plots= names
const DEFAULT_PLOTS = ["height", "error", "esterr", "rotor", "air"];
function panelSeries(key, r) {
  const P = PANELS[key], f = S.focus != null && S.focus < r.n && P.focus(r) ? S.focus : null, ck = `${key}:${f}`;
  if (!r.cache.has(ck)) r.cache.set(ck, P.series(r, f));
  return r.cache.get(ck);
}
const DASH = { solid: undefined, dashed: [5, 4], faint: undefined, limit: [2, 3] };
function rgba(hex, a) { const c = new THREE.Color(hex); return `rgba(${c.r * 255 | 0},${c.g * 255 | 0},${c.b * 255 | 0},${a})`; }
function keySvg(style, colour) {
  if (style === "faint") return `<svg viewBox="0 0 16 8" aria-hidden="true"><rect y="1" width="16" height="6" rx="1.5" style="fill:${colour};opacity:.3"/></svg>`;
  const dash = { solid: "none", dashed: "4 3", limit: "2 2.5" }[style];
  return `<svg viewBox="0 0 16 8" aria-hidden="true"><path d="M0 4h16" style="stroke:${colour};stroke-dasharray:${dash};opacity:${style === "limit" ? 0.7 : 1}"/></svg>`;
}
const strokeOf = (s, c, th) => (s.style === "faint" ? rgba(c, 0.45) : s.style === "limit" ? th.ink3 : s.style === "dashed" ? rgba(c, 0.8) : c);
const sync = uPlot.sync("replay");

class Chart {
  constructor(key, root) {
    this.key = key; this.panel = PANELS[key];
    this.log = !!this.panel.log;
    this.el = Object.assign(document.createElement("section"), { className: "chart" });
    this.el.innerHTML = `<div class="chart-head"><h3 class="chart-title">${this.panel.title} <span class="chart-unit">${this.panel.unit}</span></h3>
      <span class="chart-when"></span>
      <span class="chart-tools">${this.panel.log ? `<button type="button" class="chart-tool" data-act="log" title="Logarithmic or linear axis">log</button>` : ""}
      <button type="button" class="chart-tool" data-act="about" aria-expanded="false" title="What this plot shows">i</button></span></div>
      <p class="chart-about" hidden></p><div class="chart-key"></div><div class="chart-body"></div>`;
    root.appendChild(this.el);
    this.when = this.el.querySelector(".chart-when"); this.body = this.el.querySelector(".chart-body");
    this.keyEl = this.el.querySelector(".chart-key"); this.aboutEl = this.el.querySelector(".chart-about");
    this.el.querySelector(".chart-tools").addEventListener("click", (e) => {
      const b = e.target.closest("button"); if (!b) return;
      if (b.dataset.act === "log") { this.log = !this.log; this.build(); }
      if (b.dataset.act === "about") { const open = this.aboutEl.hidden; this.aboutEl.hidden = !open; b.setAttribute("aria-expanded", String(open)); }
    });
    this.hover = null;
    this.ro = new ResizeObserver(() => this.resize());           // the about text, the panel or the window changed size
    this.ro.observe(this.body);
  }

  build() {
    const th = S.theme, cols = [th.runA, th.runB], P = this.panel;
    const about = typeof P.about === "function" ? P.about(S.runs[0]) : P.about;
    this.aboutEl.textContent = about;
    this.el.querySelector('[data-act="log"]')?.setAttribute("aria-pressed", String(this.log));
    const per = S.runs.map((r) => panelSeries(this.key, r));
    const floor = (v) => (v == null ? null : Math.max(v, LOG_FLOOR));
    const tables = S.runs.map((r, i) => [perFrame(r, (k) => k / r.rate), ...per[i].map((s) => (this.log ? s.values.map(floor) : s.values))]);
    const data = tables.length === 1 ? tables[0] : uPlot.join(tables);
    this.lines = [];                                   // [{run, spec, col}] in uPlot series order
    const series = [{}], bands = [];
    let b = 1;
    per.forEach((list, ri) => {
      list.forEach((s, j) => {
        series.push({ stroke: strokeOf(s, cols[ri], th), width: s.style === "solid" ? 2 : s.style === "limit" ? 1 : 1.25,
          dash: DASH[s.style], points: { show: false }, spanGaps: true });
        this.lines.push({ run: ri, spec: s, col: b + j });
        if (s.style === "faint" && list[j + 1]?.style === "faint") bands.push({ series: [b + j, b + j + 1], fill: rgba(cols[ri], 0.14) });
      });
      b += list.length;
    });
    this.buildKey(per, cols);
    const axis = { stroke: th.ink3, grid: { stroke: th.line, width: 1 }, ticks: { show: false }, font: `11px ${th.font}`, gap: 3 };
    const yAxis = { ...axis, size: 44, values: (u, v) => v.map((x) => (x == null ? "" : this.log ? logTick(x) : +x.toPrecision(4))),
      ...(this.log ? { splits: (u, i, lo, hi) => decades(lo, hi) } : {}) };
    if (this.plot) this.plot.destroy();
    this.plot = new uPlot({
      width: Math.max(this.body.clientWidth, 100), height: Math.max(this.body.clientHeight, 50),
      legend: { show: false }, padding: [14, 10, 0, 0], bands,
      cursor: { show: !VIDEO, x: true, y: false, drag: { x: false, y: false, setScale: false },
        sync: { key: sync.key, setSeries: false } },
      scales: { x: { time: false, range: [0, S.T] },
        y: this.log ? { distr: 3, log: 10, range: (u, lo, hi) => logRange(lo, hi) } : { range: (u, lo, hi) => yRange(lo, hi, P.zero) } },
      axes: [{ ...axis, size: 20, values: (u, v) => v.map((x) => `${+x.toPrecision(4)} s`) }, yAxis],
      series, hooks: { drawClear: [(u) => drawPhases(u)], ready: [(u) => this.attach(u)],
        setCursor: [(u) => { const i = u.cursor.idx; this.hover = i == null || u.cursor.left < 0 ? null : u.data[0][i]; this.update(S.t, true); }] },
    }, data, this.body);
    this._last = null;
    this.update(S.t, true);
  }

  buildKey(per, cols) {
    // one entry per labelled line of the first run that has the panel's data; a value per run when two are shown
    const proto = per.find((l) => l.length) ?? [];
    this.keys = proto.map((s, j) => (s.label ? { j, s } : null)).filter(Boolean);
    this.keyEl.innerHTML = this.keys.map(({ s }) => `<span class="key">${keySvg(s.style, s.style === "limit" ? S.theme.ink3 : cols[0])}<span class="key-label">${esc(s.label)}</span><span class="key-val"></span></span>`).join("");
    this.keyVals = [...this.keyEl.querySelectorAll(".key-val")];
  }

  attach(u) {
    this.playhead = Object.assign(document.createElement("div"), { className: "chart-playhead" });
    this.playhead.style.cssText = `position:absolute;top:0;bottom:0;width:0;border-left:1.5px solid ${S.theme.ink};pointer-events:none`;
    u.over.appendChild(this.playhead);
    dragSeek(u.over, (x, w) => setTime(u.posToVal(clamp(x, 0, w), "x")));
  }

  resize() { if (this.plot) this.plot.setSize({ width: Math.max(this.body.clientWidth, 100), height: Math.max(this.body.clientHeight, 50) }); }
  destroy() { this.ro.disconnect(); if (this.plot) this.plot.destroy(); this.el.remove(); }

  update(t, force = false) {
    if (!this.plot || !this.playhead) return;
    this.playhead.style.left = `${this.plot.valToPos(t, "x")}px`;
    const at = this.hover ?? t, P = this.panel, two = S.runs.length > 1, cols = [S.theme.runA, S.theme.runB];
    const val = (r, s) => s.values[Math.round(clamp(at * r.rate, 0, s.values.length - 1))];
    const parts = this.keys.map(({ j }) => S.runs.map((r, ri) => {
      const s = panelSeries(this.key, r)[j];
      if (!s) return "";
      const v = fmt(val(r, s), P.digits);
      return two ? `<i class="dot" style="background:${cols[ri]}"></i>${v}` : v;
    }).join(" "));
    const when = `${this.hover != null ? "at" : ""} ${at.toFixed(2)} s`;
    const sig = parts.join("|") + when;
    if (sig === this._last && !force) return;
    this._last = sig;
    parts.forEach((h, i) => { this.keyVals[i].innerHTML = `${h}<small>${P.short ?? P.unit}</small>`; });
    this.when.textContent = when;
    this.when.dataset.hover = String(this.hover != null);
  }
}
function logTick(x) { const e = Math.round(Math.log10(x)); return Math.abs(Math.log10(x) - e) < 1e-6 ? (e >= 0 ? String(10 ** e) : (10 ** e).toFixed(-e)) : ""; }
function logRange(lo, hi) {               // whole decades, at most LOG_DECADES of them (deeper dips run off the bottom)
  if (lo == null || hi == null || !isFinite(lo) || !isFinite(hi)) return [LOG_FLOOR, 1];
  const top = Math.ceil(Math.log10(Math.max(hi, LOG_FLOOR * 10)) - 1e-9);
  return [10 ** Math.max(Math.floor(Math.log10(Math.max(lo, LOG_FLOOR))), top - LOG_DECADES), 10 ** top];
}
function decades(lo, hi) { const out = []; for (let e = Math.round(Math.log10(lo)); e <= Math.round(Math.log10(hi)); e++) out.push(10 ** e); return out; }
function yRange(lo, hi, zero) {
  if (lo == null || hi == null || !isFinite(lo) || !isFinite(hi)) return [0, 1];
  if (zero) lo = Math.min(lo, 0);
  if (hi - lo < 1e-9) hi = lo + (Math.abs(lo) || 1) * 0.1;
  const pad = 0.08 * (hi - lo);
  return [zero && lo >= 0 ? 0 : lo - pad, hi + pad];
}
function drawPhases(u) {                   // phase bands (alternate shading, named when wide enough) and labelled events
  const ctx = u.ctx, { left, top, width, height } = u.bbox, px = devicePixelRatio || 1, th = S.theme;
  ctx.save();
  ctx.beginPath(); ctx.rect(left, top - 14 * px, width, height + 14 * px); ctx.clip();
  ctx.font = `${10.5 * px}px ${th.font}`; ctx.textBaseline = "top";
  S.runs[0].man.phases.filter((p) => p.mission === 0).forEach((p, i) => {
    const x0 = u.valToPos(p.t0, "x", true), x1 = u.valToPos(p.t1 ?? S.T, "x", true);
    if (i % 2) { ctx.fillStyle = th.phase; ctx.fillRect(x0, top, x1 - x0, height); }
    const name = cap(p.phase);
    if (x1 - x0 > ctx.measureText(name).width + 8 * px) { ctx.fillStyle = th.ink3; ctx.fillText(name, x0 + 4 * px, top - 12 * px); }
  });
  ctx.setLineDash([3 * px, 3 * px]); ctx.lineWidth = px;
  S.runs.forEach((r, ri) => r.man.events.forEach((e) => {
    const x = Math.round(u.valToPos(e.t, "x", true)) + 0.5;
    ctx.strokeStyle = S.runs.length > 1 ? [th.runA, th.runB][ri] : th.ink2;
    ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, top + height); ctx.stroke();
  }));
  ctx.restore();
}
function dragSeek(el, seek) {
  el.style.cursor = "pointer";
  el.addEventListener("pointerdown", (e) => {
    el.setPointerCapture(e.pointerId);
    const go = (ev) => { const r = el.getBoundingClientRect(); seek(ev.clientX - r.left, r.width); };
    go(e); el.addEventListener("pointermove", go);
    el.addEventListener("pointerup", () => el.removeEventListener("pointermove", go), { once: true });
  });
}
function buildCharts() {
  for (const c of S.charts) c.destroy();
  S.charts = S.plots.map((k) => new Chart(k, $("chart-list")));
  $("charts").dataset.count = String(S.charts.length);
  $("plots-count").textContent = `${S.charts.length}`;
  buildPlotsMenu();
  requestAnimationFrame(() => { for (const c of S.charts) c.build(); });
}
function buildPlotsMenu() {
  $("plots-menu").innerHTML = Object.entries(PANELS).filter(([, P]) => P.avail()).map(([k, P]) =>
    `<label class="plot-opt"><input type="checkbox" data-plot="${k}" ${S.plots.includes(k) ? "checked" : ""}><span>${P.title}</span><span class="plot-unit">${P.unit}</span></label>`).join("");
}
function setFocus(i) {
  S.focus = i;
  const any = i != null && S.runs.some((r) => i < r.n);
  $("focus-label").textContent = any ? `Module ${i}` : "All modules";
  $("focus").dataset.on = String(any);
  $("focus-clear").hidden = !any;
  for (const v of S.views) v.lastCol = [];
  for (const c of S.charts) c.build();
  S.dirty = true;
}

// ------------------------------------------------------------------ header, timeline
function buildHeader() {
  const r0 = S.runs[0], f = r0.man.fields || {}, labels = runLabels(S.runs), cols = [S.theme.runA, S.theme.runB];
  $("title").textContent = r0.man.title;
  document.title = `${r0.man.title}: replay`;
  const items = [["Simulator", { mujoco: "MuJoCo", pybullet: "PyBullet" }[r0.man.sim] ?? r0.man.sim]];
  if (S.runs.length === 1) {
    items.push(["Realism", r0.man.realism]);
    // replays before the field schema v2 (2026-12-07) name the models aero_fidelity and dock_model
    const air = f.aero ?? f.aero_fidelity, structure = f.structure ?? { weld: "rigid" }[f.dock_model] ?? f.dock_model;
    if (air) items.push(["Air", air]);
    if (structure) items.push(["Structure", structure]);
    if (r0.man.realism === "full" || f.sensing === "onboard" || f.actuators === "crazyflie") items.push(["Seed", f.seed ?? "drawn"]);
  }
  items.push(["Modules", r0.n]);
  if (S.runs.length > 1 && S.runs[1].man.sim !== r0.man.sim) items.shift();
  $("meta").innerHTML = items.map(([k, v]) => `<div><dt>${k}</dt><dd>${esc(v)}</dd></div>`).join("");
  $("runs").innerHTML = "";
  $("view-labels").innerHTML = S.runs.map((r, i) => `<div class="view-label">${S.runs.length > 1
    ? `<span class="run-name"><i class="swatch" style="background:${cols[i]}"></i>${esc(labels[i])}</span>` : ""}<span class="phase" data-run="${i}"></span></div>`).join("");
}

function buildTimeline() {
  const tl = $("timeline"), cols = [S.theme.runA, S.theme.runB];
  tl.setAttribute("aria-valuemax", S.T.toFixed(2));
  $("phases").innerHTML = S.runs[0].man.phases.filter((p) => p.mission === 0).map((p) => {
    const x0 = (100 * p.t0) / S.T, x1 = (100 * (p.t1 ?? S.T)) / S.T;
    return `<div class="phase-seg" style="left:${x0}%;width:${x1 - x0}%">${x1 - x0 > 6 ? cap(p.phase) : ""}</div>`;
  }).join("");
  const ev = [];                                            // one label for the same event at about the same time in both runs
  for (const e of S.runs.flatMap((r, i) => r.man.events.map((x) => ({ ...x, run: i })))) {
    const twin = ev.find((x) => x.label === e.label && Math.abs(x.t - e.t) < 0.02 * S.T);
    if (twin) twin.run = -1; else ev.push(e);
  }
  $("events").innerHTML = ev.map((e) => `<div class="event" style="left:${(100 * e.t) / S.T}%${S.runs.length > 1 && e.run >= 0 ? `;border-color:${cols[e.run]}` : ""}"><span>${cap(e.label)}</span></div>`).join("");
}

function phaseAt(run, t) {
  const ps = run.man.phases.filter((p) => p.mission === 0);
  const p = ps.find((x) => t >= x.t0 && t < (x.t1 ?? Infinity)) ?? ps[ps.length - 1];
  return p ? cap(p.phase) : "";
}

function updateChrome() {
  $("clock").textContent = `${S.t.toFixed(2)} s`;
  $("playhead").style.left = `${(100 * S.t) / S.T}%`;
  const tl = $("timeline");
  tl.setAttribute("aria-valuenow", S.t.toFixed(2)); tl.setAttribute("aria-valuetext", `${S.t.toFixed(2)} seconds`);
  for (const el of document.querySelectorAll(".view-label .phase")) {
    const html = `<b>${phaseAt(S.runs[+el.dataset.run], S.t)}</b>`;
    if (el.innerHTML !== html) el.innerHTML = html;
  }
  for (const c of S.charts) c.update(S.t);
}

// ------------------------------------------------------------------ clock and input
function setTime(t) { S.t = clamp(t, 0, S.T); S.dirty = true; }
function setPlaying(p) {
  if (p && S.t >= S.T - 1e-6) S.t = 0;
  S.playing = p; app.dataset.playing = String(p);
  $("play").setAttribute("aria-label", p ? "Pause" : "Play");
}
function setSpeed(v) {
  S.speed = v;
  for (const b of document.querySelectorAll(".speed button")) b.setAttribute("aria-checked", String(+b.dataset.speed === v));
}
function setPanel(open) {
  $("layers").dataset.open = String(open);
  $("layers-btn").setAttribute("aria-expanded", String(open));
}
function setPlotsMenu(open) {
  $("plots-menu").hidden = !open;
  $("plots-btn").setAttribute("aria-expanded", String(open));
}
let last = null;
function loop(now) {
  if (S.playing) {
    S.t += (last == null ? 0 : Math.min((now - last) / 1000, 0.1)) * S.speed;
    if (S.t >= S.T) { S.t = S.T; setPlaying(false); }
    S.dirty = true;
  }
  last = now;
  if (controls.update()) S.dirty = true;
  if (S.dirty || camAnim) { S.dirty = false; render(); updateChrome(); }
  requestAnimationFrame(loop);
}
function wire() {
  $("play").addEventListener("click", () => setPlaying(!S.playing));
  $("theme").addEventListener("click", toggleTheme);
  for (const b of document.querySelectorAll(".speed button")) b.addEventListener("click", () => setSpeed(+b.dataset.speed));
  for (const b of document.querySelectorAll(".cams button")) b.addEventListener("click", () => setCam(b.dataset.cam));
  $("layers-btn").addEventListener("click", () => setPanel($("layers").dataset.open !== "true"));
  $("layer-list").addEventListener("click", (e) => {
    const sw = e.target.closest(".layer-switch"), chip = e.target.closest(".chip");
    if (sw && !sw.disabled) toggleLayer(sw.dataset.layer);
    if (chip) { setView(chip.dataset.view, !viewOn(VIEW_OF[chip.dataset.view])); changed(); }
  });
  $("plots-btn").addEventListener("click", (e) => { e.stopPropagation(); setPlotsMenu($("plots-menu").hidden); });
  $("plots-menu").addEventListener("change", (e) => {
    const k = e.target.dataset.plot; if (!k) return;
    const i = S.plots.indexOf(k);
    if (e.target.checked && i < 0) S.plots.push(k); else if (!e.target.checked && i >= 0) S.plots.splice(i, 1);
    S.plots.sort((a, b) => Object.keys(PANELS).indexOf(a) - Object.keys(PANELS).indexOf(b));
    buildCharts(); buildLayers(); writeUrl();
  });
  document.addEventListener("click", (e) => { if (!$("plots-menu").hidden && !e.target.closest(".charts-head")) setPlotsMenu(false); });
  $("focus-clear").addEventListener("click", () => setFocus(null));
  const cv = $("canvas"); let down = null;
  cv.addEventListener("pointerdown", (e) => { down = { x: e.clientX, y: e.clientY, t: performance.now() }; });
  cv.addEventListener("pointerup", (e) => {
    if (down && Math.hypot(e.clientX - down.x, e.clientY - down.y) < 5 && performance.now() - down.t < 500) pick(e);
    down = null;
  });
  dragSeek($("timeline"), (x, w) => setTime((S.T * clamp(x, 0, w)) / w));
  addEventListener("keydown", (e) => {
    if (e.target.closest?.("button, input") && (e.key === " " || e.key === "Enter")) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    const step = e.shiftKey ? 1 : 1 / S.runs[0].rate;
    const act = { " ": () => setPlaying(!S.playing), ArrowLeft: () => setTime(S.t - step), ArrowRight: () => setTime(S.t + step),
      Home: () => setTime(0), End: () => setTime(S.T), 1: () => setCam("follow"), 2: () => setCam("orbit"), 3: () => setCam("side"), 4: () => setCam("top"),
      l: () => setPanel($("layers").dataset.open !== "true"), L: () => setPanel($("layers").dataset.open !== "true"),
      p: () => setPlotsMenu($("plots-menu").hidden), P: () => setPlotsMenu($("plots-menu").hidden),
      c: () => setCharts(app.dataset.charts === "false"), C: () => setCharts(app.dataset.charts === "false"),
      Escape: () => { if (!$("plots-menu").hidden) setPlotsMenu(false); else setFocus(null); } }[e.key];
    if (act) { e.preventDefault(); act(); }
  });
}

const CHARTS_KEY = "replay-charts";
function setCharts(show) {
  app.dataset.charts = show ? "true" : "false";
  if (!show) setPlotsMenu(false);
  try { localStorage.setItem(CHARTS_KEY, show ? "1" : "0"); } catch { /* storage off */ }
  resize();
  if (show) requestAnimationFrame(() => { for (const c of S.charts) c.build(); });   // they had no size while hidden
  $("charts-toggle").setAttribute("aria-pressed", String(show));
}

// ------------------------------------------------------------------ start
async function main() {
  initTheme();
  if (VIDEO) app.dataset.video = "true";
  // ?charts=0: 3-D view only (videos); else the viewer's last choice (close with × or C, reopen with Plots or C)
  let shown = null;
  try { shown = localStorage.getItem(CHARTS_KEY); } catch { /* storage off */ }
  if (params.get("charts") === "0" || (!params.has("charts") && shown === "0")) app.dataset.charts = "false";
  $("charts-toggle").setAttribute("aria-pressed", String(app.dataset.charts !== "false"));
  $("charts-toggle").addEventListener("click", () => setCharts(app.dataset.charts === "false"));
  if (params.has("r")) { $("back").hidden = false; }
  try { S.runs = await loadRuns(); } catch (err) {
    app.dataset.state = "error";
    $("status").textContent = `Could not load the replay (${err.message}). Record one with --output_folder (every run records layers by default), then run task: replay.`;
    throw err;
  }
  $("status").textContent = "Preparing the scene";
  S.T = Math.max(...S.runs.map((r) => r.duration));
  S.vmax = Math.max(1e-6, ...S.runs.flatMap((r) => [r.man.flow?.speed_max, r.man.smoke?.on ? r.man.smoke.speed_max : null].filter((x) => x > 0)));
  if (S.vmax < 1e-3) S.vmax = 1;
  initRenderer();
  initLayers();
  S.theme = readTheme(); S.rampTex = rampTexture(S.theme.smoke);
  S.views = S.runs.map((r) => new RunView(r));
  for (const v of S.views) v.applyTheme(S.theme);
  if (params.has("focus")) S.focus = +params.get("focus");
  buildHeader(); buildLayers(); buildTimeline();
  if (params.has("r") && S.runs.length === 1) {
    $("to-sim").href = `simulate.html?run=${encodeURIComponent(S.runs[0].id)}`; $("to-sim").hidden = false;
    $("del-run").hidden = false;
    $("del-run").addEventListener("click", async () => {
      if (!confirm(`Delete "${document.title.replace(/: replay$/, "")}"?\n\nIts folder moves to .trash in the results folder and leaves the gallery. Move it back to restore it.`)) return;
      const r = await fetch("api/runs/delete", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ id: S.runs[0].id }) });
      const out = await r.json().catch(() => ({}));
      if (r.ok) location.href = "./"; else alert(`Not deleted: ${out.error ?? `HTTP ${r.status}`}`);
    });
  }
  // the panel starts open, except side by side or on a narrow screen (L or ?panel=1 opens it)
  setPanel(params.has("panel") ? params.get("panel") === "1" : VIDEO || (S.runs.length === 1 && innerWidth >= 700));
  document.body.offsetHeight;                     // apply the initial states before transitions turn on
  app.dataset.state = "ready";
  wire(); resize();
  buildCharts(); setFocus(S.focus);
  if (params.has("t")) S.t = clamp(+params.get("t"), 0, S.T);
  if (params.has("speed")) setSpeed(+params.get("speed"));
  setCam(PRESETS[S.cam] ? S.cam : "follow", false);
  const c0 = S.views[0].centre(S.t, new THREE.Vector3()); c0.z = Math.max(c0.z, 0.3);
  controls.target.copy(c0); camera.position.copy(c0).add(offset);
  render(); updateChrome();
  window.replay = {
    duration: S.T, ready: false,
    layers: () => [...S.on], plots: () => [...S.plots],
    // video capture: set the clock, draw, resolve once the frame is on screen
    seek: (t) => { S.t = clamp(t, 0, S.T); render(); updateChrome(); return new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r))); },
    // performance check: playback at 60 fps for `frames` frames -> ms per frame of the scene update (JS: poses,
    // arrows, smoke, flow textures), of the whole render call (update + WebGL submit) and between frames (rAF)
    bench: (frames = 120) => new Promise((res) => {
      const t0 = S.t, out = { update: 0, render: 0, frame: [] };
      let prev = null, i = 0;
      const step = (now) => {
        if (prev != null) out.frame.push(now - prev);
        prev = now; S.t = (t0 + i / 60) % S.T;
        const a = performance.now(); for (const v of S.views) v.update(S.t, S.on);
        const b = performance.now(); render(); updateChrome();
        out.update += b - a; out.render += performance.now() - b;
        if (++i < frames) requestAnimationFrame(step);
        else {
          const f = out.frame.sort((x, y) => x - y);
          res({ calls: renderer.info.render.calls, triangles: renderer.info.render.triangles, update_ms: out.update / frames, render_ms: out.render / frames, frame_ms_median: f[f.length >> 1], frame_ms_p95: f[Math.floor(0.95 * f.length)] });
        }
      };
      requestAnimationFrame(step);
    }),
  };
  if (!VIDEO) { if (params.get("play") === "1") setPlaying(true); requestAnimationFrame(loop); }
  await document.fonts.ready;
  resize(); for (const c of S.charts) c.build();
  render(); updateChrome();
  window.replay.ready = true;
}
main();
