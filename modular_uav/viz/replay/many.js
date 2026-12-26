// Many flights of one scenario, laid over each other (task: batch, recorded by viz/many.py). Every flight is a ghost in a colour
// of its own. On paper the colours multiply, on the dark page they add up: where the flights agree they make ink or white light,
// and one that leaves shows its colour. Pick one and it comes to the front; from there it opens alone, or next to a second one.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { $, api, cap, esc, initBar, initTheme, ONLINE, params, PAUSE, phaseName, PHYSICS, PLAY, replaceUrl, unit, unpacked, visit } from "./shared.js";
import { BODY, ROD, rodMatrices, spectrum as hueOf, tone as oklch } from "./exposures.js";
import { flightSound, sound } from "./sound.js";

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim(), clamp = (x, a, b) => Math.min(Math.max(x, a), b), D = THREE.MathUtils.degToRad;
const REDUCED = matchMedia("(prefers-reduced-motion: reduce)").matches, dark = () => document.documentElement.dataset.theme === "dark";
const S = { t: 0, T: 0, speed: 1, playing: false, picked: [], which: params.get("which") ?? "all", colour: params.get("colour") ?? "own", drawn: new Set((params.get("drawn") ?? "cages").split(",")), dirty: true, cam: "follow", hover: null,
  on: new Set(), count: +(params.get("n") ?? 32), by: params.get("by") ?? "even" };        // on: the flights that are drawn, `count` of them, chosen `by` this, or by hand (own)
const app = $("app"), url = `g/${params.get("r")}/`;

// ------------------------------------------------------------------ the recording
let man, poses, series, F, N, K, mid, wide;                 // poses: int16, K x F x N x 8; series: float32, measures x F x K; mid: m, K x F x 3
async function load() {
  const [m, bin] = await Promise.all([fetch(`${url}flights.json`), ONLINE ? unpacked(`${url}flights.bin`) : fetch(`${url}flights.bin`)]);
  if (!m.ok || bin.ok === false) throw new Error(`there are no flights in ${params.get("r")}`);
  man = await m.json(); const data = ONLINE ? bin : await bin.arrayBuffer();
  F = man.flights.length; N = man.n; K = man.frames;
  const size = K * F * N * 8; poses = new Int16Array(data, 0, size); series = new Float32Array(data.slice(size * 2));
  mid = new Float32Array(K * F * 3); wide = new Float32Array(K); const far = new Float32Array(F);
  for (let k = 0; k < K; k++) {
    for (let f = 0; f < F; f++) {
      const o = (k * F + f) * N * 8, c = (k * F + f) * 3; let x = 0, y = 0, z = 0, r = 0;
      for (let i = 0; i < N; i++) { x += poses[o + 8 * i]; y += poses[o + 8 * i + 1]; z += poses[o + 8 * i + 2]; }
      x /= N; y /= N; z /= N;
      for (let i = 0; i < N; i++) r = Math.max(r, Math.hypot(poses[o + 8 * i] - x, poses[o + 8 * i + 1] - y, poses[o + 8 * i + 2] - z));
      mid[c] = x * man.step_m; mid[c + 1] = y * man.step_m; mid[c + 2] = z * man.step_m; far[f] = r * man.step_m;
    }
    wide[k] = Float32Array.from(far).sort()[F >> 1];                                        // m, how far a typical flight reaches from its middle
  }
  S.T = Math.max(...man.flights.map((x) => x.over));
  man.flights.forEach((x, f) => {                                                             // what a colour can say about a flight
    const end = Math.min(K, Math.ceil(x.over * man.rate_hz)), most = (m) => { let v = 0; for (let k = 0; k < end; k++) v = Math.max(v, series[(m * F + f) * K + k]); return v; };
    x.i = f; x.off = most(1); x.tilt = most(2); x.odd = 0;
  });
  for (let m = 0; m < 4; m++) for (let k = 0; k < K; k += 4) {                               // how unlike the others a flight is: its distance from the median, in widths of the middle half
    const v = man.flights.filter((x) => k <= x.over * man.rate_hz).map((x) => [series[(m * F + x.i) * K + k], x]).filter(([y]) => isFinite(y)), s = v.map(([y]) => y).sort((a, b) => a - b), n = s.length; if (n < 4) break;
    const middle = s[n >> 1], width = s[(3 * n) >> 2] - s[n >> 2] + 0.02 * Math.abs(middle) + 1e-3; for (const [y, x] of v) x.odd += Math.min(Math.abs(y - middle) / width, 20) / (v.length ? K : 1);
  }
}

// ------------------------------------------------------------------ what tells the flights apart: their seed, or a setting (man.vary, config/vary.py)
const V = () => man.vary, valueOf = (x) => ([x.value].flat().join(", ")).replaceAll("_", " "), kinds = () => [...new Set(man.flights.map(valueOf))];           // the words it takes, when it is not a number
const nameOf = (f) => { const x = man.flights[f]; return !V() ? `Seed ${x.seed}` : `${valueOf(x)}${V().unit ? ` ${V().unit}` : ""}${V().steps ? "" : V().chance ? `, seed ${x.seed}` : ""}`; };
const low = (s) => s.replace(/^S(?=eed)/, "s"), label = (s) => (/^[A-Z]{2}/.test(s) ? s : s.replace(/^./, (c) => c.toLowerCase())), idOf = (x) => (V() ? x.i : x.seed);
const placed = (x) => (F < 2 ? 0 : V() && !V().steps ? kinds().indexOf(valueOf(x)) / kinds().length : x.i / (F - 1));                    // 0 to 1 over the spectrum

// ------------------------------------------------------------------ colours, and which flights are shown
const tone = (h, C = 0.17) => oklch(dark() ? 0.74 : 0.6, C, h), rgb = (c) => `rgb(${c.join(" ")})`, spectrum = (x) => hueOf(x), heat = (x) => tone(240 - 215 * x);
const COLOURS = {
  own: { name: "Each its own", of: (x) => spectrum(placed(x)), key: () => (!V() ? ["by seed, over the whole spectrum", man.flights[0].seed, man.flights[F - 1].seed, spectrum]
    : V().steps ? [`${label(V().label)}${V().unit ? `, ${V().unit}` : ""}`, V().values[0], V().values.at(-1), spectrum] : [kinds().map((w, i) => `<span class="kind"><i style="background:${rgb(spectrum(i / kinds().length))}"></i>${esc(w)}</span>`)]) },
  end: { name: "How it ended", of: (x) => (x.passed ? tone(250, 0.012) : tone(25, 0.21)), key: () => ["grey held, red failed"] },
  off: { name: "Worst error", of: (x) => heat(rank("off", x)), key: () => ["furthest from its target, in cm", least("off"), most("off"), heat] },
  tilt: { name: "Largest tilt", of: (x) => heat(rank("tilt", x)), key: () => ["in degrees", least("tilt"), most("tilt"), heat] },
  over: { name: "Length", of: (x) => heat(rank("over", x)), key: () => ["of the flight, in s", least("over"), most("over"), heat] },
};
const ranks = {}, sorted = (k) => (ranks[k] ??= man.flights.map((x) => x[k]).sort((a, b) => a - b)), rank = (k, x) => sorted(k).indexOf(x[k]) / Math.max(F - 1, 1);       // by rank, so one that blew up does not hide the others
const least = (k) => +sorted(k)[0].toPrecision(3), most = (k) => +sorted(k).at(-1).toPrecision(3);
const reason = (x) => x.end.replace(/^\d+ cm off/, "Off");                                    // "8 cm off target" and "9 cm off target" are one reason
const among = (x) => S.which === "all" || (S.which === "held" ? x.passed : S.which === "failed" ? !x.passed : reason(x) === S.which);
const shown = (x) => S.on.has(x.i);
// Which of them are drawn
const ORDERS = { even: "Spread", random: "Random", typical: "Typical", unusual: "Unusual", best: "Best", worst: "Worst" };
const by = (key, sign) => (list) => [...list].sort((a, b) => sign * (key(a) - key(b)));
const ARRANGE = { even: (list) => list.map((x, i) => [((i + 0.5) * 0.6180339887) % 1, x]).sort((a, b) => a[0] - b[0]).map(([, x]) => x),          // spread over all seeds, and one more never moves the others
  random: (list) => list.map((x) => [Math.random(), x]).sort((a, b) => a[0] - b[0]).map(([, x]) => x), typical: by((x) => x.odd, 1), unusual: by((x) => x.odd, -1), best: by((x) => x.off, 1), worst: by((x) => x.off, -1) };
function choose() {
  if (S.by === "own") return;
  const all = man.flights.filter(among), list = ARRANGE[S.by](all).slice(0, Math.min(S.count, all.length));
  S.on = new Set(list.map((x) => x.i));
}
const typical = () => S.picked[0] ?? by((x) => x.odd, 1)(man.flights.filter(among))[0]?.i ?? 0;                 // the flight that is heard: the picked one, else the one closest to the median
const colourOf = (x) => COLOURS[S.colour].of(x);
const pickColour = (f) => (S.picked.length < 2 ? rgb(colourOf(man.flights[f])) : css(S.picked[0] === f ? "--run-a" : "--run-b"));          // two of them: the colours of the pair, as on the flight page
const ink = (el) => el.style.setProperty("--v", `${(100 * (el.value - el.min)) / Math.max(el.max - el.min, 1)}%`);                          // how far the bar of a slider is black
const strength = () => (dark() ? 0.5 : 0.1) * 5 ** (+$("ghosts").value / 50 - 1);         // how strong one ghost alone is: ink on paper needs less than light on black. The middle of the slider, and 5 times less to 5 times more
const faint = () => clamp(1.4 / Math.max(S.on.size, 1) ** 0.4, 0.05, 0.85);              // of a line over time

// ------------------------------------------------------------------ the picture
let renderer, camera, controls, scene, ground, haze, sum, sheet3, ghosts = [], front = [], paths, tint;       // scene: ground and picked flights; haze: the ghosts
const uniforms = { mixing: { value: 0 }, step: { value: 1 }, paper: { value: 1 } }, bufs = [], over = { sum: { value: null }, strength: { value: 0.5 }, paper: { value: 1 } };
const VERT = `attribute vec3 p0, p1; attribute vec4 q0, q1, tint; uniform float mixing, step; varying vec4 vTint;
  void main() { vec4 a = q0 / 32767.0, b = q1 / 32767.0, q = normalize(mix(a, dot(a, b) < 0.0 ? -b : b, mixing)); vec3 v = position + 2.0 * cross(q.xyz, cross(q.xyz, position) + q.w * position);
    vTint = tint; gl_Position = tint.a > 0.0 ? projectionMatrix * viewMatrix * vec4(mix(p0, p1, mixing) * step + v, 1.0) : vec4(2.0, 2.0, 2.0, 1.0); }`;
// The ghosts are counted first: every line adds what it takes from white paper, or gives to the dark, to a picture of its own. Then
// the count is laid over the page on a soft scale, so that one ghost can be seen and two hundred on one another are not a blob.
const ADD = { transparent: true, depthTest: false, depthWrite: false, blending: THREE.CustomBlending, blendEquation: THREE.AddEquation, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor };
const FRAG = `uniform float paper; varying vec4 vTint; void main() { gl_FragColor = vec4((paper > 0.5 ? 1.0 - vTint.rgb : vTint.rgb) * vTint.a, 1.0); }`;
const ghostMaterial = (vertexShader = VERT) => new THREE.ShaderMaterial({ vertexShader, fragmentShader: FRAG, uniforms, ...ADD });
const laidOver = () => new THREE.ShaderMaterial({ uniforms: over, vertexShader: "varying vec2 at; void main() { at = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }", ...ADD,
  fragmentShader: `uniform sampler2D sum; uniform float strength, paper; varying vec2 at;
    void main() { vec3 ink = exp(-1.4 * strength * pow(texture2D(sum, at).rgb, vec3(0.32))); gl_FragColor = vec4(paper > 0.5 ? ink : 1.0 - ink, 1.0); }` });
function drone(k) {                                          // two arms and four rotors, as lines
  const p = [], r = 0.0325 * k, disc = 0.0231 * k;
  for (const [x, y] of [[1, 1], [-1, 1]]) p.push(-r * x, -r * y, 0, r * x, r * y, 0);
  for (const [x, y] of [[1, 1], [-1, 1], [-1, -1], [1, -1]]) for (let i = 0; i < 10; i++) for (const j of [i, i + 1]) p.push(r * x + disc * Math.cos((j * Math.PI) / 5), r * y + disc * Math.sin((j * Math.PI) / 5), 0.004 * k);
  return p;
}
function build() {
  renderer = new THREE.WebGLRenderer({ canvas: $("canvas"), antialias: true, preserveDrawingBuffer: params.get("video") === "1" }); renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  camera = new THREE.PerspectiveCamera(34, 1, 0.01, 200); camera.up.set(0, 0, 1); scene = new THREE.Scene(); haze = new THREE.Scene(); renderer.autoClear = false;
  sum = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples: 4, depthBuffer: false }); over.sum.value = sum.texture;
  sheet3 = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), laidOver()); sheet3.frustumCulled = false; uniforms.step.value = man.step_m;
  controls = new OrbitControls(camera, renderer.domElement); controls.enableDamping = !REDUCED; controls.dampingFactor = 0.12; controls.maxPolarAngle = D(89); controls.minDistance = 0.2; controls.maxDistance = 40;
  controls.addEventListener("change", () => { S.dirty = true; }); controls.addEventListener("start", () => { if (S.cam === "orbit") setCam("follow", true); });
  ground = new THREE.Group(); scene.add(ground);
  tint = new THREE.InstancedBufferAttribute(new Uint8Array(F * N * 4), 4, true);
  for (let i = 0; i < 2; i++) bufs.push(new THREE.InstancedInterleavedBuffer(new Int16Array(F * N * 8), 8, 1).setUsage(THREE.StreamDrawUsage));
  man.kinds.forEach((rods, kind) => {
    const which = man.modules.map((m, i) => (m.kind === kind ? i : -1)).filter((i) => i >= 0), all = which.length === N, own = all ? bufs : bufs.map(() => new THREE.InstancedInterleavedBuffer(new Int16Array(F * which.length * 8), 8, 1).setUsage(THREE.StreamDrawUsage));
    const colours = all ? tint : new THREE.InstancedBufferAttribute(new Uint8Array(F * which.length * 4), 4, true), scale = man.modules[which[0]].scale;
    for (const [name, p] of [["cages", rods.flat(2)], ["drones", drone(scale)]]) {
      if (!p.length) continue;
      const g = new THREE.InstancedBufferGeometry(); g.instanceCount = F * which.length;
      g.setAttribute("position", new THREE.Float32BufferAttribute(p, 3)); g.setAttribute("tint", colours);
      own.forEach((b, i) => { g.setAttribute(`p${i}`, new THREE.InterleavedBufferAttribute(b, 3, 0)); g.setAttribute(`q${i}`, new THREE.InterleavedBufferAttribute(b, 4, 3)); });
      const lines = new THREE.LineSegments(g, ghostMaterial()); lines.frustumCulled = false; haze.add(lines);
      ghosts.push({ lines, name, which, all, own, colours });
    }
  });
  const at = new Float32Array(F * (K - 1) * 6), c = new Uint8Array(F * (K - 1) * 8); let o = 0;            // where the middle of each flight went
  for (let f = 0; f < F; f++) for (let k = 0; k < K - 1; k++) for (const j of [k, k + 1]) { at.set(mid.subarray(3 * (j * F + f), 3 * (j * F + f) + 3), o); o += 3; }
  const g = new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(at, 3)).setAttribute("tint", new THREE.BufferAttribute(c, 4, true));
  paths = new THREE.LineSegments(g, ghostMaterial("attribute vec4 tint; varying vec4 vTint; void main() { vTint = tint; gl_Position = tint.a > 0.0 ? projectionMatrix * viewMatrix * vec4(position, 1.0) : vec4(2.0, 2.0, 2.0, 1.0); }")); paths.frustumCulled = false; haze.add(paths);
  new ResizeObserver(resize).observe($("view"));
}
function theme() {
  uniforms.paper.value = over.paper.value = dark() ? 0 : 1; Object.assign(sheet3.material, dark() ? { blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor } : { blendSrc: THREE.ZeroFactor, blendDst: THREE.SrcColorFactor });
  ground.clear();
  for (const [size, step, name] of [[8, 0.25, "--grid"], [8, 1, "--grid-major"]]) { const g = new THREE.GridHelper(size, size / step, css(name), css(name)); g.rotation.x = Math.PI / 2; g.material.depthWrite = false; ground.add(g); }
  recolour();
}
function recolour() {                                        // the colour of every flight, wherever it is drawn
  const dim = S.picked.length ? 0.3 : 1, base = new Uint8Array(F * 4);
  man.flights.forEach((x, f) => { const c = colourOf(x), on = shown(x) && !S.picked.includes(f); base.set([...c, on ? Math.max(Math.round(255 * dim * (S.colour === "end" && x.passed ? 0.5 : 1)), 1) : 0], 4 * f); });
  for (const g of ghosts) { const a = g.colours.array, n = g.which.length; for (let f = 0; f < F; f++) for (let i = 0; i < n; i++) a.set(base.subarray(4 * f, 4 * f + 4), 4 * (f * n + i)); g.colours.needsUpdate = true; }
  const p = paths.geometry.attributes.tint; for (let f = 0; f < F; f++) for (let v = 0; v < 2 * (K - 1); v++) p.array.set(base.subarray(4 * f, 4 * f + 4), 4 * (f * 2 * (K - 1) + v)); p.needsUpdate = true;
  over.strength.value = strength();
  for (const m of front) { scene.remove(m.rods, m.body); m.rods.dispose(); m.body.dispose(); }
  front = S.picked.map((f) => {                              // a picked flight, solid: its cages in its colour, its drones in ink
    const colour = new THREE.Color(pickColour(f).replace(/rgb\((\d+) (\d+) (\d+)\)/, "rgb($1, $2, $3)"));
    const rods = man.kinds.map((k) => rodMatrices(k, 0.0021)), each = man.modules.reduce((a, m) => a + rods[m.kind].length, 0), mesh = (g, n, c) => { const m = new THREE.InstancedMesh(g, new THREE.MeshBasicMaterial({ color: c, toneMapped: false }), Math.max(n, 1)); m.frustumCulled = false; m.renderOrder = 3; m.count = n; scene.add(m); return m; };
    return { f, kinds: rods, rods: mesh(ROD, each, colour), body: mesh(BODY, N, css("--body")) };
  });
  S.dirty = true;
}
const _q = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _p = new THREE.Vector3(), _s = new THREE.Vector3(), _m = new THREE.Matrix4(), _m2 = new THREE.Matrix4(), pan = new THREE.Vector3(), aimed = new THREE.Vector3(), _c = new THREE.Vector3(), Z = new THREE.Vector3(0, 0, 1);
function place() {                                           // the poses of this moment
  const at = clamp(S.t * man.rate_hz, 0, K - 1), k = Math.min(Math.floor(at), K - 2), a = at - k, one = F * N * 8; uniforms.mixing.value = a;
  if (S.k !== k) {
    S.k = k; bufs.forEach((b, i) => { b.array = poses.subarray((k + i) * one, (k + i + 1) * one); b.needsUpdate = true; });
    for (const g of ghosts) if (!g.all) g.own.forEach((b, i) => { const n = g.which.length; for (let f = 0; f < F; f++) g.which.forEach((m, j) => { const o = (k + i) * one + (f * N + m) * 8; b.array.set(poses.subarray(o, o + 8), 8 * (f * n + j)); }); b.needsUpdate = true; });
  }
  for (const p of front) {
    let n = 0;
    man.modules.forEach((m, i) => {
      const A = (k * F + p.f) * N * 8 + 8 * i, B = A + one, x = (j) => man.step_m * (poses[A + j] + a * (poses[B + j] - poses[A + j]));
      _q.set(poses[A + 3], poses[A + 4], poses[A + 5], poses[A + 6]).normalize().slerp(_q2.set(poses[B + 3], poses[B + 4], poses[B + 5], poses[B + 6]).normalize(), a);
      _m.compose(_p.set(x(0), x(1), x(2)), _q, _s.setScalar(1)); for (const R of p.kinds[m.kind]) p.rods.setMatrixAt(n++, _m2.multiplyMatrices(_m, R));
      p.body.setMatrixAt(i, _m2.compose(_p, _q, _s.setScalar(m.scale)));
    });
    p.rods.instanceMatrix.needsUpdate = p.body.instanceMatrix.needsUpdate = true;
  }
  for (const g of ghosts) g.lines.visible = S.drawn.has(g.name);
  paths.visible = S.drawn.has("paths");
  return at;
}
// Where the camera looks at every moment: the middle of the flights that are drawn, their median, so that one that is lost does not
// pull. Taken over 0.4 s to each side, or the camera would shake with it
let path = null, slip = new THREE.Vector3(), spread = null;
const calm = (v, step) => { const n = Math.round(1.2 * man.rate_hz), w = Array.from({ length: 2 * n + 1 }, (_, i) => Math.exp(-(((i - n) / (0.4 * man.rate_hz)) ** 2) / 2)), sum = w.reduce((a, b) => a + b); return Float32Array.from(v, (_, i) => { const k = Math.floor(i / step), j = i % step; let s = 0; for (let d = -n; d <= n; d++) s += w[d + n] * v[clamp(k + d, 0, K - 1) * step + j]; return s / sum; }); };
function plan() {
  const some = S.picked.length ? S.picked : [...S.on], raw = new Float32Array(3 * K), was = path && centre(S.t * man.rate_hz, new THREE.Vector3()).clone();
  if (some.length) for (let k = 0; k < K; k++) for (let j = 0; j < 3; j++) { const v = some.map((f) => mid[3 * (k * F + f) + j]).sort((a, b) => a - b), n = v.length; raw[3 * k + j] = (v[(n - 1) >> 1] + v[n >> 1]) / 2; }
  path = calm(raw, 3); spread ??= calm(wide, 1);
  if (was && !REDUCED) slip.add(was).sub(centre(S.t * man.rate_hz, new THREE.Vector3()));      // another choice: the camera glides there
}
function centre(at, out) { const k = Math.min(Math.floor(at), K - 2), a = at - k, x = (j) => path[3 * k + j] + a * (path[3 * k + 3 + j] - path[3 * k + j]); return out.set(x(0), x(1), Math.max(x(2), 0.12)).add(slip); }
const DIRS = { follow: [-118, 22], orbit: [-118, 22], side: [-90, 6], top: [-90, 88] };
const reach = (at) => { const k = Math.min(Math.floor(at), K - 2), a = at - k; return spread[k] + a * (spread[k + 1] - spread[k]) + 0.12; }, usual = () => [...spread].sort((a, b) => a - b)[K >> 1] + 0.12;
let offset = null, back = 1, orbit = 0;
function setCam(name, keep = false) {
  S.cam = name; orbit = S.t; for (const b of document.querySelectorAll("[data-cam]")) b.setAttribute("aria-pressed", String(b.dataset.cam === name));
  if (!keep) { const [az, el] = DIRS[name].map(D), far = (2.1 * usual()) / Math.tan(D(17)); pan.set(0, 0, 0); aimed.copy(controls.target); offset = new THREE.Vector3(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)).multiplyScalar(clamp(far, 0.8, 30)); }
  S.dirty = true;
}
function render() {
  const at = place(); pan.add(controls.target).sub(aimed);
  if (offset && aimed.lengthSq() && S.cam !== "orbit") offset.copy(camera.position).sub(controls.target).divideScalar(back);
  back = clamp(reach(at) / usual(), 1, 3);
  const c = centre(at, _c).add(pan), off = _p.copy(offset).multiplyScalar(back); if (S.cam === "orbit") off.applyAxisAngle(Z, D(7) * (S.t - orbit));
  camera.position.copy(c).add(off); camera.lookAt(c); controls.target.copy(c); aimed.copy(c);
  renderer.setRenderTarget(sum); renderer.setClearColor(0, 0); renderer.clear(); renderer.render(haze, camera); renderer.setRenderTarget(null);
  renderer.setClearColor(css("--bg"), 1); renderer.clear(); for (const p of front) p.rods.visible = p.body.visible = false; renderer.render(scene, camera);
  renderer.render(sheet3, camera);
  if (front.length) { ground.visible = false; for (const p of front) p.rods.visible = p.body.visible = true; renderer.clearDepth(); renderer.render(scene, camera); ground.visible = true; }
}
function resize() {
  const el = $("view"), w = el.clientWidth, h = el.clientHeight; if (!w || !h) return;
  renderer.setSize(w, h, false); const size = renderer.getDrawingBufferSize(new THREE.Vector2()); sum.setSize(size.x, size.y); const lines = Math.min($("titles").offsetHeight, 0.4 * h), bar = Math.min(document.querySelector(".cams").offsetHeight * 1.4, 0.2 * h);
  camera.aspect = w / h; camera.setViewOffset(w, h, 0, (bar - lines) / 2, w, h); S.dirty = true;
}
function flightAt(x, y) {                                    // the flight whose module is closest to the pointer's line of sight, or null
  const el = $("canvas"), ray = new THREE.Raycaster(), k = clamp(Math.round(S.t * man.rate_hz), 0, K - 1); let best = null, near = Infinity;
  ray.setFromCamera(new THREE.Vector2((2 * x) / el.clientWidth - 1, 1 - (2 * y) / el.clientHeight), camera);
  for (const { i: f } of [...man.flights.filter(shown), ...S.picked.map((i) => ({ i }))]) for (let i = 0; i < N; i++) { const o = ((k * F + f) * N + i) * 8, d = ray.ray.distanceToPoint(_s.set(poses[o], poses[o + 1], poses[o + 2]).multiplyScalar(man.step_m)); if (d < near) { near = d; best = f; } }
  return near < 0.09 ? best : null;
}

// ------------------------------------------------------------------ the measurements
const ROWS = [["Height", "m", "--sky", 2, false], ["Off target", "cm", "--amber", 1, true], ["Tilt", "°", "--sky", 1, false], ["Speed", "m/s", "--violet", 2, false]];
const value = (m, f, k) => (k > man.flights[f].over * man.rate_hz + 1 ? null : series[(m * F + f) * K + k]);
function stats(m) {                                          // the median and the middle half of all the flights one can choose from, drawn or not, at every moment
  const some = man.flights.filter(among).map((x) => x.i), out = [];
  for (let k = 0; k < K; k++) { const v = some.map((f) => value(m, f, k)).filter((x) => x != null && isFinite(x)).sort((a, b) => a - b); out.push(2 * v.length >= some.length ? [v[(v.length - 1) >> 2], v[(v.length - 1) >> 1], v[Math.ceil((3 * (v.length - 1)) / 4)]] : null); }
  return out;
}
let bands = [];
function buildTracks() {
  $("tracks").innerHTML = ROWS.map(([name, u, c], m) => `<section class="track" style="--c:var(${c})"><div class="t-head"><h2>${name}</h2><p class="t-val" data-m="${m}"></p><p class="t-more" data-more="${m}"></p></div><div class="t-plot"><canvas role="img" aria-label="${name} of every flight over time, ${u}"></canvas></div></section>`).join("");
  new ResizeObserver(drawTracks).observe($("tracks"));
}
function drawTracks() {
  if (!man) return; bands = ROWS.map((_, m) => stats(m)); const u = unit();
  $("tracks").style.setProperty("--row", `${clamp(Math.floor(($("tracks").clientHeight - 15 * u) / 4), 40 * u, 84 * u)}px`);
  document.querySelectorAll("#tracks canvas").forEach((cv, m) => {
    const w = cv.parentElement.clientWidth, h = cv.parentElement.clientHeight, dpr = Math.min(devicePixelRatio || 1, 2), [, , , , log] = ROWS[m]; if (!w || !h) return;
    cv.width = w * dpr; cv.height = h * dpr; const c = cv.getContext("2d"), ink = css("--ink"); c.scale(dpr, dpr);
    const all = []; for (const x of man.flights) if (shown(x) || S.picked.includes(x.i)) for (let k = 0; k < K; k += 2) { const v = value(m, x.i, k); if (v != null && isFinite(v)) all.push(v); }
    all.sort((a, b) => a - b); const top = (all[Math.floor(0.998 * (all.length - 1))] ?? 1) || 1, f = log ? (v) => Math.log10(Math.max(v, 0.1)) : (v) => v, lo = f(log ? 0.1 : 0), hi = f(log ? Math.max(top, 1) : 1.06 * top);
    const y = (v) => h - 5 - clamp((f(v) - lo) / (hi - lo), -0.1, 1.1) * (h - 12), x = (k) => ((k / man.rate_hz) / S.T) * w;
    const path = (get) => { let pen = false; c.beginPath(); for (let k = 0; k < K; k++) { const v = get(k); if (v == null || !isFinite(v)) { pen = false; continue; } pen ? c.lineTo(x(k), y(v)) : c.moveTo(x(k), y(v)); pen = true; } };
    c.globalCompositeOperation = dark() ? "lighter" : "multiply"; c.lineWidth = 1; c.globalAlpha = faint() * (S.picked.length ? 0.45 : 1);
    for (const one of man.flights) if (shown(one) && !S.picked.includes(one.i)) { c.strokeStyle = rgb(colourOf(one)); path((k) => value(m, one.i, k)); c.stroke(); }
    c.globalCompositeOperation = "source-over"; c.globalAlpha = 1;
    if (!S.picked.length) { path((k) => bands[m][k]?.[1]); c.strokeStyle = css("--bg"); c.lineWidth = 4; c.stroke(); c.strokeStyle = ink; c.lineWidth = 2; c.stroke(); }
    for (const i of S.picked) { path((k) => value(m, i, k)); c.strokeStyle = css("--panel"); c.lineWidth = 4.5; c.stroke(); c.strokeStyle = pickColour(i); c.lineWidth = 2.25; c.stroke(); }
    c.font = `500 ${11 * u}px ${css("--font")}`; c.textAlign = "right"; c.textBaseline = "middle"; for (const v of [top, log ? 0.1 : 0]) { const text = String(+v.toPrecision(3)), py = clamp(y(v), 8 * u, h - 8 * u); c.fillStyle = css("--panel"); c.globalAlpha = 0.8; c.fillRect(w - c.measureText(text).width - 8, py - 7 * u, c.measureText(text).width + 6, 14 * u); c.globalAlpha = 1; c.fillStyle = css("--ink-3"); c.fillText(text, w - 5, py); }
  });
  update();
}

// ------------------------------------------------------------------ words
const share = (n, of) => { const p = n / of, z = 1.96, d = 1 + (z * z) / of, half = (z * Math.sqrt((p * (1 - p)) / of + (z * z) / (4 * of * of))) / d, c = (p + (z * z) / (2 * of)) / d; return [c - half, c + half].map((x) => (100 * x).toFixed(0)); };
function drawSide() {
  const held = man.flights.filter((x) => x.passed).length, chips = (id, list, on) => { $(id).innerHTML = list.map(([k, words, off]) => `<button type="button" class="chip" data-k="${esc(k)}" aria-pressed="${on(k)}" ${off ? 'aria-disabled="true"' : ""}>${esc(words)}</button>`).join(""); };
  chips("kinds", [["all", `All ${F}`], ["held", `Held ${held}`, !held], ["failed", `Failed ${F - held}`, held === F]], (k) => S.which === k || (k === "failed" && !["all", "held"].includes(S.which)));
  chips("colours", Object.entries(COLOURS).map(([k, c]) => [k, c.name]), (k) => S.colour === k);
  chips("drawn", [["cages", "Cages"], ["drones", "Drones"], ["paths", "Paths"]], (k) => S.drawn.has(k));
  chips("order", Object.entries(ORDERS), (k) => S.by === k);
  const most2 = man.flights.filter(among).length; $("count").max = most2; $("count").value = S.on.size; $("count-now").max = most2; ink($("count")); if (document.activeElement !== $("count-now")) $("count-now").value = S.on.size;
  const [words, a, b, ramp] = COLOURS[S.colour].key();
  $("colour-key").innerHTML = Array.isArray(words) ? words.join("") : ramp ? `<div><div class="spectrum" style="background:linear-gradient(90deg, ${Array.from({ length: 13 }, (_, i) => rgb(ramp(i / 12))).join(", ")})"></div><div class="ends"><span>${a}</span><span>${esc(words)}</span><span>${b}</span></div></div>` : `<span>${esc(cap(words))}.</span>`;
  const sheet = $("sheet"), held2 = document.activeElement?.dataset?.f; if (sheet.children.length !== F) sheet.innerHTML = man.flights.map((x) => `<button type="button" role="option" data-f="${x.i}" tabindex="-1" aria-label="${esc(nameOf(x.i))}: ${esc(x.end)}" title="${esc(nameOf(x.i))}: ${esc(x.end)}" ${x.passed ? "" : 'data-failed=""'}></button>`).join("");
  man.flights.forEach((x, f) => { const b2 = sheet.children[f]; b2.style.setProperty("--c", rgb(colourOf(x))); shown(x) ? delete b2.dataset.hidden : (b2.dataset.hidden = ""); among(x) ? delete b2.dataset.out : (b2.dataset.out = ""); b2.setAttribute("aria-selected", String(S.picked.includes(f))); });
  if (!sheet.querySelector('[tabindex="0"]')) sheet.children[S.picked[0] ?? 0].tabIndex = 0; if (held2 != null) sheet.children[held2]?.focus({ preventScroll: true });
}
// Between which values of a setting that goes from one to another it holds: the stretch that the fewest flights contradict (tasks/batch.py, limit)
function found(held) {
  const l = man.flights, name = cap(label(V().label)), say = (v) => `<b>${esc(v)}${V().unit ? ` ${esc(V().unit)}` : ""}</b>`; if (!V().steps) return `${kinds().map((w) => { const some = l.filter((x) => valueOf(x) === w); return `<b>${esc(cap(w))}</b> held in ${some.filter((x) => x.passed).length} of ${some.length}`; }).join(", ")}.`;
  if (held === F || !held) return `${held ? "It holds" : "It never holds,"} all the way from ${say(V().values[0])} to ${say(V().values.at(-1))}.`;
  const before = l.reduce((a, x) => (a.push(a.at(-1) + (x.passed ? 1 : -1)), a), [0]); let best = -Infinity, from = 0, to = 0; for (let i = 0; i < F; i++) for (let j = i; j < F; j++) { const g = (before[j + 1] - before[i]) * F + j - i; if (g > best) { best = g; from = i; to = j; } }
  const other = l.filter((x) => x.passed !== (x.i >= from && x.i <= to)).length, value = (i) => { const v = l[i].value; if (typeof v !== "number") return valueOf(l[i]); const step = Math.abs(l[F - 1].value - l[0].value) / (F - 1); return String(+v.toFixed(Math.max(0, Math.ceil(-Math.log10(step || 1))))); };
  return `It holds ${from ? (to < F - 1 ? `from ${say(value(from))} to ${say(value(to))}` : `from ${say(value(from))} on`) : `up to ${say(value(to))}`}${other ? `, but ${other} flight${other > 1 ? "s" : ""} end${other > 1 ? "" : "s"} the other way` : ""}.`;
}
// Every flight as a dot: across, the setting; up, how far it was off at worst in the phase that decides, against what it may be
const PHASE = { hover: "Off its place in the hover", slot: "Bent, module against module", circle: "Off the circle", path: "Off the path", final: "Off its place at the end" };
function over2() {
  const l = man.flights.filter((x) => x.errors), can = Object.keys(PHASE).filter((k) => man.limits?.[k] && l.filter((x) => x.errors[k] != null).length > 1); if (!can.length) return "";
  const worst = (k) => Math.max(...l.filter((x) => x.errors[k] != null).map((x) => x.errors[k] / man.limits[k])), k = can.sort((a, b) => worst(b) - worst(a))[0], limit = man.limits[k], w = 260, h = 128, base = h - 6, top = 20;
  const ys = l.map((x) => x.errors[k]).filter((y) => y != null), lo = Math.log(Math.min(...ys, limit) / 1.3), hi = Math.log(Math.max(...ys, limit) * 1.25), y = (v) => base - ((Math.log(Math.max(v, 1e-6)) - lo) / (hi - lo)) * (base - top), x = (f) => 8 + (w - 16) * (V().steps ? placed(f) : (kinds().indexOf(valueOf(f)) + 0.5 + 0.5 * (((f.i * 0.618) % 1) - 0.5)) / kinds().length);
  return `<div class="fact over2"><h3>${PHASE[k]}</h3><svg viewBox="0 0 ${w} ${h}" role="group" aria-label="${PHASE[k]}, in cm, over ${esc(label(V().label))}">
      <path class="limit" d="M0 ${y(limit)}H${w}"/><text x="0" y="${y(limit) - 4}">at most ${limit} cm</text>${l.map((f) => { const v = f.errors[k]; return `<circle data-f="${f.i}" cx="${x(f).toFixed(1)}" cy="${(v == null ? 7 : y(v)).toFixed(1)}" r="3.4" style="--c:${rgb(spectrum(placed(f)))}"${f.passed ? "" : ' data-failed=""'}><title>${esc(nameOf(f.i))}: ${v == null ? esc(f.end) : `${+v.toPrecision(2)} cm, ${esc(f.end)}`}</title></circle>`; }).join("")}</svg>
    <div class="ends"><span>${esc(V().values[0])}</span><span>${esc(`${label(V().label)}${V().unit ? `, ${V().unit}` : ""}`)}</span><span>${esc(V().values.at(-1))}</span></div></div>`;
}
function drawFacts() {
  const held = man.flights.filter((x) => x.passed).length, [low, high] = share(man.passed, man.flown), why = new Map(); for (const x of man.flights) if (!x.passed) why.set(reason(x), (why.get(reason(x)) ?? 0) + 1);
  $("facts-title").textContent = ["All of them", "Picked", "Picked, side by side"][S.picked.length];
  $("facts-list").innerHTML = S.picked.length ? S.picked.map((f) => { const x = man.flights[f]; return `<div class="picked" style="--c:${pickColour(f)}"><h3><i></i>${nameOf(f)}</h3><span class="end" data-r="${x.passed ? "pass" : "fail"}">${esc(x.end)}</span>${x.why ? `<p>${esc(x.why)}</p>` : ""}<p>At most ${x.off.toFixed(x.off < 10 ? 1 : 0)} cm off target and ${x.tilt.toFixed(1)}° tilted. ${x.over.toFixed(1)} s long.</p></div>`; }).join("")
    : `<span class="ending end" data-r="${held === F ? "pass" : ""}">${man.passed} of ${man.flown} held</span><p class="why">${V() ? found(held) : `In truth between ${low} and ${high} % of such flights hold (with 95 % confidence).`}${man.flown > F ? ` The first ${F} are recorded.` : ""}</p>${V() ? over2() : ""}${why.size ? `<div class="fact"><h3>Why the others failed</h3><div class="reasons">${[...why].sort((a, b) => b[1] - a[1]).map(([end, n]) => `<button type="button" data-end="${esc(end)}"><span>${esc(end)}</span><b>${n}</b></button>`).join("")}</div></div>` : ""}`;
  const busy = S.flying; $("facts-acts").innerHTML = !S.picked.length ? "" : busy ? `<p class="wide" id="far">${esc(busy)}</p>` : `<button type="button" class="btn main wide" id="open">${PLAY}${S.picked.length === 2 ? "Open both, side by side" : "Open it alone"}</button><button type="button" class="btn wide" id="unpick">Back to all</button>`;
}
function drawClips() {                                       // the phases of the flight that is heard: the picked one, else the most typical
  const x = man.flights[typical()], colour = { APPROACH: "--sky", CIRCLE: "--violet", RECOVER: "--amber", HOME: "--amber", LAND: "--mint" };
  $("clips").innerHTML = x.phases.filter(([p]) => p !== "DONE").map(([p, t0], i, a) => { const t1 = a[i + 1]?.[1] ?? x.phases.find(([q]) => q === "DONE")?.[1] ?? x.over; return `<div class="clip" data-kind="${p === "FAILURE" ? "fail" : ""}" style="--c:var(${colour[p] ?? "--ink-3"});left:calc(${(100 * t0) / S.T}% + 1px);width:calc(${(100 * (t1 - t0)) / S.T}% - 2px)" data-note="${esc(`${phaseName(p)}, ${low(nameOf(x.i))}: ${t0.toFixed(1)} to ${t1.toFixed(1)} s`)}"><span>${phaseName(p)}</span></div>`; }).join("");
  for (const c of $("clips").children) { const s = c.firstElementChild; s.style.visibility = s.offsetWidth > c.clientWidth - 14 * unit() ? "hidden" : ""; }
}
function update() {
  const t = S.hover ?? S.t, k = clamp(Math.round(t * man.rate_hz), 0, K - 1), left = `${(100 * S.t) / S.T}%`;
  $("clock").textContent = `${S.t.toFixed(1)} s`; $("playhead").style.left = left; $("timeline").setAttribute("aria-valuenow", S.t.toFixed(2)); $("timeline").setAttribute("aria-valuetext", `${S.t.toFixed(1)} seconds`);
  ROWS.forEach(([, u, , digits], m) => {
    const show = (v) => (v == null || !isFinite(v) ? "–" : Math.abs(v) >= 1e4 ? v.toExponential(1) : v.toFixed(digits)), val = document.querySelector(`[data-m="${m}"]`), more = document.querySelector(`[data-more="${m}"]`), b = bands[m]?.[k];
    const main = S.picked.length ? S.picked.map((f) => `<span style="color:${pickColour(f)}">${show(value(m, f, k))}<small>${u}</small></span>`).join(" ") : `${show(b?.[1])}<small>${u}</small>`;
    const text = S.picked.length ? S.picked.map(nameOf).join(" and ").replace(" Seed", " seed") : b ? `median, half lie in ${show(b[0])} to ${show(b[2])}` : "median";
    if (val.innerHTML !== main) val.innerHTML = main; if (more.textContent !== text) more.textContent = text;
  });
}
function pick(f, more = false) {
  S.picked = f == null ? [] : more && S.picked.length && !S.picked.includes(f) ? [S.picked[0], f] : S.picked.includes(f) ? S.picked.filter((x) => x !== f) : [f];
  sound(S.picked.length ? "on" : "off"); redraw();
}
function redraw() {
  choose(); plan(); S.k = null; recolour(); drawSide(); drawFacts(); drawClips(); drawTracks();
  const put = (k, v, usual) => (v === usual ? params.delete(k) : params.set(k, v));
  put("pick", S.picked.map((f) => idOf(man.flights[f])).join(","), ""); put("which", S.which, "all"); put("colour", S.colour, "own"); put("drawn", [...S.drawn].join(","), "cages"); put("n", String(S.count), "32"); put("by", S.by === "own" ? "even" : S.by, "even"); replaceUrl();
  if (S.playing) listen();
}

// ------------------------------------------------------------------ the sound of one of them: its rotors, its docking, its landing
let heard = null;
function listen() {
  const f = typical(); if (heard?.f === f) return;
  const x = man.flights[f], stride = 11 * N, data = new Float32Array(K * stride), spins = poses[(K >> 1) * F * N * 8 + f * N * 8 + 7] > 0, end = (i) => x.phases[i + 1]?.[1] ?? x.over;
  for (let k = 0; k < K; k++) for (let i = 0; i < N; i++) { const o = ((k * F + f) * N + i) * 8, p = k * stride + 7 * i; for (let j = 0; j < 3; j++) data[p + j] = poses[o + j] * man.step_m; for (let j = 0; j < 4; j++) data[k * stride + 7 * N + 4 * i + j] = poses[o + 7] / 1000; }        // krpm
  heard = { f, n: N, K, F: stride, rate: man.rate_hz, data, blocks: { pose: { off: 0 }, ...(spins ? { omega: { off: 7 * N } } : {}) },
    man: { phases: x.phases.map(([phase, t0], i) => ({ phase, t0, t1: end(i) })), events: x.phases.flatMap(([phase, t], i) => (phase === "HOVER" && x.phases[i - 1]?.[0] === "APPROACH" ? [{ t, label: "SNAP" }] : phase === "FAILURE" || phase === "HOME" ? [{ t, label: phase }] : [])) } };
}

// ------------------------------------------------------------------ a picked flight, flown again with everything recorded
async function record(f) {
  const x = man.flights[f], seed = x.seed, say = (words) => { S.flying = words; const el = $("far"); el ? (el.textContent = words) : drawFacts(); };
  say(`Flying ${low(nameOf(f))} again, to record everything`);
  const text = (await (await fetch(`${url}scenario.yaml`)).text()).replace(new RegExp(`^(task|seed|batch_\\w+|${V()?.name ?? "seed"}):.*(\\n[ -].*)*`, "gm"), ""), more = V() ? `${V().name}: ${JSON.stringify(x.value)}\n` : "";
  const out = await api("run", { yaml: `${text}\nseed: ${seed}\n${more}`, name: `${man.title}, ${V() ? `${label(V().label)} ` : ""}${low(nameOf(f))}`, batch: params.get("r") });
  if (out.existing) return out.existing.id;
  let job = out.job;
  while (job.status === "running") {
    await new Promise((r) => setTimeout(r, 600)); job = (await api("jobs")).jobs.find((x) => x.id === job.id) ?? job;
    if (job.progress) say(`Flying ${low(nameOf(f))} again, to record everything: ${Math.round(100 * job.progress)} %`);
  }
  if (!job.run_id) throw new Error((job.log_tail ?? []).slice(-1)[0] ?? "it did not start");
  return job.run_id;
}
async function open() {
  if (ONLINE) return visit("simulate.html");                 // it would have to fly again
  sound("launch"); setPlaying(false);
  try { const ids = []; for (const f of S.picked) ids.push(await record(f)); visit(`index.html?${ids.map((id) => `r=${encodeURIComponent(id).replaceAll("%2F", "/")}`).join("&")}&play=1`); }
  catch (e) { S.flying = null; drawFacts(); $("facts-acts").insertAdjacentHTML("afterbegin", `<p class="wide end" data-r="fail">${esc(e.message)}</p>`); sound("fail"); }
}

// ------------------------------------------------------------------ clock and input
const setTime = (t) => { S.t = clamp(t, 0, S.T); S.dirty = true; };
function setPlaying(p) { if (p && S.t >= S.T - 1e-6) S.t = 0; S.playing = p; app.dataset.playing = String(p); $("play").innerHTML = p ? PAUSE : PLAY; $("play").setAttribute("aria-label", p ? "Pause" : "Play"); if (p) { listen(); flightSound.start(heard); } else flightSound.stop(); }
function setSpeed(v) { S.speed = v; for (const b of document.querySelectorAll("#speed button")) b.setAttribute("aria-pressed", String(+b.dataset.speed === v)); }
const zoom = (f) => { offset.setLength(clamp(offset.length() * f, 0.3, 40)); camera.position.copy(controls.target).addScaledVector(offset, back); S.dirty = true; };
let last = null;
function loop(now) {
  const dt = Math.min((now - (last ?? now)) / 1000, 0.1);
  if (S.playing) { const was = S.t; S.t += dt * S.speed; flightSound.update(heard, Math.min(S.t, S.T), was, S.speed, camera); if (S.t >= S.T) { S.t = S.T; setPlaying(false); } S.dirty = true; }
  if (slip.lengthSq() > 1e-8) { slip.multiplyScalar(Math.exp(-dt / 0.14)); S.dirty = true; }
  last = now; if (controls.update()) S.dirty = true;
  if (S.dirty) { S.dirty = false; render(); update(); }
  requestAnimationFrame(loop);
}
function wire() {
  const on = (id, f) => $(id).addEventListener("click", (e) => { const b = e.target.closest("button"); if (b && b.ariaDisabled !== "true") f(b, e); });
  on("kinds", (b) => { S.which = b.dataset.k; if (S.by === "own") S.by = "even"; sound("press"); redraw(); });
  on("order", (b) => { S.by = b.dataset.k; sound("tick"); redraw(); });
  for (const id of ["count", "ghosts"]) { ink($(id)); $(id).addEventListener("input", () => ink($(id))); }
  $("count").addEventListener("input", () => { S.count = +$("count").value; if (S.by === "own") S.by = "even"; $("count-now").value = S.count; choose(); plan(); recolour(); for (const x of man.flights) { const b = $("sheet").children[x.i]; shown(x) ? delete b.dataset.hidden : (b.dataset.hidden = ""); } }); $("count").addEventListener("change", redraw);
  $("count-now").addEventListener("change", (e) => { const n = clamp(Math.round(+e.target.value) || 1, 1, +$("count").max); e.target.value = n; S.count = n; if (S.by === "own") S.by = "even"; sound("tick"); redraw(); });
  on("colours", (b) => { S.colour = b.dataset.k; sound("tick"); redraw(); });
  on("drawn", (b) => { const k = b.dataset.k; S.drawn.has(k) ? S.drawn.delete(k) : S.drawn.add(k); sound(S.drawn.has(k) ? "on" : "off"); redraw(); });
  // a click picks; a drag over squares shows or hides them, as the first one was not
  let brush = null; const square = (e) => document.elementFromPoint(e.clientX, e.clientY)?.closest("#sheet button"), paint = (b) => { const f = +b.dataset.f; if (brush.show === S.on.has(f)) return; brush.show ? S.on.add(f) : S.on.delete(f); brush.show ? delete b.dataset.hidden : (b.dataset.hidden = ""); $("count-now").value = S.on.size; recolour(); };
  $("sheet").addEventListener("pointerdown", (e) => { const b = square(e); if (b) brush = { first: b, show: !S.on.has(+b.dataset.f), moved: false }; });
  $("sheet").addEventListener("pointermove", (e) => { const b = brush && e.buttons ? square(e) : null; if (!b || (!brush.moved && b === brush.first)) return; if (!brush.moved) { brush.moved = true; paint(brush.first); } paint(b); });
  addEventListener("pointerup", () => { const done = brush; brush = null; if (done?.moved) { S.by = "own"; S.count = S.on.size; sound("tick"); redraw(); addEventListener("click", (e) => e.stopPropagation(), { capture: true, once: true }); setTimeout(() => { painted = false; }, 0); painted = true; } }); let painted = false;
  on("sheet", (b, e) => { if (!painted) pick(+b.dataset.f, e.shiftKey); });
  $("sheet").addEventListener("keydown", (e) => {
    const f = +e.target.dataset.f, across = getComputedStyle($("sheet")).gridTemplateColumns.split(" ").length, to = { ArrowLeft: f - 1, ArrowRight: f + 1, ArrowUp: f - across, ArrowDown: f + across, Home: 0, End: F - 1 }[e.key]; if (e.key === "h") { S.on.has(f) ? S.on.delete(f) : S.on.add(f); S.by = "own"; S.count = S.on.size; e.stopPropagation(); return redraw(); }
    if (to == null) return; e.preventDefault(); e.stopPropagation(); const b = $("sheet").children[clamp(to, 0, F - 1)]; e.target.tabIndex = -1; b.tabIndex = 0; b.focus();
  });
  $("ghosts").addEventListener("input", () => { over.strength.value = strength(); S.dirty = true; }); $("ghosts").addEventListener("change", drawTracks);
  $("facts-list").addEventListener("click", (e) => { const c = e.target.closest("circle"); if (c) pick(+c.dataset.f, e.shiftKey); });
  on("facts-list", (b) => { if (b.dataset.end) { S.which = S.which === b.dataset.end ? "all" : b.dataset.end; if (S.by === "own") S.by = "even"; sound("press"); redraw(); } });
  on("facts-acts", (b) => { if (b.id === "open") open(); if (b.id === "unpick") pick(null); });
  on("play", () => { sound("press"); setPlaying(!S.playing); }); on("speed", (b) => { sound("tick"); setSpeed(+b.dataset.speed); });
  document.querySelector(".cams").addEventListener("click", (e) => { const b = e.target.closest("button"); if (!b) return; sound("tick"); if (b.dataset.cam) setCam(b.dataset.cam); if (b.dataset.zoom) zoom(+b.dataset.zoom); });
  const cv = $("canvas"); let down = null;
  cv.addEventListener("pointerdown", (e) => { down = [e.clientX, e.clientY, performance.now()]; });
  cv.addEventListener("pointermove", (e) => { const b = cv.getBoundingClientRect(), f = e.buttons ? null : flightAt(e.clientX - b.left, e.clientY - b.top), tag = $("point"); tag.hidden = f == null; if (f != null) { tag.textContent = `${nameOf(f)}: ${man.flights[f].end}`; tag.style.left = `${Math.min(e.clientX - b.left + 14, b.width - tag.offsetWidth - 8)}px`; tag.style.top = `${e.clientY - b.top + 16}px`; } });
  cv.addEventListener("pointerleave", () => { $("point").hidden = true; });
  cv.addEventListener("pointerup", (e) => { if (down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) < 5 && performance.now() - down[2] < 500) { const b = cv.getBoundingClientRect(), f = flightAt(e.clientX - b.left, e.clientY - b.top); if (f != null || S.picked.length) pick(f, e.shiftKey); } down = null; });
  const axis = $("timeline"), when = (e) => { const b = axis.getBoundingClientRect(); return clamp((e.clientX - b.left) / b.width, 0, 1) * S.T; }; let held = false;
  axis.addEventListener("pointerdown", (e) => { held = true; axis.setPointerCapture(e.pointerId); setTime(when(e)); });
  axis.addEventListener("pointermove", (e) => { if (held) return setTime(when(e)); S.hover = when(e); $("ghost").hidden = false; $("ghost").style.left = `${(100 * S.hover) / S.T}%`; update(); });
  for (const n of ["pointerup", "pointercancel"]) axis.addEventListener(n, () => { held = false; });
  axis.addEventListener("pointerleave", () => { S.hover = null; $("ghost").hidden = true; update(); });
  addEventListener("keydown", (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || document.querySelector("dialog[open]")) return; const el = e.target.closest?.("button, input, a, select"); if (el && (e.key === " " || e.key === "Enter" || /range|number/.test(el.type))) return;
    const step = e.shiftKey ? 1 : 1 / man.rate_hz, act = { " ": () => setPlaying(!S.playing), ArrowLeft: () => setTime(S.t - step), ArrowRight: () => setTime(S.t + step), Home: () => setTime(0), End: () => setTime(S.T), "+": () => zoom(0.8), "=": () => zoom(0.8), "-": () => zoom(1.25), 1: () => setCam("follow"), 2: () => setCam("orbit"), 3: () => setCam("side"), 4: () => setCam("top"), Escape: () => pick(null) }[e.key];
    if (act) { e.preventDefault(); act(); }
  });
}
const changes = () => { const v = V(); if (!v) return "Only the noise, the wind and the differences between the modules change."; const name = esc(cap(label(v.label)));
  return `${name} ${v.steps ? `goes from ${esc(v.values[0])} to ${esc(v.values.at(-1))}${v.unit ? ` ${esc(v.unit)}` : ""}` : `is ${v.values.slice(0, -1).map(esc).join(", ")} or ${esc(v.values.at(-1))}`}, and ${v.chance ? "the noise, the wind and the modules differ as well" : "nothing else changes"}.`; };
async function main() {
  initTheme(); initBar(() => { if (renderer) { theme(); drawSide(); drawFacts(); drawTracks(); } });
  try { await load(); } catch (e) { app.dataset.state = "error"; $("status").innerHTML = `<span>Could not open the flights: ${esc(e.message)}.</span><a class="btn" href="gallery.html">Choose others</a>`; return; }
  const seeds = (params.get("pick") ?? "").split(",").filter(Boolean).map(Number); S.picked = man.flights.filter((x) => seeds.includes(idOf(x))).map((x) => x.i).slice(0, 2);
  document.title = `${man.title}, ${man.flown} times`; $("titles").innerHTML = `<div><h1>${esc(document.title)}</h1><p>${N === 1 ? "One module" : `${N} modules`} ${esc(man.did)}, in ${PHYSICS[man.realism] ?? esc(man.realism)}. ${changes()}</p></div>`;
  $("ghosts").value = params.get("ghosts") ?? 50; $("length").textContent = `of ${S.T.toFixed(1)} s`; $("timeline").setAttribute("aria-valuemax", S.T.toFixed(2)); $("play").innerHTML = PLAY;
  if (!ORDERS[S.by]) S.by = "even"; choose(); plan();
  build(); buildTracks(); wire(); app.dataset.state = "ready"; theme(); resize(); setSpeed(+(params.get("speed") ?? 1)); setTime(+(params.get("t") ?? 0)); setCam(DIRS[params.get("cam")] ? params.get("cam") : "follow");
  drawSide(); drawFacts(); drawClips(); drawTracks(); render(); update();
  if (params.get("play") === "1" && !REDUCED) setPlaying(true);
  await document.fonts.ready; drawTracks(); drawClips(); requestAnimationFrame(loop);
  window.replay = { duration: S.T, ready: true, shown: () => [...S.on], heard: () => { listen(); return heard; }, seek: (t) => { setTime(t); render(); update(); return new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r))); },
    bench: (n = 180) => new Promise((done) => { const out = []; let prev = null, i = 0; const step = (now) => { if (prev != null) out.push(now - prev); prev = now; S.t = (i / 60) % S.T; render(); update(); if (++i < n) return requestAnimationFrame(step); out.sort((a, b) => a - b); done({ median_ms: out[out.length >> 1], p95_ms: out[Math.floor(0.95 * out.length)], calls: renderer.info.render.calls }); }; requestAnimationFrame(step); }) };
  window.ready = true;
}
main().catch((e) => {                                        // such as a browser without WebGL
  if (app.dataset.state !== "error") { app.dataset.state = "error"; $("status").innerHTML = `<span>Could not show the flights: ${esc(e.message)}</span>`; }
  throw e;
});
