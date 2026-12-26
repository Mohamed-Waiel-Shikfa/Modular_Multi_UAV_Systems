// A flight as one long exposure: the structure at equal steps in time, take-off on the left, landing on the right, drawn from
// its recorded poses. The story and the gallery use it as the picture of a flight, the viewer and the Fly page as a timeline.
import * as THREE from "three";
const Z = new THREE.Vector3(0, 0, 1), rad = THREE.MathUtils.degToRad, clamp = (x, a, b) => Math.min(Math.max(x, a), b);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

// ---- a flight: {n, T, kinds, of, scale, count, at(t, i, pos, quat), phases, events}
const flights = new Map();
export function flight(id) {                                  // a recorded run, from the few poses the server picks (viz/exposures.py)
  if (!flights.has(id)) flights.set(id, fetch(`g/${id}/exposures.json`).then(async (r) => { const d = await r.json(); if (!r.ok) throw new Error(d.error); return posed(d); }));
  return flights.get(id);
}
export const spectrum = (x, dark = document.documentElement.dataset.theme === "dark") => tone(dark ? 0.74 : 0.6, 0.17, 25 + 305 * x);                // the colour of one flight of many, at 0 to 1 of all of them
export function tone(L, C, h) {                              // OKLCH -> [r, g, b], 0 to 255
  const a = C * Math.cos(rad(h)), b = C * Math.sin(rad(h)), l = (L + 0.3963377774 * a + 0.2158037573 * b) ** 3, m = (L - 0.1055613458 * a - 0.0638541728 * b) ** 3, s = (L - 0.0894841775 * a - 1.291485548 * b) ** 3;
  return [4.0767416621 * l - 3.3077115913 * m + 0.2309699292 * s, -1.2684380046 * l + 2.6097574011 * m - 0.3413193965 * s, -0.0041960863 * l - 0.7034186147 * m + 1.707614701 * s]
    .map((x) => { const v = clamp(x, 0, 1); return Math.round(255 * (v <= 0.0031308 ? 12.92 * v : 1.055 * v ** (1 / 2.4) - 0.055)); });
}
export function posed(d) {
  if (d.others) d = { ...d, others: d.others.map((o) => ({ x: o.x, ...posed({ n: d.n, kinds: d.kinds, of: d.of, scale: d.scale, T: o.T, count: Math.floor(d.count / 2), poses: o.poses }) })) };
  const p = d.p ?? new Float32Array(Uint8Array.from(atob(d.poses), (c) => c.charCodeAt(0)).buffer);
  return { ...d, at(t, i, pos, quat) {
    const f = clamp((t / d.T) * (d.count - 1), 0, d.count - 1), k = Math.min(Math.floor(f), Math.max(d.count - 2, 0)), a = f - k, A = 7 * (k * d.n + i), B = d.count > 1 ? A + 7 * d.n : A;
    pos.set(p[A] + a * (p[B] - p[A]), p[A + 1] + a * (p[B + 1] - p[A + 1]), p[A + 2] + a * (p[B + 2] - p[A + 2]));
    quat?.set(p[A + 3], p[A + 4], p[A + 5], p[A + 6]).slerp(_q2.set(p[B + 3], p[B + 4], p[B + 5], p[B + 6]), a);
  } };
}

// ---- parts, shared by every picture
let gl = null, W = 0, H = 0;
export const ROD = new THREE.CylinderGeometry(1, 1, 1, 6, 1).rotateX(Math.PI / 2).translate(0, 0, 0.5);
export const BODY = (() => {                                          // a small drone: a board, two arms, four motors
  const list = [[new THREE.BoxGeometry(0.032, 0.032, 0.008), 0, 0, -0.004, 0]];
  for (const [x, y] of [[1, 1], [-1, 1], [-1, -1], [1, -1]].map((v) => v.map((u) => u * 0.0325))) list.push([new THREE.BoxGeometry(Math.hypot(x, y), 0.006, 0.004), x / 2, y / 2, -0.006, Math.atan2(y, x)], [new THREE.CylinderGeometry(0.0055, 0.0055, 0.015, 8).rotateX(Math.PI / 2), x, y, -0.002, 0]);
  const parts = list.map(([g, x, y, z, a]) => g.applyMatrix4(new THREE.Matrix4().makeRotationZ(a).setPosition(x, y, z)).toNonIndexed()), out = new Float32Array(parts.reduce((n, g) => n + g.attributes.position.array.length, 0));
  let o = 0; for (const g of parts) { out.set(g.attributes.position.array, o); o += g.attributes.position.array.length; }
  return new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(out, 3));
})();
const _q = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _p = new THREE.Vector3(), _c = new THREE.Vector3(), _s = new THREE.Vector3(), _m = new THREE.Matrix4(), _m2 = new THREE.Matrix4();
export const rodMatrices = (rods, r) => rods.map(([a, b]) => { const A = new THREE.Vector3(...a), d = new THREE.Vector3(...b).sub(A), L = d.length(); return new THREE.Matrix4().compose(A, new THREE.Quaternion().setFromUnitVectors(Z, d.normalize()), new THREE.Vector3(r, r, L)); });
const mix = (a, b, f) => { const p = a.getHex(), q = b.getHex(), one = (k) => { const x = (p >> k) & 255; return Math.round(x + f * (((q >> k) & 255) - x)); }; return new THREE.Color((one(16) << 16) | (one(8) << 8) | one(0)); };
// A module leaves the picture when it is thrown out (faster than 8 m/s, as in scene.js) or strays far from the others: the picture
// goes on with those that are left. When all of them drift apart, nobody leaves, and drift() draws them where they went.
const THROWN = 8;
const radii = (f) => (f.radius ??= f.of.map((k, i) => (f.kinds[k].length ? Math.max(...f.kinds[k].flat().map((p) => Math.hypot(...p))) : 0.06 * (f.scale[i] ?? 1))));       // m, of the cages
const large = (f) => Math.max(1, Math.max(...radii(f)) / 0.5);          // what counts as far is this many times farther with cages of more than half a metre
const middleOf = (ps) => [0, 1, 2].map((k) => { const v = ps.map((p) => p[k]).sort((a, b) => a - b), n = v.length; return (v[(n - 1) >> 1] + v[n >> 1]) / 2; }), far = (p, c) => Math.hypot(p[0] - c[0], p[1] - c[1], p[2] - c[2]);
function leaves(f) {                                          // s, when each module leaves, if ever
  const dt = f.T / Math.max(f.count - 1, 1), out = new Float64Array(f.n).fill(Infinity), at = (t, ids) => ids.map((i) => { f.at(t, i, _p); return _p.toArray(); });
  for (const ids of f.turns?.map((x) => x.ids) ?? [[...out.keys()]]) {
    let was = at(0, ids); const c0 = middleOf(was), room = 1.2 + 1.6 * Math.max(...was.map((p) => far(p, c0))), end = at(f.T, ids), c1 = middleOf(end), spread = end.map((p) => far(p, c1)).sort((a, b) => a - b)[(ids.length - 1) >> 1];
    let fast = false;
    for (let k = 1; k < f.count; k++) {
      const now = at(k * dt, ids), here = ids.map((_, j) => j).filter((j) => out[ids[j]] === Infinity), c = here.length ? middleOf(here.map((j) => now[j])) : null;
      for (const j of here) { const thrown = !(far(now[j], was[j]) < THROWN * dt); fast ||= thrown; if (thrown || (spread < 2 * large(f) && far(now[j], c) > room)) out[ids[j]] = (k - 1) * dt; }
      was = now;
    }
    if (spread >= 2 * large(f) && !fast) f.apart = true;
  }
  return out;
}
function shown(f, t) {                                        // the modules in the picture: those still there, and of structures that take off in turn the one whose turn it is
  f.out ??= leaves(f); return (f.turns?.findLast((x) => t >= x.t).ids ?? (f.everyone ??= [...Array(f.n).keys()])).filter((i) => f.out[i] >= t);
}
function centre(f, t) {
  let some = shown(f, t); if (!some.length) { t = Math.max(...f.out); some = shown(f, t); }                               // all gone: where the last one was
  _c.set(0, 0, 0); let m = 0; for (const i of some) { f.at(t, i, _p); if (isFinite(_p.x + _p.y + _p.z)) { _c.add(_p); m++; } } return _c.divideScalar(Math.max(m, 1));
}
function reach(f, t) { const c = centre(f, t).clone(); let r = 0; for (const i of shown(f, t)) { f.at(t, i, _p); const d = _p.distanceTo(c); if (isFinite(d)) r = Math.max(r, d + f.radius[i]); } return r; }

// The other flights of many, all in one go: on paper their colours multiply, on the dark they add up. The graphics card puts them
// together in a picture of their own, which becomes a transparent layer under the typical flight. So the page gets one copy, as of any
// other picture: a canvas on which the browser itself multiplies layers is slow in Firefox, to draw and under a moving pointer.
let haze = null;
const cageOf = (rods) => {                                     // all rods of one cage as one shape
  const p = ROD.attributes.position, n = p.count, at = new Float32Array(3 * n * rods.length), index = [], v = new THREE.Vector3();
  rods.forEach((R, r) => { for (let i = 0; i < n; i++) v.fromBufferAttribute(p, i).applyMatrix4(R).toArray(at, 3 * (r * n + i)); for (const i of ROD.index.array) index.push(r * n + i); });
  return new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(at, 3)).setIndex(index);
};
function together(G, cam, dark) {
  if (!haze) {
    const target = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples: 4, depthBuffer: false }), paper = { value: 1 };
    const sheet = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({ uniforms: { sum: { value: target.texture }, paper }, depthTest: false, depthWrite: false, blending: THREE.NoBlending,
      vertexShader: "varying vec2 at; void main() { at = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }",
      fragmentShader: `uniform sampler2D sum; uniform float paper; varying vec2 at; void main() { vec3 c = clamp(texture2D(sum, at).rgb, 0.0, 1.0); float low = min(c.r, min(c.g, c.b));
        gl_FragColor = paper > 0.5 ? vec4(c - low, 1.0 - low) : vec4(c, max(c.r, max(c.g, c.b))); }` }));
    sheet.frustumCulled = false; haze = { target, paper, sheet };
  }
  return (pw, ph) => {
    haze.target.setSize(pw, ph); haze.paper.value = dark ? 0 : 1;
    gl.setRenderTarget(haze.target); gl.setClearColor(dark ? 0 : 0xffffff, 1); gl.clear(); gl.render(G, cam);
    gl.setRenderTarget(null); gl.setClearColor(0, 0); gl.render(haze.sheet, cam);
  };
}
function show(S, cam, canvas, w, h, under) {                  // under: draws what lies below it
  const dpr = Math.min(devicePixelRatio || 1, 2), pw = Math.round(w * dpr), ph = Math.round(h * dpr);
  if (pw > W || ph > H) { W = Math.max(W, pw); H = Math.max(H, ph); gl.setSize(W, H, false); }
  gl.setViewport(0, 0, pw, ph); gl.setScissor(0, 0, pw, ph); gl.setScissorTest(true); gl.setClearColor(0, 0); gl.clear(); under?.(pw, ph); gl.render(S, cam);
  canvas.width = pw; canvas.height = ph; canvas.getContext("2d").drawImage(gl.domElement, 0, H - ph, pw, ph, 0, 0, pw, ph);
}

// Draw it into a canvas w x h px. fill: share of the height it takes; gap: how close the steps stand; span: share of the width;
// base: free share under the ground; line: half the width of a rod in px; axis: px from start to end, in the middle of w; whole: smaller, but no smaller than this share, when the first or the last pose would not fit beside it; 0: never. -> {x(t), t(x), step}: where a moment is.
// A flight too short to show anything moving is one still picture. One whose modules drift apart is drawn where they went.
// lap: [from, to] in s draws one lap where it was flown instead, seen from above, at `right` of the middle (share of the width).
export function expose(canvas, f, { w, h, fill = 0.86, gap = 0.8, span = 0.93, base = 0.07, line = 0.6, solid = 0.96, ghost = 0.3, az = -112, el = 13, axis = null, whole = 0, lap = null, right: aside = 0.17 } = {}) {
  if (!gl) { gl = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true }); gl.setPixelRatio(1); gl.autoClear = false; }
  az = rad(az); el = rad(lap ? 36 : el);
  f.out ??= leaves(f); if (f.apart && !axis && !lap) return drift(canvas, f, { w, h, fill, base, line, solid, ghost });
  const T = f.T, still = !axis && T < 0.3, right = new THREE.Vector3(-Math.sin(az), Math.cos(az), 0), up = new THREE.Vector3(-Math.sin(el) * Math.cos(az), -Math.sin(el) * Math.sin(az), Math.cos(el));
  const most = 6 * large(f), docked = f.events?.find((e) => e.label === "SNAP")?.t ?? 0.5 * T, turn = f.turns && !axis ? f.turns.flatMap((x) => [x.t + 3.2, x.t + 7.2]).concat(T - 0.3).map((t) => [t, reach(f, t)]) : null, then = Math.min(docked + 0.5, T), half = f.turns ? Math.max(...f.turns.map((x) => reach(f, x.t + 7.2))) : Math.min(shown(f, then).length === f.n ? reach(f, then) : Infinity, 0.9 * reach(f, 0) + 0.2, most);          // m: a module that is thrown out of the room does not shrink the others
  const all = [f, ...(f.others ?? [])], flying = (t) => all.filter((o) => o === f || t <= o.T); for (const o of all) radii(o);          // the other flights of many have to fit in as well
  const [low, high] = Array.from({ length: 60 }, (_, i) => (i / 59) * T).flatMap((t) => { const c = centre(f, t).clone().setZ(0); return flying(t).map((o) => tall(o, t, up, c)); }).reduce(([a, b], [c, d]) => [Math.min(a, c), Math.max(b, d)], [Infinity, -Infinity]), need = Math.min(high - low, most);          // m, from the lowest corner of any pose to the highest
  // a lap: its middle, its reach, and the moments at equal steps along the path (it starts from rest, so equal times would pile up)
  const M = 240, moment = (i) => lap[0] + (i / M) * (lap[1] - lap[0]), around = lap && Array.from({ length: M + 1 }, (_, i) => centre(f, moment(i)).clone()), mid = around?.reduce((a, c) => a.add(c), new THREE.Vector3()).divideScalar(M + 1), ring = around && Math.max(...around.map((c) => c.distanceTo(mid)));
  const gone = around?.reduce((a, c, i) => (a.push(i ? a[i - 1] + c.distanceTo(around[i - 1]) : 0), a), []), along = (x) => moment(gone.findIndex((d) => d >= x * gone[M]));
  // the steps: equal in time. Structures that take turns get two each, as wide as they are: still apart, and docked
  const wide = turn?.reduce((a, [, r], i) => (a.push(i ? a[i - 1] + (turn[i - 1][1] + r) * gap : 0), a), []);
  const beside = whole && axis && (w - axis) / 2 / Math.max(side(f, 0, right, -1, centre(f, 0).clone()), side(f, T, right, 1, centre(f, T).clone()), 1e-3);
  const ppm = beside ? Math.min((h * fill) / need, Math.max(beside, (whole * h * fill) / need)) : turn ? Math.min((h * fill) / need, (w * span) / (wide.at(-1) + turn[0][1] + turn.at(-1)[1])) : lap ? Math.min((h * fill) / (2 * ring * Math.sin(el) + 1.7 * half), (0.6 * w) / (2 * (ring + half))) : (h * fill) / need, near = clamp(2.05 * half * ppm * gap, 22, w / 7), N = turn ? turn.length : lap ? Math.max(7, Math.floor((2 * Math.PI * ring) / (2.7 * half))) + 1 : still ? 1 : Math.max(5, Math.round((axis ?? w * span - 1.6 * half * ppm) / near) + 1), sub = f.n > 40 ? 2 : 3, last = (N - 1) * sub, free = turn ? (w * span) / ppm - wide.at(-1) - turn[0][1] - turn.at(-1)[1] : 0;
  const ts = Array.from({ length: N }, (_, i) => (turn ? turn[i][0] : N > 1 ? (i / (N - 1)) * T : T)), mids = ts.map((t) => centre(f, t).clone()), [ahead, behind] = [1, -1].map((s) => ts.map((t, i) => Math.max(...flying(t).map((o) => side(o, t, right, s, mids[i]))) * ppm));
  let from = -w / 2, to = w / 2; if (axis) { from = -axis / 2; to = axis / 2; } else { const inset = w * (1 - span) * 0.35; from += inset + behind[0]; to -= inset + ahead.at(-1); for (let k = 0; k < 4; k++) { const d = (to - from) / Math.max(N - 1, 1); from = Math.max(...behind.map((x, i) => x - i * d)) - w / 2 + inset; to = w / 2 - inset - Math.max(...ahead.map((x, i) => x - (N - 1 - i) * d)); } }      // every step fits in, also one that is wider than the first
  const step = N > 1 ? (to - from) / (N - 1) : near, xs = ts.map((_, i) => (turn ? (wide[i] - wide.at(-1) / 2 + free * (i / (N - 1) - 0.5)) * ppm : N > 1 ? from + i * step : 0));
  const between = (from, to, v) => { let i = 0; while (i < N - 2 && v > from[i + 1]) i++; return N < 2 ? to[0] : to[i] + clamp((v - from[i]) / (from[i + 1] - from[i]), 0, 1) * (to[i + 1] - to[i]); }, order = ts.map((_, i) => i);
  const rods = f.kinds.map((k) => rodMatrices(k, line / ppm)), each = f.of.reduce((a, k) => a + rods[k].length, 0), S = new THREE.Scene(), flat = () => new THREE.MeshBasicMaterial();
  const mesh = (g, n, m = flat()) => { const x = new THREE.InstancedMesh(g, m, Math.max(n, 1)); x.frustumCulled = false; S.add(x); return x; };
  const cage = mesh(ROD, each * N), hair = mesh(ROD, each * (last + 1 - N)), body = mesh(BODY, f.n * N), bg = new THREE.Color(css("--bg")), ink = new THREE.Color(css("--cage"));
  hair.material.depthWrite = false; hair.renderOrder = -1;                                  // the steps in between never hide a full one
  const full = mix(bg, ink, solid), faint = mix(bg, ink, ghost); let a = 0, b = 0, c = 0;
  for (let e = 0; e <= last - (lap ? 1 : 0); e++) {                                          // a lap ends where it began
    const t = lap ? along(e / last) : between(order, ts, e / sub), key = e % sub === 0, x = lap ? 0 : between(order, xs, e / sub), off = lap ? mid.clone().negate() : centre(f, t).clone().setZ(0).negate().addScaledVector(right, x / ppm);
    for (const i of shown(f, t)) {
      f.at(t, i, _p, _q); if (!isFinite(_p.x + _p.y + _p.z + _q.w)) continue;
      _m.compose(_p.add(off), _q, _s.set(1, 1, 1));
      for (const R of rods[f.of[i]]) { _m2.multiplyMatrices(_m, R); if (key) { cage.setMatrixAt(a, _m2); cage.setColorAt(a++, full); } else { hair.setMatrixAt(b, _m2); hair.setColorAt(b++, faint); } }
      if (key) { const k = f.scale[i] ?? 1; body.setMatrixAt(c, _m2.compose(_p, _q, _s.set(k, k, k))); body.setColorAt(c++, full); }
    }
  }
  cage.count = a; hair.count = b; body.count = c;
  const cam = new THREE.OrthographicCamera(-w / 2 / ppm, w / 2 / ppm, h / 2 / ppm, -h / 2 / ppm, 0.01, 100);
  cam.up.set(0, 0, 1); cam.position.set(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)).multiplyScalar(30); cam.lookAt(0, 0, 0);
  if (lap) cam.position.addScaledVector(right, (-aside * w) / ppm); else cam.position.addScaledVector(up, low + h / 2 / ppm - (base * h) / ppm);
  let under = null;
  if (f.others) {                                                                          // the other flights of many, each in its colour, where they were beside the typical one
    const dark = document.documentElement.dataset.theme === "dark", G = new THREE.Scene(), share = 0.34, offs = mids.map((c, i) => c.clone().setZ(0).negate().addScaledVector(right, xs[i] / ppm));
    const blend = { transparent: true, depthTest: false, depthWrite: false, blending: THREE.CustomBlending, blendSrc: dark ? THREE.OneFactor : THREE.ZeroFactor, blendDst: dark ? THREE.OneFactor : THREE.SrcColorFactor };
    const cages = rods.map((r, kind) => { const x = new THREE.InstancedMesh(cageOf(r), new THREE.MeshBasicMaterial(blend), Math.max(f.others.length * N * f.of.filter((k) => k === kind).length, 1)); x.count = 0; x.frustumCulled = false; G.add(x); return x; });
    for (const o of f.others) {
      const tint = new THREE.Color().setRGB(...spectrum(o.x, dark).map((v) => (dark ? (share * v) / 255 : 1 - share * (1 - v / 255))));                // what it adds to the dark, or leaves of the paper
      for (let i = 0; i < N && ts[i] <= o.T; i++) for (const j of shown(o, ts[i])) {
        o.at(ts[i], j, _p, _q); if (!isFinite(_p.x + _p.y + _p.z + _q.w)) continue;
        const x = cages[f.of[j]]; x.setColorAt(x.count, tint); x.setMatrixAt(x.count++, _m.compose(_p.add(offs[i]), _q, _s.set(1, 1, 1)));
      }
    }
    const lay = together(G, cam, dark); under = (...size) => { lay(...size); for (const x of cages) { x.geometry.dispose(); x.material.dispose(); x.dispose(); } };
  }
  show(S, cam, canvas, w, h, under);
  for (const m of [cage, hair, body]) { m.material.dispose(); m.dispose(); }
  return { step, x: (t) => w / 2 + between(ts, xs, t), t: (x) => between(xs, ts, x - w / 2) };
}

const side = (f, t, right, s, c) => { let r = 0; for (const i of shown(f, t)) { f.at(t, i, _p); r = Math.max(r, s * _p.sub(c).dot(right) + f.radius[i]); } return isFinite(r) ? r : 0; };       // m, how far a pose reaches to one side (s: 1 or -1) of the place c

const tall = (f, t, up, c) => { let a = Infinity, b = -Infinity; for (const i of shown(f, t)) { f.at(t, i, _p); const v = _p.sub(c).dot(up); a = Math.min(a, v - f.radius[i]); b = Math.max(b, v + f.radius[i]); } return isFinite(a + b) ? [a, b] : [0, 0.1]; };      // and from its lowest to its highest corner

// Modules that drift apart, where they went: from the side on which they part, at equal steps in time
function drift(canvas, f, { w, h, fill, base, line, solid, ghost }) {
  const a = new THREE.Vector3(), b = new THREE.Vector3(); f.at(f.T, 0, a); let far = 0; for (let i = 1; i < f.n; i++) { f.at(f.T, i, _p); if (_p.distanceTo(a) > far) { far = _p.distanceTo(a); b.copy(_p); } }
  const right = b.sub(a).setZ(0).normalize(); if (right.x < 0) right.negate();
  const el = rad(20), back = new THREE.Vector3(right.y, -right.x, 0).multiplyScalar(Math.cos(el)).setZ(Math.sin(el)), up = new THREE.Vector3().crossVectors(back, right), N = 41, box = new THREE.Box2(), at = new THREE.Vector2();
  for (let e = 0; e < N; e++) for (let i = 0; i < f.n; i++) { f.at((e / (N - 1)) * f.T, i, _p); at.set(_p.dot(right), _p.dot(up)); box.expandByPoint(at.clone().addScalar(f.radius[i])); box.expandByPoint(at.clone().addScalar(-f.radius[i])); }
  const size = box.getSize(new THREE.Vector2()), mid = box.getCenter(new THREE.Vector2()), ppm = Math.min((0.95 * w) / size.x, (h * fill * 0.8) / size.y), rods = f.kinds.map((k) => rodMatrices(k, line / ppm)), S = new THREE.Scene();
  const bg = new THREE.Color(css("--bg")), ink = new THREE.Color(css("--cage")), mesh = (g, n) => { const x = new THREE.InstancedMesh(g, new THREE.MeshBasicMaterial(), n); x.frustumCulled = false; S.add(x); return x; }, cage = mesh(ROD, f.of.reduce((n, k) => n + rods[k].length, 0) * N), body = mesh(BODY, f.n * N); let n = 0, m = 0;
  for (let e = 0; e < N; e++) for (let i = 0; i < f.n; i++) {
    f.at((e / (N - 1)) * f.T, i, _p, _q); const tone = mix(bg, ink, e % 5 === 0 ? solid : ghost * 1.5), k = f.scale[i] ?? 1; _m.compose(_p, _q, _s.set(1, 1, 1));
    for (const R of rods[f.of[i]]) { cage.setMatrixAt(n, _m2.multiplyMatrices(_m, R)); cage.setColorAt(n++, tone); } body.setMatrixAt(m, _m2.compose(_p, _q, _s.set(k, k, k))); body.setColorAt(m++, tone);
  }
  const low = (h * (0.5 - base)) / ppm, cam = new THREE.OrthographicCamera(-w / 2 / ppm, w / 2 / ppm, h / 2 / ppm, -h / 2 / ppm, 0.01, 200); cam.up.set(0, 0, 1); cam.position.copy(back).multiplyScalar(60); cam.lookAt(0, 0, 0);
  cam.position.addScaledVector(right, mid.x).addScaledVector(up, box.min.y + low);
  show(S, cam, canvas, w, h); for (const x of [cage, body]) { x.material.dispose(); x.dispose(); }
  return { step: near0, x: () => w / 2, t: () => 0, still: true };
}
const near0 = 40;

// ---- the picture in a page: <div class="exposure">. at(t) lights one moment and dims the rest; at(null) shows it all.
export class Exposure {
  constructor(el, f, options = {}) {
    Object.assign(this, { el, f, options }); el.innerHTML = '<canvas class="all"></canvas><canvas class="lit"></canvas><span class="when"></span>';
    [this.all, this.lit, this.when] = el.children; let wait;
    this.watch = new ResizeObserver(() => { clearTimeout(wait); if (this.w !== el.clientWidth || this.h !== el.clientHeight) wait = setTimeout(() => this.draw(), 60); }); this.draw(); this.watch.observe(el);
  }
  draw() {
    const w = this.el.clientWidth, h = this.el.clientHeight; if (!w || !h || !this.f) return; Object.assign(this, { w, h });
    this.where = expose(this.all, this.f, { ...this.options, w, h }); this.lit.width = this.all.width; this.lit.height = this.all.height; this.lit.getContext("2d").drawImage(this.all, 0, 0);
    this.el.style.setProperty("--w", `${Math.max(2.4 * this.where.step, 60)}px`); if (this.t != null) this.at(this.t, this.said); this.options.drawn?.(this);
  }
  at(t, say = false) {
    if (this.options.lap || this.where?.still) return;                                     // a place says nothing about its moment there
    this.t = t; this.said = say; if (t == null) { delete this.el.dataset.at; return; }
    if (!this.where) return; const x = this.where.x(t); this.el.dataset.at = "";
    this.el.style.setProperty("--x", `${x - Math.max(1.2 * this.where.step, 30)}px`); this.when.style.left = `${x}px`; this.when.textContent = say ? `${t.toFixed(1)} s` : "";
  }
  // lights what is under the pointer; click(t) gets the moment that was pressed
  follow(click) {
    const t = (e) => this.where?.t(e.clientX - this.el.getBoundingClientRect().left) ?? 0;
    this.el.addEventListener("pointermove", (e) => this.at(t(e), true)); this.el.addEventListener("pointerleave", () => this.at(null)); this.el.addEventListener("click", (e) => click(this.options.lap?.[0] ?? t(e)));
  }
  show(f) { this.f = f; this.draw(); }
}
const live = new Set();
export function redrawAll() { for (const e of live) e.draw(); }
export function mount(el, f, options) { const e = new Exposure(el, f, options); live.add(e); return e; }
