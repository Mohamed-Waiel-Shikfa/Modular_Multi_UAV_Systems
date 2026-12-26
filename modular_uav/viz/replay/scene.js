// The 3-D view of the flight page: every recorded layer of a run, drawn in one scene, the cameras, and what each view needs.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { $ } from "./shared.js";
import { at, base, block, clamp, css, lerp1, lerpVec, REDUCED, S, sizeOf, VIDEO } from "./state.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
export const GHOST_GAIN = 10;                 // the estimate's offset from the truth is drawn x10 (mm are invisible)
export const INPLANE_GAIN = 10;               // a rotor's in-plane force (drag, H-force) is drawn x10 beside its thrust
const ARROW_MAX = 0.6;                 // m, longest force arrow of a Crazyflie (longer ones are clipped, head kept)
const THROWN = 8;                                 // m/s: a fall from 1 m ends at 4.4 m/s, and nothing here flies this fast on purpose
const ORBIT_RATE = THREE.MathUtils.degToRad(7);   // rad per second of sim time, camera "Orbit"
const GRID_X = 16, GRID_Z = 12;        // in-plane air arrows on the vertical slice
const ZUP = new THREE.Vector3(0, 0, 1);

// ------------------------------------------------------------------ layers and their views
// One row per recorded layer (manifest.layers, in its order); its views are the sub-toggles. `needs`: the blocks a
// view draws from; a view is offered when some run has them. `plot`: the view is a group of plot panels.
export const VIEWS = {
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
export const DEFAULT_ON = ["bodies", "target", "est", "thrust", "speed", "smoke", "ground", "air", "weld", "strain"];
export const LABELS = { core: "Bodies and setpoints", estimate: "Onboard estimate", rotors: "Rotors", forces: "Forces on each module",
  smoke: "Wake smoke", flow: "Air-flow slices", welds: "Weld strain", sensors: "IMU output", power: "Battery" };
export const VIEW_OF = Object.fromEntries(Object.entries(VIEWS).flatMap(([layer, vs]) => vs.map((v) => [v.key, { ...v, layer }])));

export const runHas = (r, view) => view.needs.every((b) => r.blocks[b]) && (view.key !== "smoke" || r.man.smoke?.on !== false)
  && (view.key !== "strain" || r.man.welds?.length);
export const offered = (key) => S.runs.some((r) => runHas(r, VIEW_OF[key]));

// ------------------------------------------------------------------ theme
export function readTheme() {
  return {
    dark: document.documentElement.dataset.theme !== "light", ink: css("--ink"), ink2: css("--ink-2"), ink3: css("--ink-3"),
    line: css("--line"), air: css("--air"), thrust: css("--thrust"), runA: css("--run-a"), runB: css("--run-b"),
    cage: css("--cage"), body: css("--body"), grid: css("--grid"), gridMajor: css("--grid-major"), phase: css("--sunken"),
    joint: css("--joint"), smoke: [0, 1, 2, 3, 4].map((i) => css(`--smoke-${i}`)),
    rpm: css("--rpm").split(",").map((c) => c.trim()), rforce: css("--rforce"), total: css("--total"),
    target: css("--target"), focus: css("--focus"), contour: css("--contour"), font: css("--font"),
  };
}

// ------------------------------------------------------------------ 3-D parts
const UNIT_CYL = new THREE.CylinderGeometry(1, 1, 1, 10, 1).rotateX(Math.PI / 2).translate(0, 0, 0.5);   // z 0..1
const UNIT_CONE = new THREE.ConeGeometry(1, 1, 14, 1).rotateX(Math.PI / 2).translate(0, 0, -0.5);       // tip at 0
const _q = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _v = new THREE.Vector3(), _w = new THREE.Vector3();
const _u = new THREE.Vector3(), _box = new THREE.Box3(), _c = new THREE.Color(), _s = { k0: 0, k1: 0, a: 0 };

const _m = new THREE.Matrix4(), _m2 = new THREE.Matrix4(), _one = new THREE.Vector3(1, 1, 1), _sc = new THREE.Vector3(), _tip = new THREE.Vector3();
const ZERO = new THREE.Matrix4().makeScale(0, 0, 0);

// Arrows of one kind for a whole run: two instanced meshes (shafts, heads), so 12 modules x 4 rotors is 2 draw
// calls. set(i, origin, dir, length) per arrow and frame, commit() once per frame. Radius, head and greatest length per arrow.
class ArrowSet {
  constructor(scene, material, size, radius, head) {               // size of each: how many times a Crazyflie's
    radius = size.map((k) => radius * k); head = size.map((k) => head * k); this.most = size.map((k) => ARROW_MAX * Math.max(k, 1));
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
    length = Math.min(length, this.most[i]);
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

export function rampTexture(stops) {                  // raw sRGB bytes; the shaders output them unconverted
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
export const airTicks = () => { const st = niceStep(S.vmax / 4), out = []; for (let v = 0; v <= S.vmax + 1e-9; v += st) out.push(+v.toPrecision(3)); return { st, out }; };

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
export class RunView {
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
    // s, when each module was thrown out of the flight, if ever: from then on neither the camera nor the floor follows it
    this.left = new Float64Array(run.n).fill(Infinity); this.bounds = new THREE.Box3(); this.stops = stopsOf(run);
    if (run.blocks.pose) for (let k = 0; k < run.K; k++) {
      for (let i = 0; i < run.n; i++) {
        const o = base(run, "pose", k) + 7 * i; _v.set(run.data[o], run.data[o + 1], run.data[o + 2]);
        if (k && this.left[i] === Infinity && _v.distanceTo(_w.fromArray(run.data, base(run, "pose", k - 1) + 7 * i)) * run.rate > THROWN) this.left[i] = (k - 1) / run.rate;
        if (k % 5 === 0 && this.left[i] === Infinity) this.bounds.expandByPoint(_v);
      }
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

  limit(i) { return Math.max(this.run.man.modules[i].max_rpm / 1000 / this.hoverOmega[i], 1.1); }          // the most a module's motors reach, as a share of its speed in hover
  usualLimit() { const l = this.run.man.modules.map((m, i) => this.limit(i)).filter(isFinite).sort((a, b) => a - b); return l[l.length >> 1] ?? 1.35; }

  makeModule(mod, idx) {
    const g = new THREE.Group(), k = sizeOf(mod), out = { mod, idx, group: g };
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
    // Crazyflie 2.1, simplified and merged into one mesh: board, arms, motors, k times as large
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
    const sc = this.scene, mo = this.modules, k = (m) => sizeOf(m.mod), R = mo.flatMap((m) => m.rot.map(() => m)), rotors = R.map(k), bodies = mo.map(k);
    let o = 0;
    for (const m of mo) { m.r0 = o; o += m.rot.length; }
    this.thrustSet = new ArrowSet(sc, this.mats.thrust, rotors, 0.0011, 0.009);
    this.rforceSet = new ArrowSet(sc, this.mats.rforce, rotors, 0.0009, 0.008);
    this.aeroSet = new ArrowSet(sc, this.mats.aero, bodies, 0.0024, 0.018);
    this.totalSet = new ArrowSet(sc, this.mats.total, bodies, 0.0019, 0.016);
    this.weldSet = new ArrowSet(sc, this.mats.weld, bodies, 0.0019, 0.016);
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
    m.body.color.set(th.body); m.thrust.color.set(th.thrust); m.aero.color.set(th.air); m.rforce.color.set(th.rforce);
    m.total.color.set(th.total); m.weld.color.set(th.joint); m.ghost.color.set(th.ink); m.target.color.set(th.target);
    m.minor.color.set(th.grid); m.major.color.set(th.gridMajor); this.hemi.intensity = th.dark ? 1.3 : 1.7;
    this.cageCol = new THREE.Color(th.cage); this.focusCol = new THREE.Color(th.focus);
    this.strainCols = [new THREE.Color(th.cage), new THREE.Color(th.joint)];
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

  // The modules that the camera follows at time t: those not thrown out, or the last one that was
  followed(t) { const last = Math.max(...this.left); return [...this.left.keys()].filter((i) => this.left[i] > t || (last <= t && this.left[i] === last)); }
  centre(t, out, ids = this.followed(t)) {                // the middle of the box around them
    const s = at(this.run, t, _s); _box.makeEmpty();
    for (const i of ids) { this.pose(i, s, "pose", _w, _q); _box.expandByPoint(_w); }
    return _box.isEmpty() ? out.set(0, 0, 0) : _box.getCenter(out);
  }

  strainColour(v, out) { return out.copy(this.strainCols[0]).lerp(this.strainCols[1], clamp(v / this.strainMax, 0, 1)); }
  rpmColour(i, krpm, out) {                                     // half of the colours down to standing still, the other half up to the limit of this motor
    const r = krpm / this.hoverOmega[i], x = r < 1 ? Math.max(5 * r, 0) : Math.min(5 + 5 * (r - 1) / (this.limit(i) - 1), 10), j = Math.min(Math.floor(x), 9);
    return out.copy(this.rpmCols[j]).lerp(this.rpmCols[j + 1], x - j);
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
      const k = sizeOf(mo.mod), L0 = A0 * k, Th = mo.mod.hover_thrust_n, Wt = mo.mod.weight_n;
      axis.copy(ZUP).applyQuaternion(quat);
      mo.rot.forEach((rt, j) => {
        const ri = mo.r0 + j;
        if (bodies) {
          this.discs.setMatrixAt(ri, _m.multiplyMatrices(_m2, rt.disc));
          if (speedOn && isFinite(this.hoverOmega[i])) this.rpmColour(i, lerp1(r, "omega", s, 4 * i + j), _c);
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
        if (frac > 1e-4) this.aeroSet.set(i, pos, _u.normalize(), (m.arrows.aero_m_per_10pct_weight * k * frac) / 0.1); else this.aeroSet.hide(i);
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
        const focused = this.marked?.has(i);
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
          const v = d[W + j], live = isFinite(v);
          this.pose(w.i, s, "pose", pe, quat); this.pose(live ? w.j : w.i, s, "pose", pos, quat);    // not joined yet: no line
          P[6 * j] = pe.x; P[6 * j + 1] = pe.y; P[6 * j + 2] = pe.z; P[6 * j + 3] = pos.x; P[6 * j + 4] = pos.y; P[6 * j + 5] = pos.z;
          this.strainColour(live ? v : 0, _c);
          for (let e = 0; e < 2; e++) { C[6 * j + 3 * e] = _c.r; C[6 * j + 3 * e + 1] = _c.g; C[6 * j + 3 * e + 2] = _c.b; }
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
export let renderer, camera, controls;
let offset = null, camAnim = null;
const pan = new THREE.Vector3(), aimed = new THREE.Vector3();        // m: how far the view was moved away from the structure, and what the last frame aimed at
const dirFrom = (az, el) => new THREE.Vector3(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el));
const D = THREE.MathUtils.degToRad;
export const PRESETS = { follow: () => dirFrom(D(-118), D(24)), orbit: () => dirFrom(D(-118), D(24)), tour: () => dirFrom(D(-118), D(20)),
  side: () => dirFrom(D(-90), D(6)), top: () => dirFrom(D(-90), D(88)) };
const targets = [], FLOOR_VIEW = 0.12;           // m, the camera never aims lower: a structure on the floor keeps its floor in view

export function initRenderer() {
  renderer = new THREE.WebGLRenderer({ canvas: $("canvas"), antialias: true, alpha: true, preserveDrawingBuffer: VIDEO });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setScissorTest(true);
  camera = new THREE.PerspectiveCamera(34, 1, 0.01, 200);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = !REDUCED && !VIDEO; controls.dampingFactor = 0.12;
  controls.maxPolarAngle = D(89); controls.minDistance = 0.15; controls.maxDistance = 40;
  controls.addEventListener("change", () => { S.dirty = true; });
  controls.addEventListener("start", () => { camAnim = null; if (S.cam === "orbit") setCam("follow", false, true); if (S.cam === "tour") leaveTour(); });
  new ResizeObserver(resize).observe($("view"));
}
// Moving the view: with the right button, with Shift, or with any drag while the hand is on. It stays moved, relative to the structure.
export function setHand(on) {
  controls.mouseButtons.LEFT = on ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE; controls.touches.ONE = on ? THREE.TOUCH.PAN : THREE.TOUCH.ROTATE;
  $("view").dataset.hand = String(on);
}
export function moveView(x, y) {                          // by a share of the view's height, to the right and up
  const far = camera.position.distanceTo(controls.target) * 2 * Math.tan(D(camera.fov / 2));
  _v.setFromMatrixColumn(camera.matrixWorld, 0).multiplyScalar(x * far).addScaledVector(_w.setFromMatrixColumn(camera.matrixWorld, 1), y * far);
  controls.target.add(_v); camera.position.add(_v);
  S.dirty = true;
}

// m, how far away the chosen camera has to stand to have every module in view at time t, from whichever side it looks: a flat
// structure can be seen from closer than a pyramid.
function need(v, t, ids = v.followed(t)) {
  const s = at(v.run, t, _s), c = v.centre(t, _u, ids), tan = Math.tan(D(camera.fov / 2)), up = PRESETS[S.cam]().z, flat = Math.sqrt(1 - up * up); let far = 0;
  for (const i of ids) {
    const { x, y, z } = lerpVec(v.run, "pose", s, 7 * i, _w).sub(c), out = Math.hypot(x, y), R = v.modules[i].radius;
    far = Math.max(far, out * flat + (out * up + Math.abs(z) * flat + R) / (tan * (S.free ?? 1)), (out + R) * (0.3 + 1 / (tan * camera.aspect)));
  }
  return 1.15 * far;
}
function frameDistance() {                                // for the typical moment of the mission: on the way home the modules stand far apart
  S.frame = Math.max(...S.views.map((v) => {
    const home = v.run.man.phases?.find((p) => p.phase === "HOME")?.t0 ?? v.run.duration;
    return Array.from({ length: 21 }, (_, i) => need(v, (i * home) / 20)).sort((a, b) => a - b)[10];
  }));
  return S.frame = clamp(S.frame, 0.6, 30);
}
// When the modules stand or drift further apart than that, the camera backs off by this factor to keep them all in view.
const backOff = () => clamp(Math.max(...S.views.map((v) => need(v, S.t))) / S.frame, 1, 12);
// ---- the tour of several structures: all of them, each one from its take-off to that of the next, then all of them again. It
// depends on the time of the flight alone, so a moment always looks the same.
const GO = 1.8, tour = { near: 1, from: null };                                         // s, from one stop to the next
export function stopsOf(run) {                              // [{t, ids}]: from t on the camera is on its way to these modules; null: nothing to visit
  const { missions = [], phases = [] } = run.man, n = missions.length, all = missions.flatMap((m) => m.ids);
  const when = (i, name, otherwise) => phases.find((p) => p.mission === i && p.phase === name)?.t0 ?? otherwise;
  const each = (f) => missions.map((_, i) => f(i)), up = each((i) => when(i, "APPROACH", 0));
  let go = up.map((t, i) => (i ? t : 0.7)), end = Math.max(...each((i) => when(i, "WAIT", when(i, "HOME", 0))));
  if (up.every((t) => t === up[0])) {                       // they fly at the same time: a visit to each while they are docked
    const from = Math.max(...each((i) => when(i, "HOVER", 0)));
    end = Math.min(...each((i) => when(i, "LAND", when(i, "HOME", run.duration)))) - GO;
    go = each((i) => from + (i * (end - from)) / n);
    if (end - from < 1.5 * GO * n) return null;
  }
  return n > 1 ? [{ t: -Infinity, ids: all }, ...missions.map((m, i) => ({ t: go[i], ids: m.ids })), { t: end, ids: all }] : null;
}
const _from = new THREE.Vector3();
function tourAt(v, t, out) {                                // m, how far away the camera stands; out: what it looks at
  const i = v.stops.findLastIndex((s) => t >= s.t), f = clamp((t - v.stops[i].t) / GO, 0, 1), e = f * f * (3 - 2 * f);
  const look = (stop, c) => { const left = stop.ids.filter((m) => v.left[m] > t), ids = left.length ? left : stop.ids; const far = need(v, t, ids); v.centre(t, c, ids); return Math.max(far, 0.6); };
  const far = look(v.stops[i], out);
  if (e === 1 || !i) return far;
  const before = look(v.stops[i - 1], _from); out.lerpVectors(_from, out, e);
  return before ** (1 - e) * far ** e;
}
function leaveTour() {                                      // the user takes over: the picture stays where it is
  const c = controls.target.clone(), off = camera.position.clone().sub(c);
  setCam("follow", false, true); S.back = backOff(); offset = off.divideScalar(S.back);
  S.views[0].centre(S.t, pan); pan.z = Math.max(pan.z, FLOOR_VIEW); pan.subVectors(c, pan); aimed.copy(c);
}
export function zoom(f) {
  if (S.cam === "tour") { tour.near = clamp(tour.near * f, 0.4, 3); S.dirty = true; return; }
  if (camAnim) { offset = camAnim.to.clone(); camAnim = null; }
  offset.setLength(clamp(offset.length() * f, controls.minDistance, controls.maxDistance));
  camera.position.copy(controls.target).addScaledVector(offset, S.back);
  if (S.orbit) S.orbit = { t: S.t, offset: offset.clone() };
  S.dirty = true;
}

export function setCam(name, animate = true, keep = false) {
  if (name === "tour") { tour.near = 1; tour.from = animate && !REDUCED && !VIDEO ? { c: controls.target.clone(), off: camera.position.clone().sub(controls.target), t0: performance.now() } : null; }
  S.cam = name; if (!keep) { pan.set(0, 0, 0); aimed.copy(controls.target); }
  for (const b of document.querySelectorAll("[data-cam]")) b.setAttribute("aria-pressed", String(b.dataset.cam === name));
  if (!keep) {
    const to = PRESETS[name]().multiplyScalar(frameDistance());
    if (!animate || REDUCED || VIDEO || !offset) { offset = to; camAnim = null; }
    else camAnim = { from: offset.clone(), to, t0: performance.now(), dur: 450 };
  }
  S.orbit = { t: S.t, offset: (camAnim ? camAnim.to : offset).clone() };
  S.dirty = true;
}

export function resize() {
  const el = $("view"), w = el.clientWidth, h = el.clientHeight;
  if (!w || !h || !renderer) return;
  renderer.setSize(w, h, false);
  // the lines of text on top and the buttons below take a part of the height: the picture moves into the rest, and starts far enough away to fit there
  const part = w / Math.max(S.views.length, 1), lines = Math.min($("titles").offsetHeight, 0.4 * h), bar = Math.min(document.querySelector(".cams").offsetHeight * 1.4, 0.2 * h);
  S.free = (h - lines - bar) / h;
  camera.aspect = part / h; camera.setViewOffset(part, h, 0, (bar - lines) / 2, part, h);
  S.dirty = true;
}

const _orb = new THREE.Vector3(), _off = new THREE.Vector3();
export function currentOffset() {
  if (camAnim) {
    const f = clamp((performance.now() - camAnim.t0) / camAnim.dur, 0, 1), e = 1 - (1 - f) ** 3;
    const len = THREE.MathUtils.lerp(camAnim.from.length(), camAnim.to.length(), e);
    offset = camAnim.from.clone().normalize().lerp(camAnim.to.clone().normalize(), e).setLength(len);
    if (f >= 1) { camAnim = null; S.orbit = { t: S.t, offset: offset.clone() }; }
    S.dirty = true;
    return offset;
  }
  if (S.cam === "orbit") return _orb.copy(S.orbit.offset).applyAxisAngle(ZUP, ORBIT_RATE * (S.t - S.orbit.t));
  return offset;
}

export function viewTargets() {
  S.views.forEach((v, i) => { const c = (targets[i] ??= new THREE.Vector3()); v.centre(S.t, c); c.z = Math.max(c.z, FLOOR_VIEW); c.add(pan); });
  return targets;
}
function stand() {                                          // where the camera is now: what each view looks at, and the way from there to the camera
  if (S.cam !== "tour") return [viewTargets(), _off.copy(currentOffset()).multiplyScalar(S.back)];
  const far = Math.max(...S.views.map((v, i) => { const c = (targets[i] ??= new THREE.Vector3()), d = tourAt(v, S.t, c); c.z = Math.max(c.z, FLOOR_VIEW); return d; })) * tour.near;
  _off.copy(PRESETS.tour()).applyAxisAngle(ZUP, 0.4 * ORBIT_RATE * S.t).multiplyScalar(far);
  if (tour.from) {                                          // it was just chosen: from where the camera was
    const f = clamp((performance.now() - tour.from.t0) / 700, 0, 1), e = 1 - (1 - f) ** 3;
    targets[0].lerpVectors(tour.from.c, targets[0], e); _off.lerpVectors(tour.from.off, _off, e);
    if (f >= 1) tour.from = null;
    S.dirty = true;
  }
  return [targets, _off];
}

export function render() {
  const el = $("view"), w = el.clientWidth, h = el.clientHeight, n = S.views.length;
  pan.add(controls.target).sub(aimed);                                                 // what the user moved since the last frame
  if (!camAnim && S.cam !== "orbit" && S.cam !== "tour") offset = (offset ?? new THREE.Vector3()).copy(camera.position).sub(controls.target).divideScalar(S.back);   // keep the user's orbit
  S.back = backOff();
  const [tg, off] = stand();
  S.views.forEach((v, i) => {
    v.update(S.t, S.on);
    camera.position.copy(tg[i]).add(off); camera.lookAt(tg[i]);
    renderer.setViewport((i * w) / n, 0, w / n, h); renderer.setScissor((i * w) / n, 0, w / n, h);
    if (v.smoke) v.smokeMat.uniforms.uScale.value = (renderer.getPixelRatio() * h) / (2 * Math.tan(D(camera.fov / 2)));
    renderer.render(v.scene, camera);
  });
  controls.target.copy(tg[0]); camera.position.copy(tg[0]).add(off); camera.lookAt(tg[0]); aimed.copy(tg[0]);
}

export function moduleAt(x, y, width, height) {         // px in the view -> [run, module] under it, or null
  const n = S.views.length, w = width / n, i = clamp(Math.floor(x / w), 0, n - 1), [tg, off] = stand();
  camera.position.copy(tg[i]).add(off); camera.lookAt(tg[i]); camera.updateMatrixWorld();
  const ray = new THREE.Raycaster();
  ray.setFromCamera(new THREE.Vector2(((x - i * w) / w) * 2 - 1, -(y / height) * 2 + 1), camera);
  const hit = S.views[i].pickModule(ray.ray, S.t);
  return hit >= 0 ? [i, hit] : null;
}
export const animating = () => !!camAnim || !!tour.from;
export function aim() {                                  // the first look: at the structure, from where the camera stands
  const c = S.views[0].centre(S.t, new THREE.Vector3()); c.z = Math.max(c.z, FLOOR_VIEW);
  controls.target.copy(c); camera.position.copy(c).addScaledVector(offset, S.back); aimed.copy(c);
}
