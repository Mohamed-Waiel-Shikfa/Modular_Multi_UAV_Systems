// Fly page, the 3-D plan: the keyframes of POST /api/preview (viz/preview.py) played as a morph. Each
// keyframe is the planned state of every module (world position m, quaternion x y z w); between two keyframes the
// modules ease from one state to the next, then hold. Not a simulation: everything is assumed to succeed.
// World frame z up, metres. Colours are the CSS tokens of theme.css (read again on a theme change).
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const REDUCED = matchMedia("(prefers-reduced-motion: reduce)").matches;
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
const ease = (x) => (x < 0.5 ? 4 * x * x * x : 1 - (-2 * x + 2) ** 3 / 2);           // in-out cubic
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const D = THREE.MathUtils.degToRad;
const [_v, _r, _u, _t, _d, _c] = Array.from({ length: 6 }, () => new THREE.Vector3()), _b = new THREE.Box3();
const MOVE = 0.85, LAP = 2.8, HOLD = 0.75, FIRST_HOLD = 0.9, LAST_HOLD = 1.4, REDUCED_HOLD = 1.5, REST = 2.2;   // s of page time; REST: after one part on its own
const HOME = new THREE.Vector3(Math.cos(D(24)) * Math.cos(D(-118)), Math.cos(D(24)) * Math.sin(D(-118)), Math.sin(D(24)));     // from where the camera looks first

export class Scene {
  constructor(canvas, host, onTick) {
    this.canvas = canvas; this.host = host; this.onTick = onTick;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.camera = new THREE.PerspectiveCamera(34, 1, 0.01, 400);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = !REDUCED; this.controls.dampingFactor = 0.12;
    this.controls.maxPolarAngle = D(89); this.controls.minDistance = 0.15; this.controls.maxDistance = 80;
    this.controls.addEventListener("change", () => { this.dirty = true; });
    this.scene = new THREE.Scene();
    this.ray = new THREE.Raycaster();
    this.pointer = new THREE.Vector2();
    this.world = new THREE.Group(); this.scene.add(this.world);
    this.playing = true; this.clock = 0; this.last = null; this.dirty = true; this.sig = null; this.only = null; this.fit = 1; this.pan = new THREE.Vector3(); this.aimed = new THREE.Vector3();
    this.mats = { minor: new THREE.LineBasicMaterial(), major: new THREE.LineBasicMaterial() };
    this.retheme();
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    const loop = (now) => { this.frame(now); requestAnimationFrame(loop); };
    requestAnimationFrame(loop);
  }

  retheme() {
    this.col = {
      grid: new THREE.Color(css("--grid")), major: new THREE.Color(css("--grid-major")), disc: new THREE.Color(css("--disc")),
      fail: new THREE.Color(css("--fail")), weld: new THREE.Color(css("--mint")), cage: new THREE.Color(css("--cage")), bond: new THREE.Color(css("--ink-3")),
      ink: new THREE.Color(css("--ink-2")), way: new THREE.Color(css("--lime")), path: new THREE.Color(css("--focus")), shadow: new THREE.Color(css("--ink")),
      light: document.documentElement.dataset.theme === "light",
    };
    this.mats.minor.color.copy(this.col.grid); this.mats.major.color.copy(this.col.major);
    if (this.mods) for (const m of this.mods) { m.shadow.material.color.copy(this.col.shadow); m.arms.material.color.copy(this.col.ink); m.base = this.cageColour(m.colour); }
    if (this.paths) for (const p of this.paths) p.material.color.copy(p.userData.way ? this.col.way : this.col.path);
    if (this.points) for (const p of this.points) p.material.color.copy(this.col.way);
    this.dirty = true;
  }

  // One kind of module: the ink of the drawings. Several kinds, or a colour the scenario sets: that colour, deep
  // enough to be seen on the light floor.
  cageColour(rgb) {
    const c = new THREE.Color(...rgb);
    if (this.own) return c;
    return this.kinds > 1 ? (this.col.light ? c.lerp(this.col.ink, 0.35) : c) : this.col.cage.clone();
  }

  resize() {
    const w = this.host.clientWidth, h = this.host.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h; this.camera.setViewOffset(w, h, 0, -0.07 * h, w, h);         // lower, below the lines of text on top
    this.dirty = true;
  }

  // ------------------------------------------------------------------ building
  set(pv, own = false) {
    // own: the scenario sets the cage colour. A new preview; keep the scene (and the play head) when only numbers that do not move anything changed
    const sig = JSON.stringify([pv.missions.map((m) => [m.types, m.kinds, m.states, m.pairs, m.circle, m.path]), pv.keyframes.map((k) => k.id)]);
    this.pv = pv; this.own = own; this.kinds = new Set(pv.missions.flatMap((m) => Object.values(m.types).map((t) => t.name))).size;
    if (sig === this.sig) {
      for (const o of this.mods) o.failing = !!pv.missions[o.mi].mask?.[o.i];
      this.dirty = true;
      return false;
    }
    const structural = !this.pv0 || this.pv0.missions.length !== pv.missions.length || this.pv0.missions.some((m, i) => m.N !== pv.missions[i].N || m.cage !== pv.missions[i].cage);
    this.sig = sig; this.pv0 = pv;
    this.build(pv);
    this.timeline();
    if (!this.savedView && structural) { this.controls.target.set(0, 0, 0); this.camera.position.copy(HOME); this.fit = 1; this.pan.set(0, 0, 0); this.aimed.set(0, 0, 0); }       // else the view stays as it was turned
    if (this.only != null) this.show(Math.min(this.only, this.segs.length - 1));
    this.clock = Math.min(this.clock, this.total - 1e-3);
    this.dirty = true;
    return true;
  }

  build(pv) {
    const geos = new Set(), materials = new Set();
    this.world.traverse((object) => {
      if (object.geometry) geos.add(object.geometry);
      if (object.material && object.material !== this.mats.minor && object.material !== this.mats.major) materials.add(object.material);
    });
    this.world.clear();
    for (const geometry of geos) geometry.dispose();
    for (const material of materials) material.dispose();
    const box = new THREE.Box3();
    for (const m of pv.missions) for (const s of m.states) for (const p of s.pos) box.expandByPoint(new THREE.Vector3(...p));
    for (const m of pv.missions) if (m.circle) {
      const c = m.circle, ext = 0.2;
      box.expandByPoint(new THREE.Vector3(c.cx - c.r - ext, c.cy - c.r - ext, c.z)).expandByPoint(new THREE.Vector3(c.cx + c.r + ext, c.cy + c.r + ext, c.z));
    }
    for (const m of pv.missions) for (const p of m.path?.line ?? []) box.expandByPoint(new THREE.Vector3(...p));
    this.size = Math.max(0.1, ...pv.missions.flatMap((m) => Object.values(m.types).map((t) => t.radius)));
    this.floor(box.expandByScalar(this.size));
    this.mods = []; this.paths = []; this.points = [];
    const rodGeo = new Map(), bodyGeo = new Map();
    pv.missions.forEach((m, mi) => {
      for (const [k, t] of Object.entries(m.types)) {
        const key = `${mi}:${k}`, g = new THREE.BufferGeometry();
        g.setAttribute("position", new THREE.Float32BufferAttribute(t.rods.flat(2), 3)); rodGeo.set(key, g);
        // body: four arms to the rotors and a ring per propeller, at the drone's own size
        const a = t.arm / Math.SQRT2, r = t.prop, pts = [], ring = [];
        for (const [sx, sy] of [[1, 1], [-1, 1], [-1, -1], [1, -1]]) {
          pts.push(0, 0, 0, sx * a, sy * a, 0);
          for (let j = 0; j < 20; j++) {
            const u = (j / 20) * 2 * Math.PI, v = ((j + 1) / 20) * 2 * Math.PI;
            ring.push(sx * a + r * Math.cos(u), sy * a + r * Math.sin(u), 0, sx * a + r * Math.cos(v), sy * a + r * Math.sin(v), 0);
          }
        }
        const bg = new THREE.BufferGeometry(); bg.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
        const rg = new THREE.BufferGeometry(); rg.setAttribute("position", new THREE.Float32BufferAttribute(ring, 3));
        bodyGeo.set(key, { arms: bg, rings: rg, radius: Math.max(t.radius, a + r) });
      }
      m.kinds.forEach((k, i) => {
        const t = m.types[k], key = `${mi}:${k}`, group = new THREE.Group();
        const color = this.cageColour(t.color);
        const cage = new THREE.LineSegments(rodGeo.get(key), new THREE.LineBasicMaterial({ color, transparent: true }));
        const body = bodyGeo.get(key);
        const arms = new THREE.LineSegments(body.arms, new THREE.LineBasicMaterial({ color: this.col.ink, transparent: true, opacity: 0.9 }));
        const rings = new THREE.LineSegments(body.rings, new THREE.LineBasicMaterial({ color: this.col.disc, transparent: true }));
        group.add(cage, arms, rings);
        const shadow = new THREE.Mesh(new THREE.CircleGeometry(Math.max(0.7 * body.radius, 0.02), 28),
          new THREE.MeshBasicMaterial({ color: this.col.shadow, transparent: true, opacity: 0.1, depthWrite: false }));
        shadow.position.z = 0.0008;
        this.world.add(group, shadow);
        this.mods.push({ mi, i, group, cage, arms, rings, shadow, base: color, colour: t.color, radius: Math.max(0.018, body.radius * 0.57), failing: !!(m.mask && m.mask[i]) });
      });
      if (m.circle) {
        const c = m.circle, pts = [];
        for (let j = 0; j <= 160; j++) { const u = (j / 160) * 2 * Math.PI; pts.push(new THREE.Vector3(c.cx + c.r * Math.cos(u), c.cy + c.r * Math.sin(u), c.z)); }
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
          new THREE.LineDashedMaterial({ color: this.col.path, dashSize: 0.06, gapSize: 0.05, transparent: true, opacity: 0.35 }));
        line.computeLineDistances(); line.userData.mi = pv.missions.indexOf(m);
        this.world.add(line); this.paths.push(line);
      }
    });
    // a path: its line, and its points, which can be moved with the pointer when there is one structure
    for (const m of pv.missions) if (m.path) {
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(m.path.line.map((p) => new THREE.Vector3(...p))), new THREE.LineBasicMaterial({ color: this.col.way, transparent: true, opacity: 0.35 }));
      line.userData.way = true; this.world.add(line); this.paths.push(line);
      for (const [i, p] of m.path.points.entries()) {
        const ball = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 12), new THREE.MeshBasicMaterial({ color: this.col.way })); ball.position.set(...p); ball.userData.i = i;
        const foot = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(...p), new THREE.Vector3(p[0], p[1], 0)]), new THREE.LineBasicMaterial({ color: this.col.way, transparent: true, opacity: 0.35 })); foot.userData.way = true;
        ball.userData.foot = foot; this.world.add(ball, foot); this.points.push(ball);
      }
    }
    // welds: a line between the centres of every docked pair
    const pairs = pv.missions.flatMap((m, mi) => m.pairs.map(([a, b]) => [mi, a, b]));
    const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(new Float32Array(pairs.length * 6), 3));
    this.bondPairs = pairs;
    this.bonds = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: this.col.bond, transparent: true, opacity: 0 }));
    this.bonds.frustumCulled = false;
    this.world.add(this.bonds);
    this.index = new Map(this.mods.map((o, n) => [`${o.mi}:${o.i}`, n]));
  }

  // The point of the path that is being edited stands out. null: none
  point(i) { this.lit = i; this.dirty = true; }
  pointAt(clientX, clientY) {                                                // the point under the pointer, a finger wide
    const box = this.canvas.getBoundingClientRect(); let best = null, near = 14;
    for (const p of this.points ?? []) { _v.copy(p.position).project(this.camera); const d = Math.hypot((_v.x + 1) / 2 * box.width - (clientX - box.left), (1 - _v.y) / 2 * box.height - (clientY - box.top)); if (d < near) { near = d; best = p; } }
    return best;
  }
  movePoint(p, clientX, clientY) {                                           // at its own height; -> its new place
    const box = this.canvas.getBoundingClientRect(), ray = this.ray.ray, z = p.position.z;
    this.pointer.set(2 * (clientX - box.left) / box.width - 1, 1 - 2 * (clientY - box.top) / box.height); this.ray.setFromCamera(this.pointer, this.camera);
    const t = (z - ray.origin.z) / ray.direction.z; if (!(t > 0 && t < 200)) return p.position;
    p.position.copy(ray.origin).addScaledVector(ray.direction, t); p.position.z = z;
    p.userData.foot.geometry.setFromPoints([p.position, new THREE.Vector3(p.position.x, p.position.y, 0)]); this.dirty = true; return p.position;
  }

  enterPickView(index) {
    const points = this.pv.missions[0].states[index]?.pos;
    this.savedView = { position: this.camera.position.clone(), target: this.controls.target.clone() };
    if (!points) return;
    const box = new THREE.Box3().setFromPoints(points.map((p) => new THREE.Vector3(...p)));
    const flat = box.max.z - box.min.z < 0.03;
    box.expandByScalar(Math.max(...this.mods.map((m) => m.radius)) * 1.8);
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    const polar = D(flat ? 17 : 48), azimuth = D(-98);
    const direction = new THREE.Vector3(Math.sin(polar) * Math.cos(azimuth), Math.sin(polar) * Math.sin(azimuth), Math.cos(polar));
    const distance = 1.23 * sphere.radius / (Math.sin(D(this.camera.fov / 2)) * Math.min(1, this.camera.aspect));
    this.controls.target.copy(sphere.center);
    this.camera.position.copy(sphere.center).addScaledVector(direction, distance);
    this.controls.update();
    this.goto(index);
  }

  leavePickView() {
    if (!this.savedView) return;
    const { position, target } = this.savedView;
    this.camera.position.copy(position);
    this.controls.target.copy(target);
    this.controls.update();
    this.savedView = null;
  }

  pick(ids) {
    this.reach = null;                     // pick radii follow the poses shown now (moduleAt recomputes them)
    this.selected = ids;
    if (!ids) this.hovered = null;
    this.dirty = true;
  }

  hoverModule(id) {
    if (this.hovered !== id) { this.hovered = id; this.dirty = true; }
  }

  moduleAt(clientX, clientY) {
    if (!this.mods) return null;
    const bounds = this.canvas.getBoundingClientRect();
    this.pointer.set(2 * (clientX - bounds.left) / bounds.width - 1,
      1 - 2 * (clientY - bounds.top) / bounds.height);
    this.ray.setFromCamera(this.pointer, this.camera);
    // Neighbouring cages' bounding spheres overlap, so the first sphere the ray enters is often a neighbour.
    // Pick the module whose centre lies nearest the ray (within its radius); near-ties go to the nearer one,
    // so the top of a stacked layout wins over the module hidden under it.
    // A module answers within 0.6 x the distance to its nearest neighbour: its whole cell, corners included
    // (a hexagon's corner is 0.58 pitch from its centre), so clicks between cage centres land too.
    const centres = this.mods.map((m) => m.group.getWorldPosition(new THREE.Vector3()));
    if (!this.reach || this.reach.length !== centres.length)
      this.reach = centres.map((c, i) => 0.6 * Math.min(4 * this.mods[i].radius,
        ...centres.filter((_, j) => j !== i).map((d) => c.distanceTo(d))));
    const ray = this.ray.ray;
    let best = null, bestOff = Infinity, bestDepth = Infinity;
    for (const [i, module] of this.mods.entries()) {
      const centre = centres[i], reach = this.reach[i];
      const off = Math.sqrt(ray.distanceSqToPoint(centre));
      if (off > reach) continue;
      const depth = ray.origin.distanceTo(centre);
      const tie = Math.abs(off - bestOff) < 0.25 * reach;
      if (tie ? depth < bestDepth : off < bestOff) { best = module; bestOff = off; bestDepth = depth; }
    }
    return best;
  }

  floor(box) {
    const c = box.getCenter(new THREE.Vector3()), s = box.getSize(new THREE.Vector3());
    const E = Math.ceil(Math.max(s.x, s.y, 1) / 2 + 1), cx = Math.round(c.x * 2) / 2, cy = Math.round(c.y * 2) / 2;
    const step = E > 8 ? 0.5 : 0.1, every = E > 8 ? 2 : 5, minor = [], major = [];
    for (let i = -Math.round(E / step); i <= Math.round(E / step); i++) {
      const v = i * step;
      (i % every === 0 ? major : minor).push(cx + v, cy - E, 0, cx + v, cy + E, 0, cx - E, cy + v, 0, cx + E, cy + v, 0);
    }
    for (const [pts, mat] of [[minor, this.mats.minor], [major, this.mats.major]]) {
      const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
      this.world.add(new THREE.LineSegments(g, mat));
    }
  }

  // How far the camera must stand to keep a box in view, seen along dir
  distance(b, target, dir) {
    const right = _r.crossVectors(THREE.Object3D.DEFAULT_UP, dir).normalize(), up = _u.crossVectors(dir, right), tan = Math.tan(D(this.camera.fov / 2));
    let far = 0.45;
    for (let i = 0; i < 8; i++) {
      _v.set(i & 1 ? b.max.x : b.min.x, i & 2 ? b.max.y : b.min.y, i & 4 ? b.max.z : b.min.z).sub(target);
      far = Math.max(far, _v.dot(dir) + Math.max(Math.abs(_v.dot(right)) / (0.8 * tan * this.camera.aspect), Math.abs(_v.dot(up)) / (0.7 * tan)));
    }
    return Math.min(far, 70);
  }

  // The camera stays with the modules, from the side and as near as the user turned it. lap: 0..1, how much of the whole circle or path it shows
  follow(lap = 0) {
    const b = _b.makeEmpty();
    this.pan.add(this.controls.target).sub(this.aimed);                                // moved by hand: right button, or Shift
    for (const o of this.mods) b.expandByPoint(o.group.position);
    b.expandByScalar(this.size);
    const target = b.getCenter(_t), dir = _d.subVectors(this.camera.position, this.controls.target), far = dir.length(); dir.divideScalar(far);
    let need = this.distance(b, target, dir);
    if (lap) {
      for (const m of this.pv.missions) if (m.circle) { const { cx, cy, r, z } = m.circle; b.expandByPoint(_v.set(cx - r, cy - r, z)); b.expandByPoint(_v.set(cx + r, cy + r, z)); } else for (const p of m.path?.line ?? []) b.expandByPoint(_v.set(...p));
      const all = b.getCenter(_c); need += lap * (this.distance(b, all, dir) - need); target.lerp(all, lap);
    }
    this.controls.target.copy(target.add(this.pan)); this.aimed.copy(target); this.camera.position.copy(target).addScaledVector(dir, (need * far) / this.fit); this.camera.lookAt(target);
    this.fit = need;
  }

  // ------------------------------------------------------------------ timeline
  timeline() {
    const ks = this.pv.keyframes, out = [];
    let t = 0;
    ks.forEach((k, n) => {
      const move = n === 0 || REDUCED ? 0 : k.id === "circle" || k.id === "path" ? LAP : MOVE;
      const hold = REDUCED ? REDUCED_HOLD : n === 0 ? FIRST_HOLD : n === ks.length - 1 ? LAST_HOLD : HOLD;
      out.push({ t0: t, move, hold }); t += move + hold;
    });
    this.segs = out; this.total = t;
  }

  where(clock) {
    // (keyframe index, eased transition 0..1, s into the hold or -1, fraction of this keyframe's segment)
    let k = this.segs.length - 1;
    while (k > 0 && this.segs[k].t0 > clock) k--;
    const s = this.segs[k], dt = clock - s.t0;
    const e = s.move ? ease(clamp(dt / s.move, 0, 1)) : 1;
    return { k, e, raw: s.move ? clamp(dt / s.move, 0, 1) : 1, hold: dt >= s.move ? dt - s.move : -1, frac: clamp(dt / (s.move + s.hold), 0, 1) };
  }

  // One part of the plan again and again, or all of it (null)
  show(k) { this.only = k; if (k != null && this.segs?.[k]) this.clock = this.segs[k].t0; this.dirty = true; }
  goto(k) { if (this.segs?.[k]) { this.clock = this.segs[k].t0 + (k === 0 ? 0 : this.segs[k].move); this.dirty = true; } }
  setPlaying(on) { this.playing = on; this.last = null; this.dirty = true; }

  // ------------------------------------------------------------------ per frame
  frame(now) {
    if (this.controls.enableDamping) this.controls.update();
    if (!this.pv || !this.segs) { if (this.dirty) { this.renderer.render(this.scene, this.camera); this.dirty = false; } return; }
    if (this.playing && document.visibilityState === "visible") {
      const s = this.segs[this.only], from = s?.t0 ?? 0, long = s ? s.move + REST : this.total;
      if (this.last != null) this.clock = from + ((this.clock - from + Math.min((now - this.last) / 1000, 0.1)) % long);
      this.last = now; this.dirty = true;
    } else this.last = null;
    if (!this.dirty) return;
    const w = this.only == null ? this.where(this.clock) : this.where(Math.min(this.clock, this.segs[this.only].t0 + this.segs[this.only].move + this.segs[this.only].hold - 1e-3));
    this.pose(w);
    const id = this.pv.keyframes[w.k].id;
    if (!this.savedView && !this.held) this.follow(id === "circle" ? smooth(0, 0.18, w.raw) * (1 - smooth(0.86, 1, w.raw)) : id === "path" ? (this.only != null ? 1 : smooth(0, 0.18, w.raw)) : 0);
    if (this.points?.length) { const far = this.camera.position.distanceTo(this.controls.target); for (const p of this.points) p.scale.setScalar(far * (p.userData.i === this.lit ? 0.0125 : 0.0065)); }
    this.renderer.render(this.scene, this.camera);
    this.dirty = false;
  }

  pose(w) {
    const { k, e, raw, hold } = w, pv = this.pv, prevK = Math.max(k - 1, 0);
    const pa = new THREE.Vector3(), pb = new THREE.Vector3(), qa = new THREE.Quaternion(), qb = new THREE.Quaternion();
    const cur = pv.keyframes[k], centres = [];
    for (const o of this.mods) {
      const m = pv.missions[o.mi], A = m.states[prevK], B = m.states[k];
      pa.fromArray(A.pos[o.i]); pb.fromArray(B.pos[o.i]);
      qa.fromArray(A.quat[o.i]); qb.fromArray(B.quat[o.i]);
      if (B.path === "circle" && m.circle && k > 0) {             // one lap of the circle, from the hover point
        const c = m.circle, th = 2 * Math.PI * e;
        o.group.position.set(pa.x + c.r * (Math.cos(th) - 1), pa.y + c.r * Math.sin(th), pa.z);
      } else if (B.path === "path" && m.path && k > 0) {            // along the line, from its first to its last point
        const L = m.path.line, f = e * (L.length - 1), j = Math.min(Math.floor(f), L.length - 2), at = (d) => L[j][d] + (f - j) * (L[j + 1][d] - L[j][d]), end = L.at(-1);
        o.group.position.set(...["x", "y", "z"].map((x, d) => (1 - e) * (pa[x] - L[0][d]) + e * (pb[x] - end[d]) + at(d)));
      } else o.group.position.lerpVectors(pa, pb, e);
      o.group.quaternion.slerpQuaternions(qa, qb, e);
      const fail = this.selected ? Number(this.selected.has(o.i))
        : o.failing ? Math.max(0.5, B.failing ? e : A.failing && k > 0 ? 1 - e : 0) : 0;                    // those that will fail are marked all along
      const hovered = this.selected && this.hovered === o.i;
      const rot = (A.rotors && k > 0 ? 1 - e : 0) + (B.rotors ? e : 0) * (k > 0 ? 1 : 1);
      o.cage.material.color.copy(o.base).lerp(this.col.fail, fail);
      if (hovered) o.cage.material.color.lerp(this.col.path, fail ? 0.28 : 1);
      o.cage.material.opacity = this.selected && !hovered && !fail ? 0.52 : 1;
      o.rings.material.opacity = (0.18 + 0.72 * clamp(k === 0 ? (B.rotors ? 1 : 0) : rot, 0, 1))
        * (this.selected ? (fail ? 0.75 : 0.24) : (1 - 0.6 * fail));
      o.rings.material.color.copy(this.col.disc).lerp(this.col.fail, fail);
      const z = o.group.position.z;
      o.shadow.position.x = o.group.position.x; o.shadow.position.y = o.group.position.y;
      o.shadow.material.opacity = (this.col.light ? 0.1 : 0.14) * clamp(1 - z / 1.6, 0.12, 1);
      centres.push(o.group.position);
    }
    // welds: fade in as the snap closes them, flash green for a moment, then settle to a quiet line
    const A = pv.missions[0]?.states[prevK], B = pv.missions[0]?.states[k];
    let weld = B?.welded ? (A?.welded && k > 0 ? 1 : smooth(0.8, 1, raw)) : 0;
    const flash = B?.snap ? (hold >= 0 ? Math.exp(-hold * 2.2) : smooth(0.8, 1, raw)) : 0;
    const P = this.bonds.geometry.attributes.position;
    this.bondPairs.forEach(([mi, a, b], n) => {
      const pa2 = centres[this.index.get(`${mi}:${a}`)], pb2 = centres[this.index.get(`${mi}:${b}`)];
      P.setXYZ(2 * n, pa2.x, pa2.y, pa2.z); P.setXYZ(2 * n + 1, pb2.x, pb2.y, pb2.z);
    });
    P.needsUpdate = true;
    this.bonds.material.color.copy(this.col.bond).lerp(this.col.weld, flash);
    this.bonds.material.opacity = weld * (0.55 + 0.45 * flash);
    for (const p of this.paths) p.material.opacity = cur.id === (p.userData.way ? "path" : "circle") ? 0.9 : 0.35;
    const up = !["ground", "stage", "dock"].includes(cur.id); for (const p of [...this.paths.filter((x) => x.userData.way), ...this.points.flatMap((x) => [x, x.userData.foot])]) p.visible = up;       // on the ground it would stand in the way
    this.onTick?.(w);
  }
}
