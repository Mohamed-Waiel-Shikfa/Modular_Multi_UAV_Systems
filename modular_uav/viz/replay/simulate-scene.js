// Simulate page, the 3-D preview: the keyframes of POST /api/preview (viz/preview.py) played as a morph. Each
// keyframe is the planned state of every module (world position m, quaternion x y z w); between two keyframes the
// modules ease from one state to the next, then hold. Not a simulation: everything is assumed to succeed.
// World frame z up, metres. Colours are the CSS tokens of style.css (read again on a theme change).
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const REDUCED = matchMedia("(prefers-reduced-motion: reduce)").matches;
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
const ease = (x) => (x < 0.5 ? 4 * x * x * x : 1 - (-2 * x + 2) ** 3 / 2);           // in-out cubic
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const D = THREE.MathUtils.degToRad;
const MOVE = 0.85, LAP = 2.8, HOLD = 0.75, FIRST_HOLD = 0.9, LAST_HOLD = 1.4, REDUCED_HOLD = 1.5;   // s of page time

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
    this.controls.addEventListener("start", () => { this.userMoved = true; });
    this.scene = new THREE.Scene();
    this.ray = new THREE.Raycaster();
    this.pointer = new THREE.Vector2();
    this.world = new THREE.Group(); this.scene.add(this.world);
    this.playing = true; this.clock = 0; this.last = null; this.dirty = true; this.sig = null;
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
      fail: new THREE.Color(css("--stress-1")), weld: new THREE.Color(css("--run-b")), bond: new THREE.Color(css("--ink-3")),
      ink: new THREE.Color(css("--ink-2")), path: new THREE.Color(css("--focus")), shadow: new THREE.Color(css("--ink")),
      light: document.documentElement.dataset.theme === "light",
    };
    this.mats.minor.color.copy(this.col.grid); this.mats.major.color.copy(this.col.major);
    if (this.mods) for (const m of this.mods) m.shadow.material.color.copy(this.col.shadow);
    if (this.paths) for (const p of this.paths) p.material.color.copy(this.col.path);
    this.dirty = true;
  }

  resize() {
    const w = this.host.clientWidth, h = this.host.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  // ------------------------------------------------------------------ building
  set(pv) {
    // a new preview; keep the scene (and the play head) when only numbers that do not move anything changed
    const sig = JSON.stringify([pv.missions.map((m) => [m.types, m.kinds, m.states, m.pairs, m.circle]), pv.keyframes.map((k) => k.id)]);
    this.pv = pv;
    if (sig === this.sig) {
      for (const o of this.mods) o.failing = !!pv.missions[o.mi].mask?.[o.i];
      this.dirty = true;
      return false;
    }
    const structural = !this.pv0 || this.pv0.missions.length !== pv.missions.length || this.pv0.missions.some((m, i) => m.N !== pv.missions[i].N || m.cage !== pv.missions[i].cage);
    this.sig = sig; this.pv0 = pv;
    this.build(pv);
    this.timeline();
    if (!this.savedView && (structural || !this.userMoved)) this.frameCamera(!structural && !REDUCED);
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
    const reach = Math.max(0.1, ...pv.missions.flatMap((m) => Object.values(m.types).map((t) => t.radius)));
    box.expandByScalar(reach);                                      // the cages, not only their centres
    box.min.z = 0;
    this.bounds = box;
    this.floor(box);
    this.mods = []; this.paths = [];
    const rodGeo = new Map(), bodyGeo = new Map();
    pv.missions.forEach((m, mi) => {
      for (const [k, t] of Object.entries(m.types)) {
        const key = `${mi}:${k}`, g = new THREE.BufferGeometry();
        g.setAttribute("position", new THREE.Float32BufferAttribute(t.rods.flat(2), 3)); rodGeo.set(key, g);
        // body: four arms to the rotors (CF2X x layout, x Froude scale) and a ring per rotor
        const a = t.arm / Math.SQRT2, r = 0.0231 * t.scale, pts = [], ring = [];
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
        const color = new THREE.Color(...t.color);
        const cage = new THREE.LineSegments(rodGeo.get(key), new THREE.LineBasicMaterial({ color, transparent: true }));
        const body = bodyGeo.get(key);
        const arms = new THREE.LineSegments(body.arms, new THREE.LineBasicMaterial({ color: this.col.ink, transparent: true, opacity: 0.9 }));
        const rings = new THREE.LineSegments(body.rings, new THREE.LineBasicMaterial({ color: this.col.disc, transparent: true }));
        group.add(cage, arms, rings);
        const shadow = new THREE.Mesh(new THREE.CircleGeometry(Math.max(0.7 * body.radius, 0.02), 28),
          new THREE.MeshBasicMaterial({ color: this.col.shadow, transparent: true, opacity: 0.1, depthWrite: false }));
        shadow.position.z = 0.0008;
        this.world.add(group, shadow);
        this.mods.push({ mi, i, group, cage, rings, shadow, base: color, radius: Math.max(0.018, body.radius * 0.57), failing: !!(m.mask && m.mask[i]) });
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
    // welds: a line between the centres of every docked pair
    const pairs = pv.missions.flatMap((m, mi) => m.pairs.map(([a, b]) => [mi, a, b]));
    const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(new Float32Array(pairs.length * 6), 3));
    this.bondPairs = pairs;
    this.bonds = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: this.col.bond, transparent: true, opacity: 0 }));
    this.bonds.frustumCulled = false;
    this.world.add(this.bonds);
    this.index = new Map(this.mods.map((o, n) => [`${o.mi}:${o.i}`, n]));
  }

  enterPickView(index) {
    const points = this.pv.missions[0].states[index]?.pos;
    this.savedView = { position: this.camera.position.clone(), target: this.controls.target.clone(), moved: this.userMoved };
    if (!points) return;
    this.camAnim = null;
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
    const { position, target, moved } = this.savedView;
    this.camera.position.copy(position);
    this.controls.target.copy(target);
    this.controls.update();
    this.userMoved = moved;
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

  frameCamera(animate) {
    const b = this.bounds, c = b.getCenter(new THREE.Vector3()), s = b.getSize(new THREE.Vector3());
    const R = Math.max(0.6, 0.5 * Math.hypot(s.x, s.y, s.z));          // bounding sphere of every keyframe
    const fit = R / Math.sin(D(this.camera.fov / 2)) / Math.min(1, this.camera.aspect);
    const dist = clamp(1.12 * fit, 0.8, 70);
    const dir = new THREE.Vector3(Math.cos(D(24)) * Math.cos(D(-118)), Math.cos(D(24)) * Math.sin(D(-118)), Math.sin(D(24)));
    const target = new THREE.Vector3(c.x, c.y, c.z + 0.12 * R);          // room for the facts overlay on top
    const to = target.clone().add(dir.multiplyScalar(dist));
    if (animate && this.camera.position.lengthSq() > 0) this.camAnim = { p0: this.camera.position.clone(), t0: this.controls.target.clone(), p1: to, t1: target, start: performance.now() };
    else { this.camera.position.copy(to); this.controls.target.copy(target); this.controls.update(); }
    this.userMoved = false;
  }

  // ------------------------------------------------------------------ timeline
  timeline() {
    const ks = this.pv.keyframes, out = [];
    let t = 0;
    ks.forEach((k, n) => {
      const move = n === 0 || REDUCED ? 0 : k.id === "circle" ? LAP : MOVE;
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

  goto(k) { if (this.segs?.[k]) { this.clock = this.segs[k].t0 + (k === 0 ? 0 : this.segs[k].move); this.dirty = true; } }
  setPlaying(on) { this.playing = on; this.last = null; this.dirty = true; }

  // ------------------------------------------------------------------ per frame
  frame(now) {
    if (this.camAnim) {
      const f = clamp((now - this.camAnim.start) / 600, 0, 1), e = ease(f), a = this.camAnim;
      this.camera.position.lerpVectors(a.p0, a.p1, e); this.controls.target.lerpVectors(a.t0, a.t1, e);
      if (f >= 1) this.camAnim = null;
      this.dirty = true;
    }
    if (this.controls.enableDamping) this.controls.update();
    if (!this.pv || !this.segs) { if (this.dirty) { this.renderer.render(this.scene, this.camera); this.dirty = false; } return; }
    if (this.playing && document.visibilityState === "visible") {
      if (this.last != null) this.clock = (this.clock + Math.min((now - this.last) / 1000, 0.1)) % this.total;
      this.last = now; this.dirty = true;
    } else this.last = null;
    if (!this.dirty) return;
    this.pose(this.where(this.clock));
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
      } else o.group.position.lerpVectors(pa, pb, e);
      o.group.quaternion.slerpQuaternions(qa, qb, e);
      const fail = this.selected ? Number(this.selected.has(o.i))
        : o.failing ? (B.failing ? e : A.failing && k > 0 ? 1 - e : 0) : 0;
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
    for (const p of this.paths) p.material.opacity = cur.id === "circle" ? 0.85 : 0.3;
    this.onTick?.(w);
  }
}
