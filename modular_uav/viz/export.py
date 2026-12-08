"""Replay export (field `layers`, all by default): what task: replay shows, written while the run flies.

FlightLog.log() hands every control tick to Replay.record(); one frame is kept every freq / replay_rate
ticks. A run records the layers recorded_layers(cfg) (config/loader.py) names, minus those it cannot provide
(skipped with a note in the manifest). Files in output_folder:

  replay.bin   frames, back to back, little-endian float32, frame.floats values each. A frame is the blocks of
               manifest["frame"]["blocks"], in order ([name, offset, shape]). World frame (z up) unless stated:
    core      t           (1,)         s, sim time
              pose        (N, 7)       true pose: position m (body origin), quaternion x y z w (body -> world)
              target      (N, 3)       m, each module's current position setpoint
    estimate  est         (N, 7)       onboard estimate, same layout as pose              (realism: full only)
    rotors    thrust      (N, 4)       N along each rotor axis (ideal: KF rpm^2 of the command)
              omega       (N, 4)       krpm, actual rotor speed (realism: the actuator state; ideal: the command,
                                       clipped at MAX_RPM)
              cmd         (N, 4)       krpm, commanded rotor speed
              rotor_force (N, 4, 3)    N, each rotor's whole force on the body: thrust along the axis + H-force,
                                       drag and the other in-plane rotor loads (ideal: thrust along the axis)
    forces    aero        (N, 3)       N, the air's force on each module beyond its isolated rotors' thrust
                                       (viz/smoke.air_state; ideal: the simulator's downwash, straight down)
              total       (N, 3)       N, total non-gravity force applied to the module (realism: the realism
                                       wrench, bushing included; ideal: sum of rotor_force + aero)
              bushing     (N, 3)       N, compliant-weld connector force on the module (structure: compliant
                                       with welds only; omitted otherwise)
    smoke     smoke       (S, 5)       tracers x, y, z (m), air speed (m/s), age (s); NaN rows are empty slots.
                                       A row is one tracer until its age drops (a new tracer took the slot).
    flow      flow_xz     (NZ, NX, 2)  m/s, air velocity (u_x, u_z) on the vertical plane through the assembly
                                       centroid that contains world x and z; [iz, ix] at cell centres,
                                       x = origin_x + (ix + 0.5) / NX * width - width / 2, z = z0 + (iz + 0.5) /
                                       NZ * (z1 - z0)
              flow_origin (3,)         m, plane centre this frame: centroid x, y and (z0 + z1) / 2
              flow_ground (NG, NG)     m/s, air speed |u| on the plane z = ground_z_m, [iy, ix] at cell centres
                                       of a width x width square centred on the centroid's x, y
    welds     weld        (W,)         mm, how far each welded pair sits from its slot offset; NaN before its snap
    sensors   gyro        (N, 3)       rad/s, body frame: the IMU output the estimator received   (realism only)
              acc         (N, 3)       m/s^2, body frame specific force, same                     (realism only)
    power     vbat        (N,)         V, battery terminal voltage                                (realism only)
              current     (N,)         A, battery current                                         (realism only)
  Realism values come from sim.realism.viz, the last physics substep before the frame (NaN for sensors and
  power, zeros for rotors and forces, before the first substep).
  replay.json  manifest: format, scenario, key fields, N, duration_s (sim time), wall_s (compute time from process
               start, or from the previous replay's end under sim: both), modules (cage rods, rotors, max_rpm, prop radius, scale, weight,
               colour, mission), welds, missions, layers ({name: label, blocks, units, note}, recorded ones only),
               layers_skipped ({name: why}), frame layout, smoke and flow settings, phase segments and events
               (SNAP, FAILURE, NO SNAP, weld BREAK) and metric series at the frame rate (below).

Flow extents are fixed at the first frame: width = clip(4 r + 0.6, 1, 4) m (r: largest module distance from
the centroid + arm), z0 = 0, z1 = max(centroid z, highest planned target z) + 0.3 m. One velocity_at call per
slice per frame, from the same air model as the smoke (viz/smoke.flow: Aero.velocity_at, side-effect free, or the
stand-alone JetField).

Series (one value per frame): t (s); per mission (or all modules) the true CoM height z_m and its target,
the tracking error track_cm |CoM - target| and the estimation error est_cm max |estimate - truth| (realism:
full); over all modules the commanded rotor speed rpm_{mean,min,max} (krpm), the aero force
aero_{max,mean}_pct (% of each module's weight), and with those layers vbat_min (V, lowest module) and gyro_rms
(rad/s, root mean square of |gyro| over modules).
layers: none writes nothing: FlightLog never builds a Replay. Recording only reads the simulation (its own
smoke RNG stream), so a run's physics is bit-identical with any layers.
"""
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import modular_uav

from modular_uav.viz.smoke import Smoke, air_state, choose_flow, flow, speed_scale

FORMAT = "modular_uav.replay/2"
KEY_GROUPS = ("run", "physics", "realism", "plume", "logging")
LABELS = dict(core="Time, true pose, setpoints", estimate="Onboard estimate", rotors="Rotors",
              forces="Forces on each module", smoke="Wake smoke", flow="Air-flow slices", welds="Weld strain",
              sensors="IMU output", power="Battery")
FLOW_NX, FLOW_NZ, FLOW_NG = 64, 48, 64       # flow grid cells: plane x, plane z, ground side
FLOW_GROUND_Z = 0.02                         # m, height of the ground slice
FLOW_EVERY = 1                               # frames per flow evaluation (repeated in between)
RPM_PER_RAD_S = 60 / (2 * np.pi)


def _r(x, nd=5):
    """JSON-friendly float (None for NaN / inf)."""
    x = float(x)
    return round(x, nd) if np.isfinite(x) else None


class Replay:
    def __init__(self, cfg, n, freq, missions=(), layers=None):
        """layers: the requested layer names (default: recorded_layers(cfg))."""
        if layers is None:
            from modular_uav.config.loader import recorded_layers
            layers = recorded_layers(cfg)
        self.cfg, self.n, self.freq = cfg, n, freq
        self.want = [x for x in layers]
        self.every = max(1, int(round(freq / cfg.replay_rate)))
        self.dir = Path(cfg.output_folder)
        self.missions = list(missions)
        self.file, self.frames, self.t = None, 0, 0.0
        self.smoke, self.smoke_mode, self.note = None, "none", ""
        self.phases, self.events, self.current, self.no_snap, self.breaks = [], [], {}, set(), 0
        self.series = {}

    # ------------------------------------------------------------------ recording
    def record(self, k, sim, rpm, targets):
        """Every control tick: phase changes; every `every` ticks: one frame. rpm (N, 4) RPM commanded this tick,
        targets (N, 3) m."""
        t = k / self.freq
        self.t = t
        self._phases(t, sim)
        if k % self.every:
            return
        targets = np.asarray(targets, float).reshape(self.n, 3)
        if self.file is None:
            self._start(sim, targets)
        n, want = self.n, self.want
        rpm = np.asarray(rpm, float).reshape(n, -1)
        air = air_state(sim, rpm)
        P, _, R, _ = sim.true_states()
        viz = (self.realism.viz or {}) if self.realism is not None else {}

        def get(key, shape, fill=0.0):
            return np.asarray(viz[key], float) if key in viz else np.full(shape, fill)

        v = dict(t=[t], pose=np.hstack([P, Rotation.from_matrix(R).as_quat()]), target=targets)
        Pe = None
        if self.cfg.sensing == "onboard":
            E = [sim.realism.estimate(i) for i in range(n)]
            Pe = np.array([e[0] for e in E])
            if "estimate" in want:
                v["est"] = np.hstack([Pe, Rotation.from_matrix(np.array([e[2] for e in E])).as_quat()])
        if self.realism is not None:
            rotor_force = get("rotor_total", (n, 4, 3))
            total = get("wrench", (n, 6))[:, :3]
            if sim.advanced is not None:
                total = total + sim.advanced.wrench[:, :3]
            omega, cmd = get("omega", (n, 4)) * RPM_PER_RAD_S / 1000, get("cmd_rpm", (n, 4)) / 1000
        else:
            rotor_force = air["thrust"][..., None] * air["axes"]
            total = rotor_force.sum(axis=1) + air["aero"]
            cmd = rpm / 1000
            omega = np.minimum(rpm, np.array([sim.drone(i).MAX_RPM for i in range(n)])[:, None]) / 1000
        if "rotors" in want:
            v.update(thrust=air["thrust"], omega=omega, cmd=cmd, rotor_force=rotor_force)
        if "forces" in want:
            v.update(aero=air["aero"], total=total)
            if self.bushing:
                v["bushing"] = get("bushing", (n, 6))[:, :3]
        field = None
        if "smoke" in want:
            if self.smoke_mode == "pending" and air["thrust"].sum() > 0:
                self._choose_smoke(air)
            if self.smoke_mode == self.flow_mode and "flow" in want:
                field = flow(self.flow_mode, air)
            v["smoke"] = self._smoke_frame(t, air, field)
        if "flow" in want:
            if self.frames % FLOW_EVERY == 0 or self._flow_last is None:
                self._flow_last = self._flow_frame(t, P, field or flow(self.flow_mode, air))
            v.update(self._flow_last)
        if "welds" in want:
            v["weld"] = self._weld_strain(P, R)
        if "sensors" in want:
            v.update(gyro=get("gyro", (n, 3), np.nan), acc=get("acc", (n, 3), np.nan))
        if "power" in want:
            v.update(vbat=get("v_bat", n, np.nan), current=get("current", n, np.nan))
        frame = np.concatenate([np.asarray(v[name], float).ravel() for name, _ in self.blocks]).astype("<f4")
        assert frame.size == self.frame_floats
        self.file.write(frame.tobytes())
        self.frames += 1
        self._series(t, P, Pe, rpm, targets, air, v)

    def _start(self, sim, targets):
        self.dir.mkdir(parents=True, exist_ok=True)
        cfg = self.cfg
        self.realism = getattr(sim, "realism", None)
        ds = [sim.drone(i) for i in range(self.n)]
        mission_of = np.zeros(self.n, int)
        for n, m in enumerate(self.missions):
            mission_of[m.first:m.first + m.N] = n
        self.mass = np.array([d.M for d in ds])
        self.welds = list(getattr(sim, "welds", []))
        self.weld_mission = np.zeros(len(self.welds), int)
        for n, m in enumerate(self.missions):
            self.weld_mission[list(m.weld_ids)] = n
        self.modules = []
        for i, d in enumerate(ds):
            t = sim.mtypes[sim.kinds[i]]
            rotors = np.column_stack([d.ROTORS, np.zeros(len(d.ROTORS))])
            self.modules.append(dict(
                kind=str(t.name), scale=float(t.scale), mass_kg=float(d.M), weight_n=float(d.M * d.G),
                hover_thrust_n=float(d.M * d.G / len(rotors)), rotors=np.round(rotors, 6).tolist(),
                max_rpm=float(d.MAX_RPM), prop_radius=float(d.PROP_RADIUS), arm=float(d.L), rod_radius=float(t.rod_radius),
                rods=np.round(np.asarray(t.rods, float).reshape(-1, 2, 3), 6).tolist(),
                color=[float(c) for c in t.color], mission=int(mission_of[i])))
        self.groups = ([dict(name=m.name or "assembly", ids=list(range(m.first, m.first + m.N))) for m in self.missions]
                       or [dict(name="module" if self.n == 1 else "all modules", ids=list(range(self.n)))])
        self.smoke_n = int(cfg.smoke_max)
        self.speed_max = speed_scale(dict(weight=self.mass * ds[0].G, thrust=np.zeros((self.n, len(ds[0].ROTORS))),
                                          prop_radius=np.array([d.PROP_RADIUS for d in ds])))

        # Which requested layers this run can provide.
        self.skipped, self.notes = {}, {}
        air = cfg.aero in ("analytic", "navier_stokes") or cfg.wind != "off" or cfg.smoke_flow == "jet"
        no_air = "no sampled air field (smoke_flow: jet records the stand-alone jet)"
        for name, ok, why in (("estimate", cfg.sensing == "onboard", "sensing: truth uses the engine state"),
                              ("sensors", cfg.sensing == "onboard", "sensing: truth uses no IMU"),
                              ("power", cfg.actuators == "crazyflie", "actuators: ideal uses no battery model"),
                              ("smoke", air, no_air), ("flow", air, no_air),
                              ("welds", bool(self.welds), "no welds in this run")):
            if name in self.want and not ok:
                self.skipped[name] = why
                self.want.remove(name)
                print(f"replay: layer {name} skipped: {why}")
        self.bushing = cfg.structure == "compliant" and bool(self.welds)
        if "forces" in self.want and not self.bushing:
            self.notes["forces"] = f"no bushing block: structure: {cfg.structure}" if self.welds else "no welds in this run"
        if "smoke" in self.want:
            self.smoke_mode = "pending"
        self.flow_mode = "jet" if cfg.smoke_flow == "jet" else "aero"
        self._flow_last = None
        if "flow" in self.want:
            self._flow_extents(sim, targets)
        self.blocks = [(name, shape) for layer in self.want for name, shape, _ in self._layout().get(layer, [])]
        self.frame_floats = sum(int(np.prod(s)) for _, s in self.blocks)
        self.file = open(self.dir / "replay.bin", "wb")
        self.series = dict(t=[], rpm_mean=[], rpm_min=[], rpm_max=[], aero_max_pct=[], aero_mean_pct=[],
                           groups=[dict(name=g["name"], z_m=[], z_target_m=[], track_cm=[], est_cm=[])
                                   for g in self.groups])
        if "power" in self.want:
            self.series["vbat_min"] = []
        if "sensors" in self.want:
            self.series["gyro_rms"] = []

    def _layout(self):
        """{layer: [(block, shape, unit)]} of the layers this run records."""
        n, w = self.n, [FLOW_NZ, FLOW_NX, 2]
        return dict(
            core=[("t", [1], "s"), ("pose", [n, 7], "m world, quaternion x y z w body->world"),
                  ("target", [n, 3], "m world")],
            estimate=[("est", [n, 7], "m world, quaternion x y z w body->world")],
            rotors=[("thrust", [n, 4], "N along the rotor axis"), ("omega", [n, 4], "krpm"), ("cmd", [n, 4], "krpm"),
                    ("rotor_force", [n, 4, 3], "N world")],
            forces=[("aero", [n, 3], "N world"), ("total", [n, 3], "N world")]
                   + ([("bushing", [n, 3], "N world")] if self.bushing else []),
            smoke=[("smoke", [self.smoke_n, 5], "x y z m world, speed m/s, age s")],
            flow=[("flow_xz", w, "m/s world (u_x, u_z)"), ("flow_origin", [3], "m world"),
                  ("flow_ground", [FLOW_NG, FLOW_NG], "m/s speed")],
            welds=[("weld", [len(self.welds)], "mm")],
            sensors=[("gyro", [n, 3], "rad/s body"), ("acc", [n, 3], "m/s^2 body")],
            power=[("vbat", [n], "V"), ("current", [n], "A")])

    def _flow_extents(self, sim, targets):
        """Fix the flow slices for the run, from the first frame (see the module docstring)."""
        P = sim.true_states()[0]
        c = P.mean(axis=0)
        arm = max(sim.drone(i).L for i in range(self.n))
        r = float(np.linalg.norm(P - c, axis=1).max()) + arm
        width = float(np.clip(4 * r + 0.6, 1.0, 4.0))
        top = [float(targets[:, 2].max())]
        for m in self.missions:                              # the heights the missions will fly to
            top += [float(getattr(m, "cz0", m.cfg.meet_z)), float(m.cfg.meet_z)]
            if getattr(m, "mask", None) is not None:
                top.append(float(m.cfg.fail_z))
        z1 = max(float(c[2]), *top) + 0.3
        self.flow = dict(nx=FLOW_NX, nz=FLOW_NZ, ng=FLOW_NG, width_m=_r(width, 4), z0_m=0.0, z1_m=_r(z1, 4),
                         ground_z_m=FLOW_GROUND_Z, speed_max=self.speed_max, mode=self.flow_mode, every=FLOW_EVERY)
        cells = lambda k, a, b: a + (np.arange(k) + 0.5) / k * (b - a)
        x = cells(FLOW_NX, -width / 2, width / 2)
        z = cells(FLOW_NZ, 0.0, z1)
        X, Z = np.meshgrid(x, z)                                             # (NZ, NX)
        self._xz = np.column_stack([X.ravel(), np.zeros(X.size), Z.ravel()])  # offsets from (cx, cy, 0)
        g = cells(FLOW_NG, -width / 2, width / 2)
        GX, GY = np.meshgrid(g, g)                                           # (NG, NG), [iy, ix]
        self._ground = np.column_stack([GX.ravel(), GY.ravel(), np.full(GX.size, FLOW_GROUND_Z)])
        self._flow_mid = z1 / 2

    def _flow_frame(self, t, P, field):
        c = P.mean(axis=0)
        shift = np.array([c[0], c[1], 0.0])
        u = np.asarray(field(self._xz + shift, t), float)
        g = np.asarray(field(self._ground + shift, t), float)
        return dict(flow_xz=u[:, [0, 2]].reshape(FLOW_NZ, FLOW_NX, 2),
                    flow_origin=[c[0], c[1], self._flow_mid],
                    flow_ground=np.linalg.norm(g, axis=1).reshape(FLOW_NG, FLOW_NG))

    def _choose_smoke(self, air):
        self.smoke_mode, self.note = choose_flow(self.cfg.smoke_flow, air, self.t)
        if self.smoke_mode == "none":
            print(f"replay: no smoke: {self.note}")
        else:
            self.smoke = Smoke(self.cfg, self.smoke_n, prop_radius=air["prop_radius"])

    def _smoke_frame(self, t, air, field=None):
        out = np.full((self.smoke_n, 5), np.nan)
        if self.smoke is None:
            return out
        s = self.smoke
        s.step(t, air["rotor_pos"], air["axes"], air["thrust"], field or flow(self.smoke_mode, air),
               self.every / self.freq)
        on = s.alive
        out[on, :3], out[on, 3], out[on, 4] = s.pos[on], s.speed[on], s.age[on]
        return out

    def _weld_strain(self, P, R):
        """mm per weld: |R_i^T (p_j - p_i) - offset|, NaN before the pair's mission snapped."""
        out = np.full(len(self.welds), np.nan)
        for w, (i, j, o, _) in enumerate(self.welds):
            m = self.missions[self.weld_mission[w]] if self.missions else None
            if m is not None and "snap" in m.log:
                out[w] = 1000 * np.linalg.norm(R[i].T @ (P[j] - P[i]) - np.asarray(o, float))
        return out

    def _series(self, t, P, Pe, rpm, targets, air, v):
        s = self.series
        s["t"].append(_r(t, 4))
        on = rpm.ravel()
        s["rpm_mean"].append(_r(on.mean() / 1000, 4))
        s["rpm_min"].append(_r(on.min() / 1000, 4))
        s["rpm_max"].append(_r(on.max() / 1000, 4))
        pct = 100 * np.linalg.norm(air["aero"], axis=1) / air["weight"]
        s["aero_max_pct"].append(_r(pct.max(), 4))
        s["aero_mean_pct"].append(_r(pct.mean(), 4))
        if "vbat_min" in s:
            s["vbat_min"].append(_r(np.min(v["vbat"]), 4))
        if "gyro_rms" in s:
            s["gyro_rms"].append(_r(np.sqrt(np.mean(np.sum(np.square(v["gyro"]), axis=1))), 5))
        for g, gs in zip(self.groups, s["groups"]):
            ids = g["ids"]
            w = self.mass[ids] / self.mass[ids].sum()
            com, tgt = w @ P[ids], w @ targets[ids]
            gs["z_m"].append(_r(com[2]))
            gs["z_target_m"].append(_r(tgt[2]))
            gs["track_cm"].append(_r(100 * np.linalg.norm(com - tgt), 4))
            gs["est_cm"].append(_r(100 * np.linalg.norm(Pe[ids] - P[ids], axis=1).max(), 4) if Pe is not None else None)

    def _phases(self, t, sim):
        """Phase segments per mission and the events at their edges, at the control rate."""
        for n, m in enumerate(self.missions):
            ph = getattr(m, "phase", None)
            if ph is None:
                continue
            seg = self.current.get(n)
            if seg is None or seg["phase"] != ph:
                if seg is not None:
                    seg["t1"] = _r(t, 4)
                    self.phases.append(seg)
                    label = {("APPROACH", "HOVER"): "SNAP"}.get((seg["phase"], ph), ph if ph == "FAILURE" else None)
                    if label:
                        self.events.append(dict(t=_r(t, 4), label=label, mission=n))
                self.current[n] = dict(mission=n, phase=ph, t0=_r(t, 4), t1=None)
            if m.done and ph == "APPROACH" and n not in self.no_snap:
                self.no_snap.add(n)
                self.events.append(dict(t=_r(t, 4), label="NO SNAP", mission=n))
        broken = getattr(getattr(getattr(sim, "realism", None), "bushing", None), "broken", [])
        for i, j, tb in broken[self.breaks:]:
            self.events.append(dict(t=_r(tb, 4), label=f"BREAK {i}-{j}", mission=None))
        self.breaks = len(broken)

    # ------------------------------------------------------------------ manifest
    def finish(self):
        if self.file is None:
            return
        self.file.close()
        wall = time.perf_counter() - modular_uav.CLOCK[0]                # this run's compute, set-up included
        modular_uav.CLOCK[0] = time.perf_counter()                         # sim: both: the next run starts now
        for seg in self.current.values():
            seg["t1"] = _r(self.t, 4)
            self.phases.append(seg)
        from modular_uav.config.fields import FIELDS
        cfg = self.cfg
        fields = {f.name: getattr(cfg, f.name) for f in FIELDS if f.group in KEY_GROUPS}
        fields = {k: v for k, v in fields.items() if isinstance(v, (str, int, float, bool, type(None), list))}
        offset, blocks = 0, []
        for name, shape in self.blocks:
            blocks.append([name, offset, shape])
            offset += int(np.prod(shape))
        if self.note:
            self.notes["smoke"] = self.note
        if FLOW_EVERY > 1 and "flow" in self.want:
            self.notes["flow"] = f"computed every {FLOW_EVERY} frames and repeated in between (wall-time budget)"
        layout = self._layout()
        layers = {name: dict(label=LABELS[name], blocks=[b for b, _, _ in layout[name]],
                             units={b: u for b, _, u in layout[name]}, note=self.notes.get(name, ""))
                  for name in self.want}
        manifest = dict(
            format=FORMAT, scenario=cfg.scenario, title=_title(cfg), sim=cfg.sim, realism=cfg.realism,
            fields=fields, n=self.n, rate_hz=self.freq / self.every, frames=self.frames,
            duration_s=_r(self.t, 4), wall_s=_r(wall, 3), modules=self.modules,
            welds=[dict(i=int(i), j=int(j), offset=np.round(np.asarray(o, float), 6).tolist(),
                        quat=np.round(np.asarray(q, float), 6).tolist()) for i, j, o, q in self.welds],
            missions=[dict(name=g["name"], ids=g["ids"]) for g in self.groups],
            layers=layers, layers_skipped=self.skipped,
            frame=dict(dtype="<f4", floats=offset, blocks=blocks),
            smoke=dict(on=self.smoke is not None, flow=self.smoke_mode, life_s=cfg.smoke_life, note=self.note,
                       speed_max=self.speed_max),
            arrows=dict(thrust_m_at_hover=cfg.arrow_length, aero_m_per_10pct_weight=cfg.aero_arrow_length),
            phases=sorted(self.phases, key=lambda s: (s["t0"], s["mission"])), events=self.events,
            series=self.series)
        if "flow" in self.want:
            manifest["flow"] = self.flow
        (self.dir / "replay.json").write_text(json.dumps(manifest, separators=(",", ":")) + "\n")
        try:
            write_scenario(cfg, self.dir)
        except Exception as e:                           # noqa: BLE001 (the replay is saved; the scenario copy is a convenience)
            print(f"scenario.yaml not written: {e}")
        mb = (self.dir / "replay.bin").stat().st_size / 1e6
        skipped = f"; skipped {', '.join(self.skipped)}" if self.skipped else ""
        print(f"replay saved in {self.dir}/: layers {', '.join(self.want)}{skipped} ({self.frames} frames at "
              f"{manifest['rate_hz']:g} Hz, {mb:.1f} MB); view it: python simulate.py --task replay --replay_dir {self.dir}")


NOT_SCENARIO = {"output_folder", "summary_json", "gui", "simulate_dir"}      # where and how a run went, not what it is


def write_scenario(cfg, folder):
    """scenario.yaml next to the recording: every non-default field the run resolved to, so "Open in Simulate" is
    exact. A Simulate-page run already has its own (the text the user submitted); that one is kept. Any other copy is
    rewritten, so a reused output folder never keeps the scenario of an earlier run."""
    path = Path(folder) / "scenario.yaml"
    if cfg.scenario and Path(cfg.scenario).resolve() == path.resolve():
        return                                         # the Simulate page's own text: keep it as submitted
    from modular_uav.config import scenario_text
    from modular_uav.config.fields import FIELDS
    # only what the scenario file and the command line set: automatic settings (null, auto) were filled by
    # config.loader.resolve and must stay automatic, so they re-tune when a model changes in the form
    given = getattr(cfg, "_source", {})
    values = {f.name: getattr(cfg, f.name) if given.get(f.name, "default") != "default" else f.default for f in FIELDS
              if f.name not in NOT_SCENARIO and not f.name.startswith("replay_")}
    src = f" from {cfg.scenario}" if cfg.scenario else ""
    head = f"Recorded from run {Path(folder).resolve().name}{src}.\nThe fields its scenario file and command line set."
    path.write_text(scenario_text.write(values, head)["yaml"])


def _title(cfg):
    """scenarios/box/3x3.yaml -> box/3x3; a Simulate-page run (<simulate_dir>/<run>/scenario.yaml) -> <run>."""
    if not cfg.scenario:
        return f"task {cfg.task}"
    path = Path(str(cfg.scenario))
    if path.name == "scenario.yaml":
        return path.parent.name
    return str(path.with_suffix("")).split("scenarios/", 1)[-1]


def read(folder):
    """(manifest, {block name: array (frames, *shape)}) of a replay folder. The inverse of Replay (tests, tools)."""
    folder = Path(folder)
    man = json.loads((folder / "replay.json").read_text())
    raw = np.fromfile(folder / "replay.bin", dtype=man["frame"]["dtype"]).reshape(-1, man["frame"]["floats"])
    return man, {name: raw[:, o:o + int(np.prod(shape))].reshape(len(raw), *shape)
                 for name, o, shape in man["frame"]["blocks"]}
