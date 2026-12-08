"""Wake smoke: tracer particles released at every rotor disk and carried by the air.

Visual only (never feeds back into the physics). Used by the live overlay (viz/overlay.py) and the
replay export (viz/export.py). World frame z up; m, s, N.

Emission: tracers appear at random points of each rotor disk (a disk of prop radius, centred on the
rotor, normal to its axis, 2 mm downstream), at a rate proportional to that rotor's thrust:
smoke_rate particles per newton-second, lowered for every rotor alike when the n_max budget would
not hold smoke_life seconds of smoke. Birth times are spread over the step, so there is no banding.

Transport: each tracer moves with the air, x' = u(x, t), integrated with RK2 (midpoint) at the
caller's rate (the viz rate, 20 to 60 Hz, not every physics substep). u comes from
  smoke_flow: aero  the realism layer's Aero.velocity_at (the air the physics uses: jets + wind);
  smoke_flow: jet   JetField below, a stand-alone jet built from the rotor thrusts (also the test jet).
A tracer dies at smoke_life s, below the floor (z < 0) or when its slot is reused; slots are a ring,
so the oldest tracers are recycled first. Alpha fades with age (the drawing side does it).

JetField: Kiran, Ayanian and Breuer 2025 (arXiv 2507.09463) measured the Crazyflie's jet centreline
speed u_c = U_i 9.508 / (z / l + 6.0585), U_i = sqrt(T / (2 rho A n)) the hover induced velocity
(T: drone thrust, n rotors of area A), l = 32.5 mm, z below the rotor plane. Here every rotor gets
that law with its own thrust (U_i = sqrt(T_r / (2 rho A))), a Gaussian radial profile of half-width
r_half = R_p + S z (S = 0.094, round-jet spreading rate, Pope 2000, Turbulent Flows, ch. 5) and
conical streamlines from the virtual origin R_p / S above the disk. A module's four rotor jets merge
as a speed-weighted mean, so far downstream the module's jet is Kiran's whole-drone law; jets of
different modules add by momentum flux (|u|^2 sums). l scales with the module's Froude scale k.
Level: L1 visual model, no ground or wall interaction.
"""
import numpy as np

from modular_uav.utils.rng import Rng

RHO = 1.225                 # kg/m^3, ISA sea-level air density
L_JET = 0.0325              # m, Kiran 2025 jet length scale of a Crazyflie 2.1 (x Froude scale k)
KIRAN_A, KIRAN_B = 9.508, 6.0585     # u_c / U_i = A / (z / l + B), Kiran 2025
SPREAD = 0.094              # d r_half / dz of a round jet (Pope 2000)
EMIT_DZ = 0.002             # m, tracers start this far downstream of the disk


class JetField:
    """Air velocity from the rotor jets of N modules: JetField(...)(points, t) -> (P, 3) world m/s."""

    def __init__(self, rotor_pos, axes, thrust, prop_radius, scale=None):
        """rotor_pos (N, 4, 3) world m; axes (N, 4, 3) unit rotor axes (thrust direction; the jet
        blows the other way); thrust (N, 4) N; prop_radius (N,) m; scale (N,) Froude k (None = 1)."""
        self.p = np.asarray(rotor_pos, float)
        a = np.asarray(axes, float)
        self.a = a / np.linalg.norm(a, axis=-1, keepdims=True)
        n, r = self.p.shape[:2]
        self.R = np.broadcast_to(np.asarray(prop_radius, float).reshape(-1, 1), (n, r))
        k = np.ones(n) if scale is None else np.asarray(scale, float)
        self.l = np.broadcast_to((L_JET * k).reshape(-1, 1), (n, r))
        T = np.maximum(np.asarray(thrust, float), 0.0)
        self.U = np.sqrt(T / (2 * RHO * np.pi * self.R ** 2))            # (N, 4) m/s, induced velocity

    def __call__(self, points, t=0.0):
        x = np.asarray(points, float).reshape(-1, 3)
        if len(x) == 0 or not self.U.any():
            return np.zeros_like(x)
        d = x[:, None, None, :] - self.p[None]                           # (P, N, 4, 3) rotor -> point
        z = -np.einsum("pnrk,nrk->pnr", d, self.a)                       # m downstream of the disk
        down = z > 0
        zs = np.where(down, z, 0.0)
        r2 = np.maximum(np.einsum("pnrk,pnrk->pnr", d, d) - z ** 2, 0.0)
        half = self.R + SPREAD * zs
        s = self.U * KIRAN_A / (zs / self.l + KIRAN_B) * np.exp(-np.log(2) * r2 / half ** 2)
        s = np.where(down, s, 0.0)                                       # (P, N, 4) m/s
        origin = self.p + self.a * (self.R / SPREAD)[..., None]          # virtual origin, upstream
        e = x[:, None, None, :] - origin[None]
        e /= np.maximum(np.linalg.norm(e, axis=-1, keepdims=True), 1e-12)   # conical streamline direction
        wsum = s.sum(axis=2)                                             # (P, N)
        um = np.einsum("pnr,pnrk->pnk", s ** 2, e) / np.maximum(wsum, 1e-12)[..., None]   # per module
        mag2 = np.einsum("pnk,pnk->pn", um, um)
        tot = np.sqrt(mag2.sum(axis=1))                                   # (P,) momentum-flux sum
        return np.einsum("pn,pnk->pk", np.sqrt(mag2), um) / np.maximum(tot, 1e-12)[:, None]


def disk_points(centre, axis, radius, u):
    """Points on disks: centre (K, 3), axis (K, 3) unit, radius (K,), u (K, 2) uniform in [0, 1)."""
    ref = np.where(np.abs(axis[:, 2:3]) < 0.9, [[0.0, 0.0, 1.0]], [[1.0, 0.0, 0.0]])
    e1 = np.cross(axis, ref)
    e1 /= np.linalg.norm(e1, axis=1, keepdims=True)
    e2 = np.cross(axis, e1)
    rr, th = radius * np.sqrt(u[:, 0]), 2 * np.pi * u[:, 1]
    return centre + (rr * np.cos(th))[:, None] * e1 + (rr * np.sin(th))[:, None] * e2 - EMIT_DZ * axis


class Smoke:
    """Ring of n_max tracers. step() emits, advects and ages them; slots keep their particle until reused,
    so a slot index is a stable particle id between frames (until its age drops)."""

    def __init__(self, cfg, n_max, prop_radius=None, seed=None):
        """cfg: smoke_rate (1/(N s)), smoke_life (s), seed; prop_radius (N,) m (None: 23.1 mm, CF2X)."""
        self.rate, self.life = float(cfg.smoke_rate), float(cfg.smoke_life)
        self.n_max = int(n_max)
        self.R = prop_radius
        self.rng = Rng(getattr(cfg, "seed", None) if seed is None else seed).stream("viz_smoke")
        self.pos = np.full((self.n_max, 3), np.nan)
        self.age = np.full(self.n_max, np.inf)
        self.speed = np.zeros(self.n_max)
        self.next = 0                                   # next slot to fill
        self.carry = None                               # (N, 4) fractional particles owed per rotor

    @property
    def alive(self):
        return self.age < self.life

    def step(self, sim_t, rotor_pos, rotor_axes, thrust, velocity_at, dt):
        """Advect the live tracers from sim_t over dt (s), then emit this step's new ones. rotor_pos (N, 4, 3) m, rotor_axes (N, 4, 3) unit, thrust (N, 4) N,
        velocity_at(points (P, 3), t) -> (P, 3) m/s.  -> particles (P, 3) m, speed (P,) m/s, age (P,) s
        of the live tracers."""
        rotor_pos, rotor_axes = np.asarray(rotor_pos, float), np.asarray(rotor_axes, float)
        T = np.maximum(np.nan_to_num(np.asarray(thrust, float)), 0.0)
        live = self.alive
        if live.any():
            x = self.pos[live]
            k1 = velocity_at(x, sim_t)
            k2 = velocity_at(x + 0.5 * dt * k1, sim_t + 0.5 * dt)
            self.pos[live] = x + dt * k2
            self.age[live] += dt
        self._emit(sim_t, rotor_pos, rotor_axes, T, velocity_at, dt)
        self.age[~(self.pos[:, 2] >= 0)] = np.inf      # below the floor, or NaN: gone
        live = self.alive
        if live.any():
            self.speed[live] = np.linalg.norm(velocity_at(self.pos[live], sim_t + dt), axis=1)
        return self.pos[live].copy(), self.speed[live].copy(), self.age[live].copy()

    def _emit(self, t, rotor_pos, axes, T, velocity_at, dt):
        n, r = T.shape
        if self.carry is None or self.carry.shape != T.shape:
            self.carry = np.zeros_like(T)
        total = T.sum()
        if total <= 0:
            return
        rate = min(self.rate, self.n_max / (self.life * total))        # 1/(N s), within the budget
        self.carry += rate * T * dt
        count = np.floor(self.carry).astype(int)
        self.carry -= count
        k = int(count.sum())
        if k == 0:
            return
        k_keep = min(k, self.n_max)
        which = np.repeat(np.arange(n * r), count.ravel())[-k_keep:]
        R = (np.full(n, 0.0231) if self.R is None else np.asarray(self.R, float))[which // r]
        c, a = rotor_pos.reshape(-1, 3)[which], axes.reshape(-1, 3)[which]
        x = disk_points(c, a / np.linalg.norm(a, axis=1, keepdims=True), R, self.rng.random((k_keep, 2)))
        tau = self.rng.random(k_keep) * dt                              # born uniformly within the step
        x = x + tau[:, None] * velocity_at(x, t)
        slots = (self.next + np.arange(k_keep)) % self.n_max
        self.next = (self.next + k_keep) % self.n_max
        self.pos[slots], self.age[slots] = x, tau


def air_state(sim, rpm):
    """What the overlay and the replay draw, from any backend and either realism mode.

    -> dict: rotor_pos (N, 4, 3) world m; axes (N, 4, 3) unit; thrust (N, 4) N; aero (N, 3) world N, the
    air's force on each module beyond its isolated rotors' thrust (realism: full; ideal: the simulator's
    downwash, straight down); velocity_at (callable, or None: no air model); prop_radius (N,); scale (N,);
    weight (N,) N.
    realism: full reads sim.realism.viz (the last physics substep; zeros before the first one). The aero
    force there is aero_force (body and cage), plus, when the layer exposes them, each rotor's thrust
    change against kf omega^2 (omega, kf) and the rotor loads (rotor_force).
    realism: ideal: rotor thrust = KF rpm^2 of the command, rotor positions from the true pose."""
    n = len(sim.kinds)
    ds = [sim.drone(i) for i in range(n)]
    out = dict(prop_radius=np.array([d.PROP_RADIUS for d in ds], float),
               scale=np.array([sim.mtypes[k].scale for k in sim.kinds], float),
               weight=np.array([d.M * d.G for d in ds], float))
    realism = getattr(sim, "realism", None)
    viz = getattr(realism, "viz", None)
    advanced = getattr(sim, "advanced", None)
    if viz:
        thrust, axes = np.asarray(viz["thrust"], float), np.asarray(viz["axes"], float)
        aero = np.array(viz.get("aero_force", np.zeros((n, 3))), float)
        if "omega" in viz and "kf" in viz:
            iso = np.asarray(viz["kf"], float) * np.asarray(viz["omega"], float) ** 2
            aero = aero + np.einsum("nr,nrk->nk", thrust - iso, axes)
        if "rotor_force" in viz:
            aero = aero + np.asarray(viz["rotor_force"], float).sum(axis=1)
        if getattr(getattr(sim, "cfg", None), "aero", None) in ("upstream", "regularised"):
            aero += ideal_downwash(sim, realism.kin.pos)
        out.update(rotor_pos=np.asarray(viz["rotor_pos"], float), axes=axes, thrust=thrust, aero=aero,
                   velocity_at=viz.get("velocity_at"))
        return out
    P, _, R, _ = sim.true_states()
    rotors = np.array([np.column_stack([d.ROTORS, np.zeros(len(d.ROTORS))]) for d in ds])     # (N, 4, 3) body
    out.update(rotor_pos=P[:, None, :] + np.einsum("nij,nrj->nri", R, rotors),
               axes=np.repeat(R[:, None, :, 2], rotors.shape[1], axis=1))
    if realism is not None:                  # before the first physics substep: nothing has spun up yet
        out.update(thrust=np.zeros(rotors.shape[:2]), aero=np.zeros((n, 3)),
                   velocity_at=getattr(getattr(realism, "aero", None), "velocity_at", None))
        return out
    rpm = np.minimum(np.asarray(rpm, float).reshape(n, -1), np.array([d.MAX_RPM for d in ds])[:, None])
    aero = ideal_downwash(sim, P)
    velocity_at = None
    if advanced is not None:
        aero += advanced.aero_force
        if advanced.flow is not None:
            velocity_at = advanced.velocity_at
    out.update(thrust=np.array([d.KF for d in ds])[:, None] * rpm ** 2, aero=aero, velocity_at=velocity_at)
    return out


def choose_flow(mode, air, t):
    """At the first moment with thrust: (mode, note). mode: 'jet' (smoke_flow: jet), 'aero' (the realism
    layer's velocity_at, if it blows below the thrusting rotors) or 'none' (no air model; note says why)."""
    if mode == "jet":
        return "jet", ""
    if air["velocity_at"] is None:
        return "none", "no sampled air field (smoke_flow: jet draws the stand-alone jet)"
    on = air["thrust"] > 0.1 * air["thrust"].max()
    if np.allclose(air["velocity_at"]((air["rotor_pos"] - 0.05 * air["axes"])[on], t), 0):
        return "none", ("the realism layer's velocity_at is zero below every thrusting rotor (no jet model yet); "
                        "smoke_flow: jet draws the stand-alone jet")
    return "aero", ""


def flow(mode, air):
    """The velocity field u(points, t) for this moment (a JetField is rebuilt from the current thrust)."""
    if mode == "aero":
        return air["velocity_at"]
    return JetField(air["rotor_pos"], air["axes"], air["thrust"], air["prop_radius"], air["scale"])


def speed_scale(air):
    """m/s, top of the smoke colour scale: the fastest hover jet among the modules (Kiran 2025 at z = 0,
    hover thrust = weight / 4 per rotor), rounded up to 1, 2, 2.5, 4, 5 or 8 x 10^k."""
    U = np.sqrt(air["weight"] / air["thrust"].shape[1] / (2 * RHO * np.pi * air["prop_radius"] ** 2))
    v = float(np.max(U)) * KIRAN_A / KIRAN_B
    e = 10 ** np.floor(np.log10(v))
    return float(next(m * e for m in (1, 2, 2.5, 4, 5, 8, 10) if m * e >= v))


def ideal_downwash(sim, P):
    """(N, 3) world N: the fitted downwash on each module (physics/downwash.py), straight down; zeros otherwise."""
    from modular_uav.physics import downwash
    cfg, e, n = sim.cfg, sim.env, len(P)
    F = np.zeros((n, 3))
    if cfg.aero not in ("upstream", "regularised"):
        return F
    previous = getattr(e, "_aero_previous_rpm", None)
    if previous is None:
        previous = getattr(e, "last_clipped_action", np.zeros((n, 4)))
    rpm = np.asarray(previous, float).reshape(n, -1)
    k = np.array([sim.mtypes[kind].scale for kind in sim.kinds], float)
    same = bool(np.all(k == k[0]))
    for j in range(n):                                     # upper module j onto every other module i
        dz, dxy = P[j, 2] - P[:, 2], np.linalg.norm(P[:, :2] - P[j, :2], axis=1)
        with e._drone(j):
            thrust = e.KF * np.sum(rpm[j] ** 2)
            if same:
                f = downwash.force(dz, dxy, e, thrust, cfg, k_upper=k[j], k_lower=k[0])
            else:
                f = np.array([downwash.force(dz[i], dxy[i], e, thrust, cfg, k_upper=k[j], k_lower=k[i])
                              for i in range(n)], float)
        f[j] = 0.0
        F[:, 2] -= f
    return F
