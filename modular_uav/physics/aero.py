"""Aerodynamics, `aero: analytic`: per-rotor inflow thrust, rotor drag, ground/ceiling effect,
inter-rotor jets with transport delay and wake turbulence (physics/jet.py), body and cage drag, ambient
wind (physics/wind.py). `aero: none` keeps thrust = kf omega^2 and nothing else.

Level: L1 (quasi-steady closed form, measured constants). Frames: world z up; body as upstream (rotor
plane z = 0). Units SI; rotor speed rad/s. Equations, parameters and sources: docs/dev/realism/realism_aero.md.

Per substep (one call of Aero.forces for all N modules):
  1. ambient wind at every module (Wind.step), jets of every other module at every receiving point
     (rotor centres, frame centres, cage-rod segments) from the delayed source history, wake turbulence
     (Ornstein-Uhlenbeck per point with the jet's turbulence statistics);
  2. per rotor: airspeed V = v_rotor - u_air (v_rotor = v + R (w x r)); axial V_c = V . a, edgewise V_e;
     thrust from blade-element momentum theory at fixed omega (below), times the ground/ceiling gain;
     rotor drag (H force) -k_d omega V_e and flapping moment -k_flap omega (a x V) (RotorPy);
  3. frame drag (flat plate, C_D 1.18) and cage-rod drag (cylinder, normal component only) from the
     relative air at each point: partial overlap of a jet gives a torque;
  4. the rotor thrusts, centres and axes go into the jet history (they leave as wakes).
A module's own jets load its own cage rods (cage blockage) but not its own rotors or frame (the
measured kf already contains those; Epps 2022: no rotor-rotor interaction beyond x/D > 1).

Thrust at fixed omega (uniform inflow, one blade parameter b = sigma a / 4):
    C_T = b (theta (1 + 1.5 mu^2) - lambda_c - lambda_i),  lambda_c = V_c / (omega R),  mu = V_e / (omega R)
    lambda_i = lambda_h f(lambda_c / lambda_h) / sqrt(1 + (mu / lambda_h)^2),  lambda_h = sqrt(C_T / 2)
    f: climb -x/2 + sqrt(x^2/4 + 1); vortex ring state (-2 < x < 0) Leishman's empirical curve / 1.15
       (normalised so f(0) = 1); windmill (x <= -2) -x/2 - sqrt(x^2/4 - 1)
    theta from hover: C_T0 = kf / (rho A R^2), theta = C_T0 / b + sqrt(C_T0 / 2)
  so with zero inflow T = kf omega^2 exactly (the controllers' nominal model), and T = kf omega^2 C_T / C_T0.
"""
import copy

import numba as nb
import numpy as np

from dataclasses import replace

from modular_uav.config.loader import effects
from modular_uav.physics import jet as J
from modular_uav.physics.vehicle import RPM, YAW_SIGN, Vehicle
from modular_uav.physics.wind import Wind

G = 9.81


@nb.njit(cache=True)
def bemt_thrust(omega, kf, R, rho, b, Vc, Ve, vrs, out):
    """Thrust (N) of each rotor at fixed omega (rad/s) with axial airspeed Vc (m/s, + = along the thrust
    axis, i.e. climb) and edgewise airspeed Ve (m/s). Flat arrays (M,)."""
    for i in range(omega.shape[0]):
        w = omega[i]
        T0 = kf[i] * w * w
        if w <= 1e-6 or kf[i] <= 0.0 or (Vc[i] == 0.0 and Ve[i] == 0.0):
            out[i] = T0
            continue
        A = np.pi * R[i] * R[i]
        wR = w * R[i]
        CT0 = kf[i] / (rho * A * R[i] * R[i])
        theta = CT0 / b + np.sqrt(CT0 / 2.0)
        lc = Vc[i] / wR
        mu = Ve[i] / wR
        top = theta * (1.0 + 1.5 * mu * mu) - lc
        C = CT0
        for _ in range(60):
            if C <= 1e-12:
                li = 0.0
            else:
                lh = np.sqrt(C / 2.0)
                x = lc / lh
                if x >= 0.0:
                    f = -0.5 * x + np.sqrt(0.25 * x * x + 1.0)
                elif x <= -2.0:
                    f = -0.5 * x - np.sqrt(0.25 * x * x - 1.0)
                elif vrs:
                    f = (1.15 - 1.125 * x - 1.372 * x * x - 1.718 * x ** 3 - 0.655 * x ** 4) / 1.15
                else:
                    f = 1.0
                li = lh * f / np.sqrt(1.0 + (mu / lh) ** 2)
            Cn = b * (top - li)
            if Cn < 0.0:
                Cn = 0.0
            d = Cn - C
            C += 0.6 * d
            if abs(d) < 1e-10 * CT0:
                break
        out[i] = T0 * (C / CT0)


def sanchez_cuevas(zh, spacing, kb):
    """Sanchez-Cuevas, Heredia and Ollero 2017 multirotor ground-effect term D(z/r), T/T_inf = 1 / (1 - D).
    spacing = rotor distance / r (Carter 2021: 3.9 for a Crazyflie); fountain term at spacing / sqrt(2)."""
    d2, b2, z2 = spacing ** 2, spacing ** 2 / 2, 4 * zh ** 2
    return (1 / (16 * zh ** 2) + zh / (d2 + z2) ** 1.5 + 0.5 * zh / (2 * d2 + z2) ** 1.5
            + 2 * kb * zh / (b2 + z2) ** 1.5)


def boundary_gain(rotor_z, axis_z, R, cfg, ground=None):
    """Ground (and ceiling, if ceiling_z is set) thrust gain per rotor, from the distance along the rotor
    axis to the plane (z = 0 ground; z = ceiling_z ceiling). Arrays (M,)."""
    gain = np.ones_like(rotor_z)
    up = axis_z > 0.05                                        # axis within ~87 deg of vertical
    az = np.where(up, axis_z, 1.0)
    if ground is None:
        ground = "ground" in effects(cfg, "aero_effects")
    if ground:
        s = np.where(up, np.maximum(rotor_z, 0.0) / az, np.inf)
        zh = np.maximum(s / R, 0.25)
        far = sanchez_cuevas(cfg.ground_range, cfg.ground_spacing, cfg.ground_kb)
        D = np.where(zh < cfg.ground_range,
                     sanchez_cuevas(np.minimum(zh, cfg.ground_range), cfg.ground_spacing, cfg.ground_kb) - far, 0.0)
        gain = gain / np.maximum(1.0 - np.maximum(D, 0.0), 1.0 / cfg.ground_max)
    if cfg.ceiling_z is not None:
        s = np.where(up, np.maximum(cfg.ceiling_z - rotor_z, 0.0) / az, np.inf)
        zh = np.maximum(s / R, 1e-3)
        c = 0.5 + 0.5 * np.sqrt(1.0 + 1.0 / (8.0 * zh ** 2))        # Carter 2021 Eq. 3 (Hsiao 2018)
        gain = gain * np.minimum(c, cfg.ceiling_max)
    return gain


def _rod_segments(v, nseg):
    """Cage rods cut into nseg pieces: midpoints (S, 3) body, unit directions (S, 3) body, lengths (S,),
    radii (S,), owner module (S,)."""
    mids, dirs, lens, rads, own = [], [], [], [], []
    for i, rods in enumerate(v.rods):
        for a, b in np.asarray(rods, float).reshape(-1, 2, 3):
            L = np.linalg.norm(b - a)
            if L <= 0:
                continue
            t = (np.arange(nseg) + 0.5) / nseg
            mids.append(a[None] + t[:, None] * (b - a)[None])
            dirs.append(np.repeat(((b - a) / L)[None], nseg, 0))
            lens.append(np.full(nseg, L / nseg))
            rads.append(np.full(nseg, v.rod_radius[i]))
            own.append(np.full(nseg, i))
    if not mids:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0), np.zeros(0), np.zeros(0, np.int64)
    return (np.concatenate(mids), np.concatenate(dirs), np.concatenate(lens), np.concatenate(rads),
            np.concatenate(own).astype(np.int64))


class Aero:
    def __init__(self, cfg, vehicle, rng):
        """rng: np.random.Generator (stream "aero"). Child generators (wind, wake turbulence) are spawned
        from it deterministically, so turning one effect off never changes the other's draws."""
        self.cfg, self.v, self.rng = cfg, vehicle, rng
        self.ideal = cfg.aero != "analytic"
        self.effects = effects(cfg, "aero_effects")
        if self.ideal:
            return
        v, n = vehicle, vehicle.n
        wind_rng, self.turb_rng = rng.spawn(2)
        k = np.asarray(v.scale, float)
        self.lk = cfg.jet_length * k                                   # Kiran's l, Froude-scaled (derived)
        self.Rk = np.asarray(v.prop_radius, float)
        self.Ak = np.pi * self.Rk ** 2
        tabs = {}
        self.tabs = np.zeros((n, 2048))
        self.tab_step = np.zeros(n)
        for i in range(n):
            key = round(float(self.Rk[i] / self.lk[i]), 9)
            if key not in tabs:
                tabs[key] = J.delay_table(key, cfg)
            self.tab_step[i], self.tabs[i] = tabs[key]
        self.kd = cfg.aero_rotor_drag_kd * k ** 3                     # Froude: force ~ k^3, omega v ~ k^0
        self.kflap = cfg.aero_flap_k * k ** 4
        self.frame_area = np.asarray(cfg.drag_frame_area, float)[None] * (k ** 2)[:, None]   # (N, 3) body
        # The elastic model samples flow at the deformed rod positions and applies the modal loads.
        rod_vehicle = replace(v, rods=()) if cfg.structure == "elastic" else v
        self.seg = _rod_segments(rod_vehicle, max(int(cfg.drag_rod_segments), 1))
        S = len(self.seg[0])
        self.P = 5 * n + S
        self.owner = np.concatenate([np.repeat(np.arange(n), 4), np.arange(n), self.seg[4]]).astype(np.int64)
        self.self_ok = np.concatenate([np.zeros(5 * n, bool), np.ones(S, bool)])
        self.r_avg = np.concatenate([np.repeat(self.Rk, 4), np.zeros(n + S)])
        self.wind = Wind(cfg, n, wind_rng)
        self.turb = self.turb_rng.standard_normal((self.P, 3))       # unit OU states, stationary start
        self.hist = None
        self.F_filt = np.asarray(v.mass, float) * G
        self.parallel = self.P * n >= cfg.aero_parallel_min
        self.u_air = np.zeros((self.P, 3))

    def _uconv(self):
        Fc = np.maximum(self.F_filt, 0.01 * self.v.mass * G)
        return np.sqrt(Fc / (2 * self.cfg.air_density * self.Ak * 4))

    # ------------------------------------------------------------------ main entry
    def forces(self, kin, omega, kf, axes_world, rotor_pos_world, dt):
        """kin: Kin; omega (N, 4) rad/s; kf (N, 4) true thrust coefficients; axes_world (N, 4, 3) unit
        rotor axes; rotor_pos_world (N, 4, 3) m.
        -> thrust (N, 4) N along each axis; F_rotor (N, 4, 3) world N at each rotor (H-force);
           F_body (N, 3) world N at the CoM (body and cage drag, wake loads); tau_body (N, 3) world N m about
           the CoM (cage-rod loads, flapping moments)."""
        omega = np.asarray(omega, float)
        n = omega.shape[0]
        if self.ideal:
            return kf * omega ** 2, np.zeros((n, 4, 3)), np.zeros((n, 3)), np.zeros((n, 3))
        c, v = self.cfg, self.v
        R = kin.R
        kf = np.ascontiguousarray(kf, float)
        axes = np.ascontiguousarray(axes_world, float)
        rp = np.ascontiguousarray(rotor_pos_world, float)
        if self.hist is None:
            self.hist = J.JetHistory(n, c.jet_max_delay, dt)
            self.hist.push(kf * omega ** 2, rp, axes)
        wind_mod = self.wind.step(kin.pos, kin.vel, dt)                # (N, 3)

        # receiving points: rotors (N*4), frame centres (N), rod segments (S)
        mid_b, dir_b, seg_len, seg_rad, seg_own = self.seg
        Rs = R[seg_own]
        rod_w = kin.pos[seg_own] + np.einsum("sij,sj->si", Rs, mid_b)
        pts = np.ascontiguousarray(np.concatenate([rp.reshape(-1, 3), kin.pos, rod_w]))
        wb = np.cross(kin.w[:, None, :], v.rotor_body)                  # body
        v_rot = kin.vel[:, None, :] + np.einsum("nij,nrj->nri", R, wb)
        v_rod = kin.vel[seg_own] + np.einsum("sij,sj->si", Rs, np.cross(kin.w[seg_own], mid_b))

        u = np.zeros((self.P, 3))
        if "jets" in self.effects:
            Fm = self.hist.T[self.hist.head].sum(1)
            a = 1.0 - np.exp(-dt / c.jet_speed_tau)
            self.F_filt = self.F_filt + a * (Fm - self.F_filt)
            u, sa, sl, ta, tl = J.jet_field(pts, self.owner, self.self_ok, self.r_avg, self.hist, "jet_delay" in self.effects,
                                            self.tabs, self.tab_step, self._uconv(), wind_mod,
                                            np.linalg.norm(kin.vel, axis=1) + np.linalg.norm(wind_mod, axis=1), self.lk, self.Rk, self.Ak, c,
                                            self.parallel)
            if "turbulence" in self.effects:
                e = np.exp(-dt / np.maximum(tl, dt))[:, None]
                self.turb = self.turb * e + np.sqrt(1 - e * e) * self.turb_rng.standard_normal((self.P, 3))
                along = np.einsum("pi,pi->p", self.turb, ta)[:, None] * ta
                u = u + sl[:, None] * self.turb + (sa - sl)[:, None] * along
        u = u + wind_mod[self.owner]
        self.u_air = u

        # rotors
        u_rot = u[:4 * n].reshape(n, 4, 3)
        V = v_rot - u_rot                                               # rotor relative to the air
        Vc = np.einsum("nri,nri->nr", V, axes)
        Ve_vec = V - Vc[..., None] * axes
        Ve = np.linalg.norm(Ve_vec, axis=-1)
        if "inflow" in self.effects:
            th = np.empty(4 * n)
            bemt_thrust(omega.ravel(), kf.ravel(), np.repeat(self.Rk, 4), c.air_density, c.aero_blade_slope,
                        np.ascontiguousarray(Vc).ravel(), Ve.ravel(), "vrs" in self.effects, th)
            thrust = th.reshape(n, 4)
        else:
            thrust = kf * omega ** 2
        if "ground" in self.effects or c.ceiling_z is not None:
            gain = boundary_gain(rp[..., 2].ravel(), axes[..., 2].ravel(), np.repeat(self.Rk, 4), c, "ground" in self.effects).reshape(n, 4)
            thrust = thrust * gain
        F_rotor = np.zeros((n, 4, 3))
        tau = np.zeros((n, 3))
        if "rotor_drag" in self.effects:
            F_rotor = -(self.kd[:, None] * omega)[..., None] * Ve_vec
            if np.any(self.kflap):
                tau -= ((self.kflap[:, None] * omega)[..., None] * np.cross(axes, V)).sum(1)

        # frame and cage drag
        F_body = np.zeros((n, 3))
        if "body_drag" in self.effects:
            Vf = u[4 * n:5 * n] - kin.vel                                # air relative to the frame
            sp = np.linalg.norm(Vf, axis=1)
            Vb = np.einsum("nji,nj->ni", R, Vf)                         # body frame
            area = np.einsum("ni,ni->n", self.frame_area, np.abs(Vb)) / np.maximum(sp, 1e-12)
            F_body += 0.5 * c.air_density * c.drag_frame_cd * (area * sp)[:, None] * Vf
            if len(seg_own):
                Vr = u[5 * n:] - v_rod
                e_w = np.einsum("sij,sj->si", Rs, dir_b)
                Vn = Vr - np.einsum("si,si->s", Vr, e_w)[:, None] * e_w
                Fr = (0.5 * c.air_density * c.drag_rod_cd * 2 * seg_rad * seg_len * np.linalg.norm(Vn, axis=1))[:, None] * Vn
                tr = np.cross(rod_w - kin.pos[seg_own], Fr)
                for d in range(3):
                    F_body[:, d] += np.bincount(seg_own, Fr[:, d], n)
                    tau[:, d] += np.bincount(seg_own, tr[:, d], n)

        self.hist.push(thrust, rp, axes)
        return thrust, F_rotor, F_body, tau

    def velocity_at(self, points, t):
        """points (P, 3) world m -> (P, 3) air velocity there (jets + wind), world m/s: the mean jet velocity
        from the stored wake history (as of the last substep) plus the ambient wind field; no turbulence."""
        pts = np.ascontiguousarray(np.asarray(points, float).reshape(-1, 3))
        if self.ideal:
            return np.zeros_like(pts)
        u = self.wind.at(pts)
        if self.hist is None or "jets" not in self.effects:
            return u
        P, n, c = len(pts), self.v.n, self.cfg
        uj, *_ = J.jet_field(pts, -np.ones(P, np.int64), np.ones(P, bool), np.zeros(P), self.hist, "jet_delay" in self.effects,
                             self.tabs, self.tab_step, self._uconv(), self.wind.u, np.linalg.norm(self.wind.u, axis=1), self.lk, self.Rk,
                             self.Ak, c, P * n >= c.aero_parallel_min)
        return u + uj


# ====================================================================== bench experiments (scorecard)
# Each bench_<name>(cfg) -> dict(value=float, unit=str, series=dict) reproduces a published measurement
# with Aero alone: static, open-loop modules at fixed rotor speed, as on the load cells of the papers.
# The scorecard (task: scorecard) calls them with the config of scenarios/realism/<name>.yaml.

CF2X = dict(KF=3.16e-10, KM=7.94e-12, PROP_RADIUS=0.02325, L=0.0397, TW=2.25)   # upstream cf2x.urdf, N/rpm^2


def bench_vehicle(cfg, n):
    """Vehicle of n identical modules of cfg's cage, without a simulator (nominal CF2X values, Froude-scaled
    as models/module.py does)."""
    from modular_uav.models import module
    t = module.types(cfg, [0])[0]
    k = t.scale
    kf = CF2X["KF"] * k ** 4 / RPM ** 2
    a = CF2X["L"] * k / np.sqrt(2)
    rxy = np.array([[a, a], [-a, a], [-a, -a], [a, -a]])
    mass = t.mass
    return Vehicle(mass=np.full(n, mass), J=np.repeat(t.J[None], n, 0), rotor_xy=np.repeat(rxy[None], n, 0),
                   yaw_sign=YAW_SIGN.copy(), kf=np.full(n, kf), km=np.full(n, CF2X["KM"] * k ** 5 / RPM ** 2),
                   prop_radius=np.full(n, CF2X["PROP_RADIUS"] * k), arm=np.full(n, CF2X["L"] * k),
                   max_omega=np.full(n, np.sqrt(CF2X["TW"] * mass * G / (4 * kf))), scale=np.full(n, k),
                   rods=tuple(np.asarray(t.rods, float).reshape(-1, 2, 3) for _ in range(n)),
                   rod_radius=np.full(n, t.rod_radius))


def _kin(pos, R=None, vel=None, t=0.0):
    from modular_uav.physics.realism import Kin
    pos = np.asarray(pos, float)
    n = len(pos)
    R = np.repeat(np.eye(3)[None], n, 0) if R is None else np.asarray(R, float)
    vel = np.zeros((n, 3)) if vel is None else np.asarray(vel, float)
    return Kin(t, pos, vel, R, np.zeros((n, 3)), np.zeros((n, 3)))


def _run_static(cfg, v, pos, seconds, dt=1 / 960, vel=None, seed=0, step_at=None, step_scale=1.0):
    """Hold modules still at hover rotor speed and return the vertical aero force (N) on each module per
    substep (steps, N) and the thrusts (steps, N, 4). step_at: at that time module 0's thrust x step_scale."""
    kin = _kin(pos, vel=vel)
    axes = np.repeat(np.array([0.0, 0, 1])[None, None], v.n, 0).repeat(4, 1)
    rp = kin.pos[:, None] + np.einsum("nij,nrj->nri", kin.R, v.rotor_body)
    om = np.repeat(np.sqrt(v.mass * G / (4 * v.kf))[:, None], 4, 1)
    kf = np.repeat(v.kf[:, None], 4, 1)
    aero = Aero(cfg, v, np.random.default_rng(seed))
    steps = int(round(seconds / dt))
    Fz, Th = np.zeros((steps, v.n)), np.zeros((steps, v.n, 4))
    for s in range(steps):
        kin.t = s * dt
        o = om
        if step_at is not None and s * dt >= step_at:
            o = om.copy()
            o[0] *= np.sqrt(step_scale)
        thrust, F_r, F_b, _ = aero.forces(kin, o, kf, axes, rp, dt)
        Fz[s] = (thrust[..., None] * axes + F_r).sum(1)[:, 2] + F_b[:, 2]
        Th[s] = thrust
    return Fz, Th, aero


def _bench_cfg(cfg):
    """The papers' modules are bare Crazyflies (Kiran 2025, Carter 2021): no cage, whatever cage the caller's
    scenario flies. (A box cage added 3 g and 12 rods of drag in the jet: far_pair read 0.928 instead of 0.945.)"""
    c = copy.copy(cfg)
    c.aero = "analytic"
    c.cage = "none"
    return c


def stacked_sweep(cfg, dzs, dx=0.0, seconds=1.2, settle=0.2):
    """Mean vertical force on the lower and upper module (fraction of hover thrust) vs separation dz (m),
    lower module dx (m) beside. Modules 2 m above the ground (no ground effect)."""
    c = _bench_cfg(cfg)
    v = bench_vehicle(c, 2)
    W = v.mass * G
    low, up = [], []
    for dz in dzs:
        Fz, _, _ = _run_static(c, v, [[0, 0, 2.0 + dz], [dx, 0, 2.0]], seconds)
        k = int(settle * 960)
        up.append(float(Fz[k:, 0].mean() / W[0]))
        low.append(float(Fz[k:, 1].mean() / W[1]))
    return np.array(low), np.array(up)


DZ_SWEEP = [0.065, 0.10, 0.13, 0.16, 0.20, 0.26, 0.33, 0.40, 0.50, 0.62, 0.80, 1.00]


def bench_stacked_pair(cfg):
    """Two modules stacked dz apart (Kiran 2025 load-cell experiment). value: the lower module's force as a
    fraction of hover thrust at dz = 13 cm (target 0.65 +/- 0.07); series: lower and upper vs dz."""
    low, up = stacked_sweep(cfg, DZ_SWEEP)
    return dict(value=float(np.interp(0.13, DZ_SWEEP, low)), unit="fraction of hover thrust",
                series=dict(dz=list(DZ_SWEEP), lower=low.tolist(), upper=up.tolist()))


def bench_far_pair(cfg):
    """Lower module of a stacked pair at dz = 62 cm (dz/l = 19; Kiran 2025: 0.95-0.98)."""
    dzs = [0.62, 0.80, 1.00]
    low, _ = stacked_sweep(cfg, dzs)
    return dict(value=float(low[0]), unit="fraction of hover thrust", series=dict(dz=dzs, lower=low.tolist()))


def bench_offset_decay(cfg):
    """Lower module dz/l = 4 below and dx/l beside the upper one; value: its force fraction at dx/l = 3.7
    (Kiran 2025: effect nearly gone, > 0.95)."""
    cfg = _bench_cfg(cfg)
    l = cfg.jet_length * bench_vehicle(cfg, 1).scale[0]
    xs = [0.0, 1.0, 2.0, 3.0, 3.7, 4.5, 6.0]
    low = [float(stacked_sweep(cfg, [4 * l], dx=x * l)[0][0]) for x in xs]
    return dict(value=float(np.interp(3.7, xs, low)), unit="fraction of hover thrust",
                series=dict(dx_over_l=xs, lower=low, dz_over_l=4.0))


def bench_fluctuation_ratio(cfg, seconds=6.0):
    """Std of the vertical force on the lower vs the upper module of a stacked pair at dz/l = 4
    (Kiran 2025, Figs. 5b/6b colour bars: peaks 2.1e-2 W lower, 1.3e-3 W upper, ratio about 16; the text's "two
    orders of magnitude" is looser than its own figure). Unfiltered substep samples."""
    c = _bench_cfg(cfg)
    v = bench_vehicle(c, 2)
    l = c.jet_length * v.scale[0]
    Fz, _, _ = _run_static(c, v, [[0, 0, 2.0 + 4 * l], [0, 0, 2.0]], seconds)
    k = int(0.5 * 960)
    su, sl = Fz[k:, 0].std(), Fz[k:, 1].std()
    W = v.mass[0] * G
    return dict(value=float(sl / max(su, 1e-300)) if su > 0 else float("inf"), unit="ratio",
                series=dict(std_lower_over_W=float(sl / W), std_upper_over_W=float(su / W)))


def bench_ground_effect(cfg):
    """Thrust gain of a module held at rotor height z/r over the ground (Carter 2021 tethered Crazyflie).
    value: the largest gain (fraction); series: gain vs z/r."""
    c = _bench_cfg(cfg)
    from modular_uav.config.loader import effects
    # no wake turbulence on top of what the caller chose (a plain ["-turbulence"] would re-enable its exclusions)
    c.wind, c.aero_effects = "off", sorted(effects(c, "aero_effects") - {"turbulence"}) or ["none"]
    v = bench_vehicle(c, 1)
    R = v.prop_radius[0]
    zr = [1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0]
    gain = []
    for z in zr:
        _, Th, _ = _run_static(c, v, [[0, 0, z * R]], 2 / 960)
        gain.append(float(Th[-1].sum() / (v.mass[0] * G) - 1))
    return dict(value=float(max(gain)), unit="fraction", series=dict(z_over_r=zr, gain=gain))


def bench_drag_decel(cfg, speed=1.0):
    """Lateral deceleration of a bare module at hover rotor speed moving at `speed` m/s, vs the RotorPy
    rotor-drag model a = 4 k_d omega v / m (Folk 2023, crazyflie_params.py). value: relative error."""
    c = _bench_cfg(cfg)
    c.wind = "off"
    c.cage = "none"
    v = bench_vehicle(c, 1)
    Fz, _, aero = _run_static(c, v, [[0, 0, 2.0]], 1 / 960, vel=[[speed, 0, 0]])
    kin = _kin([[0, 0, 2.0]], vel=[[speed, 0, 0]])
    axes = np.repeat(np.array([0.0, 0, 1])[None, None], 1, 0).repeat(4, 1)
    rp = kin.pos[:, None] + np.einsum("nij,nrj->nri", kin.R, v.rotor_body)
    om = np.repeat(np.sqrt(v.mass * G / (4 * v.kf))[:, None], 4, 1)
    thrust, F_r, F_b, _ = aero.forces(kin, om, np.repeat(v.kf[:, None], 4, 1), axes, rp, 1 / 960)
    ax = -((thrust[..., None] * axes + F_r).sum(1)[0, 0] + F_b[0, 0]) / v.mass[0]
    ref = 4 * c.aero_rotor_drag_kd * v.scale[0] ** 3 * om[0, 0] * speed / v.mass[0]
    return dict(value=float(abs(ax - ref) / ref), unit="relative error",
                series=dict(decel=float(ax), rotorpy=float(ref), speed=speed))


def transport_delay(cfg, dz, dt=1 / 960):
    """Time (s) for a 10% step in a source's thrust to reach a receiver dz below (half of its change)."""
    c = _bench_cfg(cfg)
    v = bench_vehicle(c, 2)
    t0 = 0.1
    Fz, _, _ = _run_static(c, v, [[0, 0, 2.0 + dz], [0, 0, 2.0]], t0 + 1.5, step_at=t0, step_scale=1.1)
    f = Fz[:, 1]
    k0 = int(round(t0 / dt))
    before, after = f[k0 - 1], f[-1]
    half = 0.5 * (before + after)
    idx = np.nonzero((f[k0:] - half) * np.sign(after - before) >= 0)[0]
    return float(idx[0] * dt) if len(idx) else float("inf")
