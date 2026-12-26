"""The tables of a batch, from the simulations that the planning code sets up. Nothing here runs during a flight."""
import copy
import functools
from types import SimpleNamespace
from typing import NamedTuple

import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation
from scipy.stats import norm

from modular_uav.batch.air import DRYDEN, FIELD, MEAN, OFF, AirLaw, Field, Wakes, Wings
from modular_uav.batch.cages import CageLaw, Cages
from modular_uav.batch.joints import NEVER, RODS, JointLaw, Latches, Pairs, System, Touches
from modular_uav.batch.mission import PARTS, VIEWS, Flights, Route, Seats, Ways
from modular_uav.batch.motors import Curves, MotorLaw, Motors
from modular_uav.batch.sensors import Belief, SensorLaw, Sensors
from modular_uav.batch.stiff import BENDING, COMPLIANT, RIGID, Fitted, FittedLaw, Rods, Welds, fitted_law
from modular_uav.batch.tables import Bodies, fill, grips, rows
from modular_uav.config.fields import FIELDS
from modular_uav.config.resolve import effects
from modular_uav.dock.mission import Mission
from modular_uav.physics.actuators import OCV_SOC, Actuators
from modular_uav.physics.air.analytic import Aero, _rod_segments, sanchez_cuevas
from modular_uav.physics.structure.bushing import Bushing
from modular_uav.physics.structure.cages import Cages as Cages_
from modular_uav.physics.structure.contact import Contacts
from modular_uav.physics.structure.docking import latches
from modular_uav.physics.vehicle import from_sim
from modular_uav.sensing.estimator import Estimator
from modular_uav.sensing.imu import Imu, lpf2p_coeffs
from modular_uav.sensing.positioning import Positioning
from modular_uav.sims.base import BaseSim
from modular_uav.utils.rng import Rng

WIND = {"off": OFF, "mean": MEAN, "ou": FIELD, "dryden": DRYDEN}
NOT_YET = -1.0


class Plan(BaseSim):
    """A simulation without an engine, for a batch: it only works out what the models know about a flight before it starts."""
    alone = False

    def build(self, starts, rpys, no_contact):
        self.start = starts, Rotation.from_euler("xyz", rpys).as_quat(), no_contact

    def read(self):
        still = np.zeros((self.n, 3))
        return self.start[0], self.start[1], still, still

    def disconnect(self):
        pass


def plans(configs):
    """The mission and the Plan of every flight. Flights that differ only in their seed share everything but the dice."""
    known, missions, out = {}, [], []
    for c in configs:
        key = tuple(repr(getattr(c, f.name)) for f in FIELDS if f.name != "seed")
        if key in known:
            m, first = known[key]
            p = copy.copy(first)
            p.cfg = c
            complete(p, first)
        else:
            if c.aero == "navier_stokes":
                raise SystemExit("config error: a batch cannot fly with aero: navier_stokes")
            m = Mission(c)
            p = Plan(c, m.starts(), m.welds, [[0.0, 0.0, y] for y in m.yaws], m.mtypes, list(m.kinds), m.no_contact)
            m.attach(p, 0, 0)
            complete(p)
            known[key] = m, p
        missions.append(m)
        out.append(p)
    return missions, out


def complete(p, like=None):
    """What the tables of a flight begin with. p: the simulation. Every flight of a batch has a row in every table, also in those of
    models that it does not use; `law` switches them off. like: the same flight with another seed, to share all but the dice."""
    c = p.cfg
    v, rng = from_sim(p), Rng(c.seed)
    measured = copy.copy(c)
    measured.aero, measured.structure = "analytic", "elastic"
    p.vehicle, p.seed = v, rng.seed
    p.act = Actuators(c, v, rng.stream("actuators"))
    p.aero = Aero(c if c.aero == "analytic" else measured, v, rng.stream("aero"))
    p.imu, p.positioning = Imu(c, v, rng.stream("imu")), Positioning(c, v, rng.stream("positioning"))
    p.estimator = Estimator(c, v, p.pos, p.vel, p.R)
    if like:
        return
    types, turned = [p.mtypes[k] for k in p.kinds], Rotation.from_quat([w[3] for w in p.welds]).as_matrix() if p.welds else np.zeros((0, 3, 3))
    p.bends = c.structure == "elastic"
    p.how = BENDING if p.bends else RIGID if c.structure == "rigid" else COMPLIANT
    windy = c.aero in ("none", "upstream", "regularised") and c.wind != "off"                # what the wind adds to the fitted drag
    if p.bends:
        p.rod_drag = int((c.aero != "analytic" or "body_drag" in effects(c, "aero_effects")) and (c.aero != "none" or c.wind != "off"))
    else:                                                    # with the analytic air the drag of stiff rods is in stiff.Rods
        p.rod_drag = 1 if c.aero == "navier_stokes" else 2 if windy else 0
    p.frame_drag = 1 if c.aero == "navier_stokes" else 2 if windy else int(c.aero == "analytic" and "body_drag" in effects(c, "aero_effects"))
    if p.bends or p.rod_drag:
        p.cages = Cages_(types, c, p.bends)
    else:
        p.cages = Cages_([SimpleNamespace(rods=(), rod_radius=t.rod_radius, vertices=np.zeros((0, 3)), mass=t.mass, J=t.J) for t in types], c, False)
    p.bushing = Bushing(c, v, p.welds) if p.how == COMPLIANT else None
    if p.bends:
        p.contacts, p.latches = Contacts(p.cages.frames, p.no_contact, p.welds), latches(p.cages, types, p.welds, c)
        p.springs = np.array([c.elastic_dock_stiffness, c.elastic_dock_angular_stiffness, c.elastic_contact_stiffness, c.elastic_contact_damping,
                              c.elastic_contact_friction])
        return
    W = len(p.welds)
    p.contacts, p.springs = SimpleNamespace(apart=np.ones((p.n, p.n), bool), face=np.full((p.n, p.n), -1)), np.zeros(5)
    most = np.column_stack([p.bushing.f_max, p.bushing.m_max]) if p.bushing and W and c.bushing_break else np.full((W, 2), np.inf)
    p.latches = SimpleNamespace(pair=np.array([w[:2] for w in p.welds], np.int64).reshape(-1, 2), centre=np.zeros((W, 2, 3)), shape=np.zeros((W, 2, 6, 0)),
                                docked=turned, offset=np.array([w[2] for w in p.welds], float).reshape(-1, 3), face=np.zeros(W),
                                capture=p.bushing.t_cap if p.bushing and W else np.zeros(W), limit=most)


def cat(parts):
    return np.concatenate([np.asarray(x) for x in parts])


def offsets(counts):
    return np.cumsum([0, *counts]).astype(np.int32)


def once(tables):
    """Equal tables are kept once: (the different ones, which of them each entry uses)."""
    known, which = {}, []
    for t in tables:
        key = tuple(np.asarray(x).tobytes() for x in t)
        which.append(known.setdefault(key, (len(known), t))[0])
    return [t for _, t in sorted(known.values(), key=lambda x: x[0])], np.array(which, np.int32)


def padded(x, width, axis=-1):
    room = [(0, 0)] * x.ndim
    room[axis] = (0, width - x.shape[axis])
    return np.pad(x, room)


def bodies(plans, first):
    n, pos, vel = first[-1], cat(p.pos for p in plans), cat(p.vel for p in plans)
    zero = np.zeros((n, 3))
    types = [p.mtypes[k] for p in plans for k in p.kinds]
    return fill(Bodies, flight=np.repeat(np.arange(len(plans)), np.diff(first)), mass=[t.mass for t in types],
                J=[np.diag(t.J) for t in types], pos=pos, vel=vel, q=cat(p.quat for p in plans), w=cat(p.w for p in plans), R=cat(p.R for p in plans),
                acc=zero, before=vel, force=zero, torque=zero)


def motors(plans):
    acts, vehicles = [p.act for p in plans], [p.vehicle for p in plans]
    curves, which = once([a.curve for a in acts])
    cells, battery = once([(a.ocv,) for a in acts])
    first = offsets(len(t) for t, _ in curves)
    law = []
    for a, v, n, m in zip(acts, vehicles, which, battery):
        c, on = a.cfg, a.effects if a.cfg.actuators == "crazyflie" else ()
        law.append(dict(ideal=c.actuators == "ideal",
            thrust=c.motor_thrust_coeffs, power=c.motor_power_coeffs, volts_first=first[n], volts_count=len(curves[n][0]),
            charge_first=11 * m, sign=v.yaw_sign, nominal=c.pwm_v_nominal, levels=2.0 ** c.pwm_bits if "pwm" in on else 0.0,
            rise=c.motor_tau_rise, fall=c.motor_fall_coeff, slew=c.motor_slew_max, noise=c.motor_noise_std * ("thrust_noise" in on),
            noise_time=c.motor_noise_tau, r0=c.battery_r0, r1=c.battery_r1, relax=c.battery_tau1, capacity=c.battery_capacity_mah * 3.6,
            idle=c.battery_idle_current, compensated=c.pwm_battery_compensation, lag="motor_lag" in on, battery="battery" in on,
            inertia="rotor_inertia" in on, spread="unit_spread" in on, imbalance="imbalance" in on))
    zero = np.zeros((sum(v.n for v in vehicles), 4))
    real = [a.cfg.actuators == "crazyflie" for a in acts]                  # else every unit is as the controllers think
    same = lambda a, v, x, n: x if n else np.repeat(getattr(v, "kf" if x is a.true_kf else "km")[:, None], 4, axis=1)
    m = fill(Motors, scale=cat(v.scale for v in vehicles), kf=cat(v.kf for v in vehicles), before=zero,
             true_kf=cat(same(a, v, a.true_kf, n) for a, v, n in zip(acts, vehicles, real)),
             true_km=cat(same(a, v, a.true_km, n) for a, v, n in zip(acts, vehicles, real)),
             tilt=cat(a.tilt if n else np.tile([0.0, 0.0, 1.0], (*a.tilt.shape[:2], 1)) for a, n in zip(acts, real)), across=cat(a.across for a in acts),
             beside=cat(a.beside for a in acts), extra_mass=cat(a.dm for a in acts), centre=cat(a.com for a in acts),
             imbalance=cat(a.mue for a in acts), inertia=cat(a.rotor_inertia for a in acts), lagged=zero, omega=zero, omega_dot=zero,
             phase=cat(a.phase for a in acts), noise=cat(a.noise for a in acts), volts=cat(a.v_bat for a in acts),
             charge=cat(a.soc for a in acts), drop=zero[:, 0], current=zero[:, 0], pull=zero[:, :3], shake=zero[:, :3])
    table = fill(Curves, thrust=cat(t for t, _ in curves), volts=cat(v for _, v in curves), charge=np.tile(OCV_SOC, len(cells)),
                 open=cat(o for o, in cells))
    return m, rows(MotorLaw, law), table


def air(plans, dt):
    aeros = [p.aero for p in plans]
    law = []
    for p in plans:
        c, on = p.cfg, effects(p.cfg, "aero_effects") if p.cfg.aero == "analytic" else ()
        law.append(dict(
            density=c.air_density, slope=c.aero_blade_slope, inflow="inflow" in on, vortex_ring="vrs" in on, jets="jets" in on,
            delay="jet_delay" in on, turbulence="turbulence" in on, ground="ground" in on, rotor_drag="rotor_drag" in on,
            frame_drag=p.frame_drag, given=c.aero == "navier_stokes", ground_range=c.ground_range, ground_spacing=c.ground_spacing, ground_kb=c.ground_kb,
            ground_far=sanchez_cuevas(c.ground_range, c.ground_spacing, c.ground_kb), ground_max=c.ground_max,
            ceiling=np.inf if c.ceiling_z is None or c.aero != "analytic" else c.ceiling_z, ceiling_max=c.ceiling_max, spread=c.jet_spread, bd=c.jet_bd,
            z0=c.jet_z0, merge_start=c.jet_merge_start, merge_end=c.jet_merge, reach=c.jet_range, cutoff=c.jet_cutoff,
            max_delay=c.jet_max_delay, disk=8 * np.pi * c.air_density, axial=c.jet_ti_axial, lateral=c.jet_ti_lateral, time_scale=c.jet_time_scale,
            settle=c.jet_speed_tau, gain=c.jet_gain, frame_cd=c.drag_frame_cd, rod_cd=c.drag_rod_cd, wind=WIND[c.wind],
            mean=c.wind_mean if c.wind != "off" else [0, 0, 0], sigma=c.wind_sigma, tau=c.wind_tau, modes=c.wind_modes, w20=c.wind_w20,
            slowest=c.wind_dryden_vmin))
    tables, which = once([(t, [step]) for a in aeros for step, t in a.travel])
    M = len(which)

    def swirl(a):
        n = len(a.length)
        return np.concatenate([a.turb[:4 * n].reshape(n, 4, 3), a.turb[4 * n:5 * n, None]], axis=1)

    wings = fill(Wings, radius=cat(a.radius for a in aeros), length=cat(a.length for a in aeros), kd=cat(a.kd for a in aeros),
                 flap=cat(a.kflap for a in aeros), frame=cat(a.frame_area for a in aeros), rotors=cat(p.vehicle.rotor_body for p in plans),
                 table=which, travel=[t for t, _ in tables], travel_step=[s[0] for _, s in tables], push=cat(a.push for a in aeros),
                 pace=np.ones(M), own=np.zeros(M), breeze=np.zeros((M, 3)),
                 swirl=cat(swirl(a) for a in aeros), wind=cat(np.tile(a.wind.mean, (len(a.length), 1)) for a in aeros), dryden=np.zeros((M, 5)), air=np.zeros((M, 5, 3)),
                 thrust=np.zeros((M, 4)), drag=np.zeros((M, 3)), side=np.zeros((M, 4, 3)))
    modes = max(a.cfg.wind_modes if a.cfg.wind == "ou" else 0 for a in aeros)
    waves = [np.stack([a.wind.k, *a.wind.amp]) if a.cfg.wind == "ou" else np.zeros((3, 0, 3)) for a in aeros]
    waves = np.stack([padded(w, modes, 1) for w in waves])
    field = fill(Field, k=waves[:, 0], a=waves[:, 1], b=waves[:, 2])
    H = max(int(np.ceil(p.cfg.jet_max_delay / dt)) + 2 for p in plans)
    w = Wakes()
    w.head = wp.zeros(1, dtype=int)
    for name, shape in (("thrust", (H, M)), ("centre", (H, M, 4)), ("axis", (H, M, 4)), ("origin", (H, M)), ("along", (H, M)), ("total", (H, M))):
        setattr(w, name, wp.zeros(shape, dtype=Wakes.vars[name].type.dtype))
    return wings, rows(AirLaw, law), field, w


def beliefs(plans):
    """What every module knows of itself at the start: the truth."""
    e = [p.estimator for p in plans]
    return dict(pos=cat(x.p for x in e), vel=cat(x.vel for x in e), q=cat(x.q for x in e), R=cat(x.R for x in e), w=cat(p.w for p in plans),
                bias=cat(x.ba for x in e), P=cat(x.P for x in e).reshape(-1, 4, 3, 4, 3).transpose(0, 1, 3, 2, 4))


def sensors(plans, dt):
    law, root = [], np.sqrt(dt)
    for p in plans:
        c, on = p.cfg, effects(p.cfg, "sensor_effects")
        s, e, u = p.positioning, p.estimator, p.imu
        lsb = u.lsb if "imu_quantisation" in on else (0.0, 0.0)
        low = [lpf2p_coeffs(1 / dt, f) if "imu_filters" in on else np.zeros(5) for f in (c.imu_gyro_lpf_hz, c.imu_acc_lpf_hz)]
        law.append(dict(
            onboard=c.sensing == "onboard", gyro_white=u._white[0] / root, acc_white=u._white[1] / root, gyro_walk=u._walk[0] * root,
            acc_walk=u._walk[1] * root, gyro_range=u.range[0], acc_range=u.range[1], gyro_step=lsb[0], acc_step=lsb[1],
            vibration=u._vib, gyro_filter=low[0], acc_filter=low[1], positioning=s.kind != "none" and c.sensing == "onboard", period=s.period, latency=s.latency,
            place=s.sigma_pos, angle=-1.0 if s.sigma_att is None else s.sigma_att, lost=norm.ppf(s.dropout), q_acc=e._qn[[0, 0, 1]],
            q_gyro=e._qn[[2, 2, 3]], q_bias=e._qn[4], r_place=e._r_pos, r_angle=e._r_att, start=c.ekf_init_att ** 2,
            reset=c.ekf_att_reset, thrust_axis=e._thrust_axis, bias=e._nx > 9))
    imus, places = [p.imu for p in plans], [p.positioning for p in plans]
    M = sum(p.n for p in plans)
    waiting = max(int(np.ceil(s.latency / s.period)) + 2 for s in places)
    waves = any(s._a.any() for s in places)
    zero, spread = np.zeros((M, 3)), lambda x: np.stack(x) if waves else np.zeros((len(plans), 0) + x[0].shape[1:])
    s = fill(Sensors, gyro_mix=cat(u.Mg for u in imus), acc_mix=cat(u.Ma for u in imus), acc_unit=cat(u.acc_cal for u in imus),
             gyro_bias=cat(u.bg for u in imus), acc_bias=cat(u.ba for u in imus), memory=np.zeros((M, 4, 3)), raw=np.zeros((M, 2, 3)), gyro=zero, acc=zero,
             due=cat(x.next_t for x in places), sent=np.zeros(M), read=np.zeros(M), arrives=np.zeros((M, waiting)),
             seen_at=np.zeros((M, waiting, 3)), seen_q=np.zeros((M, waiting, 4)), wave=spread([x._k for x in places]),
             shift=spread([x._phi for x in places]), size=spread([x._a for x in places]))
    return s, rows(SensorLaw, law), fill(Belief, **beliefs(plans))


def cages(plans):
    frames = [p.cages.frames for p in plans]
    modes = max(f.shape.shape[2] for f in frames)
    vectors = lambda x: np.moveaxis(padded(x, modes), 1, 2)                       # (rows, 3, modes) -> (rows, modes, 3)
    tables, of = once([(f.nodes, vectors(f.shape), vectors(f.mass_shape)) for f in frames])
    kinds, kind = once([(vectors(c[None, :3])[0], vectors(c[None, 3:])[0], np.r_[o, np.ones(modes - len(o))])
                        for f in frames for c, o in zip(f.coupling, f.omega)])
    base, nodes, rods = offsets(len(t[0]) for t in tables), offsets(len(f.row) for f in frames), offsets(len(f.rods) for f in frames)
    M, first = len(kind), offsets(len(f.mass) for f in frames)
    P, S, zero = nodes[-1], rods[-1], np.zeros((M, 3))
    law = [dict(damping=f.damping, limit=p.cfg.elastic_strain_limit if p.bends else np.inf, bends=p.bends, drag=p.rod_drag)
           for p, f in zip(plans, frames)]
    begin = lambda name, start: np.r_[cat(getattr(f, name)[:-1] + o for f, o in zip(frames, start)), start[-1]]
    first_node, first_rod = begin("first", nodes), begin("first_rod", rods)
    c = fill(Cages, node=cat(t[0] for t in tables), shape=cat(t[1] for t in tables), weight=cat(t[2] for t in tables), first=first_node,
             first_rod=first_rod, kind=kind, radius=cat(f.radius for f in frames), span=cat(f.span for f in frames),
             lead=[k[0] for k in kinds], swing=[k[1] for k in kinds], omega=[k[2] for k in kinds],
             owner=np.repeat(np.arange(M), np.diff(first_node)), row=cat(f.row + base[n] for f, n in zip(frames, of)),
             rods=cat(f.rods + o for f, o in zip(frames, nodes)), rod_owner=cat(f.owner + o for f, o in zip(frames, first)),
             length=cat(f.length for f in frames), q=np.zeros((M, modes)), v=np.zeros((M, modes)), load=np.zeros((M, modes)), change=np.zeros((M, modes)), spin=zero,
             at=np.zeros((P, 3)), slip=np.zeros((P, 3)), swirl=np.zeros((P, 3)), point=np.zeros((P, 3)), speed=np.zeros((P, 3)), air=np.zeros((S, 3)), drag=np.zeros((S, 3)), speed_up=zero, spin_up=zero,
             bend=np.zeros(M), strain=np.zeros(M), bent=np.zeros(M), bent_by=np.zeros((M, 2)), twist=zero, whirl=zero, rate=np.zeros((M, modes)))
    return c, rows(CageLaw, law)


@functools.lru_cache(maxsize=None)
def elimination(pairs):
    """In which order the latches between these pairs of modules are eliminated. Latches of one level share no module, not
    even through those eliminated before, so they go at the same time; the ones with the fewest neighbours go first, which
    keeps the fill small. -> [(latches, {latch: its neighbours still to come})] per level."""
    near = [{n for n, q in enumerate(pairs) if n != k and set(p) & set(q)} for k, p in enumerate(pairs)]
    left, levels = set(range(len(pairs))), []
    while left:
        now, taken, few = [], set(), min(len(near[k]) for k in left) + 2
        for k in sorted(left, key=lambda k: (len(near[k]), k)):
            if k not in taken and len(near[k]) <= few:
                now.append(k)
                taken |= near[k] | {k}
        levels.append((now, {k: sorted(near[k]) for k in now}))
        left -= set(now)
        for k in now:
            for n in near[k]:
                near[n] = (near[n] | near[k]) - {n, k}
    return levels


@functools.lru_cache(maxsize=None)
def order(pairs):
    """The lists of joints.System for one flight, with latches and blocks counted from 0. Off-diagonal blocks follow the
    diagonal ones. -> (block of each pair of latches, [pivot, row, target, source, drain, from] per level, right_first, right)."""
    levels, L = elimination(pairs), len(pairs)
    turn = {k: n for n, k in enumerate(k for now, _ in levels for k in now)}
    block = {}
    for now, later in levels:
        for k in now:
            for n in later[k]:
                block[k, n] = L + len(block)
    out = []
    for now, later in levels:
        takes, drains = {}, {}
        for k in now:
            for a in later[k]:
                drains.setdefault(a, []).append((block[k, a], k))
                for b in later[k]:
                    if a == b or turn[a] < turn[b]:
                        takes.setdefault(a if a == b else block[a, b], []).append((block[k, a], block[k, b]))
        lists = [np.array(now, np.int32), np.array([(block[k, n], k) for k in now for n in later[k]], np.int32).reshape(-1, 2)]
        for table in (takes, drains):
            ends = np.cumsum([0, *(len(x) for x in table.values())])
            lists += [np.array(list(zip(table, ends[:-1], ends[1:])), np.int32).reshape(-1, 3), np.array([x for v in table.values() for x in v], np.int32).reshape(-1, 2)]
        out.append(lists)
    rights = [[(b, n) for (k, n), b in block.items() if k == a] for a in range(L)]
    return block, out, np.cumsum([0, *(len(x) for x in rights)]), np.array([x for r in rights for x in r], np.int32).reshape(-1, 2)


class Levels(NamedTuple):
    """Where the lists of each level begin: [(first, count)] of pivots, rows, targets and drains."""
    pivots: list
    rows: list
    targets: list
    drains: list


def joints(plans, first, cages, dt, contacts=16):
    """contacts: how many touches per module a flight with cages that bend has room for."""
    ls = [p.latches for p in plans]
    held = offsets(len(x.pair) for x in ls)
    M, modes = first[-1], cages.q.shape[1]
    L, vectors = held[-1], lambda x: np.moveaxis(padded(x, modes), 2, 3)
    pair = cat(x.pair + o for x, o in zip(ls, first)).astype(np.int64).reshape(-1, 2)
    law = [dict(hold=s[0], hold_turn=s[1], push=s[2], damp=s[3], friction=s[4]) for s in (p.springs for p in plans)]

    # Sums over the modes (joints.py): a = move - lead / m, b = swing / J, t = turn - b, each times its answer w
    kind, mass, J = cages.kind.numpy(), cat(p.cages.frames.mass for p in plans), cat(p.cages.frames.J for p in plans)
    zeta = np.repeat([p.cages.frames.damping for p in plans], np.diff(first))[:, None]
    omega = cages.omega.numpy()[kind]
    w = dt / np.sqrt(1 + 2 * zeta * omega * dt + (omega * dt) ** 2)                                             # (M, modes)
    lead, b = cages.lead.numpy()[kind] / mass[:, None, None], cages.swing.numpy()[kind] / J[:, None]            # (M, modes, 3)
    move, turn = vectors(cat(padded(x.shape, modes) for x in ls)[:, :, :3]), vectors(cat(padded(x.shape, modes) for x in ls)[:, :, 3:])
    a, t = (move - lead[pair]) * w[pair][..., None], (turn - b[pair]) * w[pair][..., None]                      # (L, 2, modes, 3)
    b = b * w[..., None]
    outer = lambda x, y: np.einsum("...mr,...mc->...rc", x, y)

    grip_first, grip = grips(pair, M)
    latches = fill(Latches, first=held, flight=np.repeat(np.arange(len(plans)), np.diff(held)), pair=pair, centre=cat(x.centre for x in ls), move=move,
                   turn=turn, ab=outer(a, b[pair]), tb=outer(t, b[pair]), aa=outer(a, a), at=outer(a, t), tt=outer(t, t), bb=outer(b, b),
                   docked=Rotation.from_matrix(cat(x.docked for x in ls)).as_quat() if L else np.zeros((0, 4)), offset=cat(x.offset for x in ls),
                   face=cat(x.face for x in ls), capture=cat(x.capture for x in ls), most=cat(x.limit for x in ls), grip_first=grip_first, grip=grip,
                   closed=np.zeros(L), start=np.full(L, NOT_YET), begin=np.zeros((L, 4, 3)), place=np.zeros((L, 2, 3)), scale=np.zeros((L, 2)),
                   force=np.zeros((L, 3)), moment=np.zeros((L, 3)), broke=np.full(L, NOT_YET), pull=np.zeros((M, 2, 3)))

    # The elimination: every flight's lists, sorted by level
    idle = lambda n: ({}, [], np.zeros(n + 1, np.int32), np.zeros((0, 2), np.int32))                            # welds that a card does not solve here
    plan = [order(tuple(map(tuple, x.pair.tolist()))) if p.bends else idle(len(x.pair)) for p, x in zip(plans, ls)]
    blocks = L + offsets(len(p[0]) for p in plan)                                                               # where a flight's off-diagonal blocks begin
    depth = max((len(p[1]) for p in plan), default=0)
    lists, starts, shares = [[] for _ in range(6)], [[] for _ in range(4)], [0, 0]
    for v in range(depth):
        for n in range(4):
            starts[n].append(sum(len(x) for x in lists[(0, 1, 2, 4)[n]]))
        for (_, levels, *_), o, z, own in zip(plan, held, blocks, np.diff(held)):
            if v >= len(levels):
                continue
            block = lambda x: np.where(x < own, x + o, x - own + z)
            pivot, row, target, source, drain, from_ = levels[v]
            lists[0].append(pivot + o)
            lists[1].append(np.column_stack([block(row[:, 0]), row[:, 1] + o]))
            lists[2].append(np.column_stack([block(target[:, 0]), target[:, 1:] + shares[0]]))
            lists[3].append(block(source))
            lists[4].append(np.column_stack([drain[:, 0] + o, drain[:, 1:] + shares[1]]))
            lists[5].append(np.column_stack([block(from_[:, 0]), from_[:, 1] + o]))
            shares = [shares[0] + len(source), shares[1] + len(from_)]
    join = lambda parts, width: np.concatenate(parts) if parts else np.zeros((0, width) if width > 1 else 0, np.int32)
    lists = [join(x, n) for x, n in zip(lists, (1, 2, 3, 2, 3, 2))]
    ends = [len(lists[n]) for n in (0, 1, 2, 4)]
    levels = Levels(*([(a, b - a) for a, b in zip(s, [*s[1:], e])] for s, e in zip(starts, ends)))
    right_first = np.r_[0, np.cumsum(cat(np.diff(p[2]) for p in plan))] if L else np.zeros(1)
    right = cat(np.column_stack([p[3][:, 0] - n + z, p[3][:, 1] + o]) for p, n, z, o in zip(plan, np.diff(held), blocks, held)).reshape(-1, 2)

    # Latches that share a cage. The one eliminated first is the row
    links = []
    for (where, *_), o, z, n in zip(plan, held, blocks, np.diff(held)):
        links += [(block - n + z, k + o, j + o) for (k, j), block in where.items()]
    links = np.array(links, np.int64).reshape(-1, 3)
    k, j = links[:, 1], links[:, 2]
    match = pair[k][:, :, None] == pair[j][:, None]                                                             # (links, 2, 2): which sides sit on one module
    real = match.any((1, 2))                                                                                    # the others are only filled later
    links, k, j = links[real], k[real], j[real]
    g, h = np.unravel_index(match[real].reshape(-1, 4).argmax(1), (2, 2)) if len(links) else (np.zeros(0, int), np.zeros(0, int))
    B = blocks[-1]
    system = fill(System, block=links[:, 0], latch=np.column_stack([k, j]), side=np.column_stack([g, h]), module=pair[k, g], aa=outer(a[k, g], a[j, h]),
                  at=outer(a[k, g], t[j, h]), ta=outer(t[k, g], a[j, h]), tt=outer(t[k, g], t[j, h]), pivot=lists[0], row=lists[1], target=lists[2],
                  source=lists[3], drain=lists[4], from_=lists[5], right_first=right_first, right=right, A=np.zeros((B, 6, 6)), U=np.zeros((B, 6, 6)),
                  D=np.zeros((L, 6, 6)), b=np.zeros((L, 6)), x=np.zeros((L, 6)))

    count = np.diff(first)
    meet = []
    for p, o in zip(plans, held):
        x = p.contacts
        meet.append(np.where(x.apart, np.where(x.face >= 0, x.face + o, NEVER), RODS).ravel())
    pairs = fill(Pairs, first=offsets(count ** 2)[:-1], meet=cat(meet))
    room = contacts * count * [p.bends for p in plans]               # the engine handles the contacts of cages that do not bend
    C, F, z = room.sum(), len(plans), np.zeros
    touches = fill(Touches, first=offsets(room), flight=np.repeat(np.arange(F), room), count=z(F), joined=z(F), module=np.full((C, 2), -1), node=z((C, 2, 2)),
                   part=z((C, 2)), at=z((C, 2, 3)), depth=z(C), normal=z((C, 3)), ground_first=z(M), ground=z(M), others=z(F), reach=z(M), low=z((M, 3)),
                   high=z((M, 3)), mark=z(M), tally=z(M), push=z((C, 2, 3)), turn=z((C, 2, 3)), load=z((C, 2, modes)), b=z(C), x=z(C), before=z(F), rounds=z(F), pushes=z(C), y=z((C // 4, 4)), D=z((C // 4, 4, 4)), trying=z(F),
                   some=z(1), most=z(1), at_block=z(1), going=z(1), guessing=z(1),
                   cell=offsets(room ** 2 // 16)[:-1], column=offsets(room * np.diff(held))[:-1], S=z(((room ** 2 // 16).sum(), 4, 4)),
                   K=z(((room ** 2 // 16).sum(), 4, 4)), X=z(((room * np.diff(held)).sum(), 6)), Y=z(((room * np.diff(held)).sum(), 6)),
                   force=z((C, 3)))
    return latches, rows(JointLaw, law), pairs, touches, system, levels


def missions(ms):
    """What every flight will do, the seats of its modules, and the paths."""
    ways, way = once([m.path or (np.zeros((0, 3)),) * 3 + (np.zeros(0),) for m in ms])
    first, route = offsets(len(w[0]) for w in ways), []
    for m, w in zip(ms, way):
        c = m.cfg
        degree = np.bincount(np.ravel(m.pairs), minlength=m.N).max() if len(m.pairs) else 0
        route.append(dict(
            offset=[*m.offset, 0.0], meet_z=c.meet_z, rise_t=c.rise_t, close_t=c.close_t, stage_scale=m.stage_scale, stage_z=m.stage_z,
            snap_gap=c.snap_gap, patience=m.judge.patience, patience_apart=m.judge_apart.patience, check_hover=c.check_hover_cm / 100,
            check_slot=c.check_slot_cm / 100, check_final=c.check_final_cm / 100, check_land=c.check_land_speed, fails=m.mask is not None,
            fail_z=c.fail_z, climb_rate=c.climb_rate, outage=c.outage, outage_t=c.outage_t, recover_pos=c.recover_pos_tol,
            recover_vel=c.recover_vel_tol, recover_tilt=c.recover_tilt_deg, recover_rate=c.recover_rate_tol,
            circles=c.circle, radius=c.radius, laps=c.laps, lap_t=c.lap_t, way=first[w], steps=len(ways[w][0]), turn=m.turn, land_speed=c.land_speed, land_low=c.land_speed_low,
            land_slow=c.land_slow_below, rest_z=m.rest_z, touch_z=m.touch_z, mass=m.m.sum(), central=c.controller == "centralised",
            view=VIEWS.index(c.assembly_rate), carry=c.carry_integral and c.ki_ratio > 0, kp=c.coordination_kp, kd=c.coordination_kd,
            messages=degree if c.controller == "distributed" else 0))
    F, M, start = len(ms), sum(m.N for m in ms), cat(m.starts() for m in ms)
    seats = fill(Seats, slot=cat(m.p for m in ms), Q=Rotation.from_matrix(cat(m.Q for m in ms)).as_quat(), lever=cat(m.lever for m in ms),
                 spread=cat(m.spread for m in ms), start=start, yaw=cat(m.yaws for m in ms),
                 upright=cat(m.upright for m in ms), fails=cat(m.mask if m.mask is not None else np.zeros(m.N) for m in ms), target=start,
                 off=np.full(M, NOT_YET), up=np.zeros(M), missed=np.zeros(M))
    never, zero = np.full(F, NOT_YET), np.zeros((F, 3))
    aim = np.array([m.p_d for m in ms])
    flights = fill(Flights, phase=np.zeros(F), since=np.zeros(F), over=np.zeros(F), slow_turn=zero, slow_rate=zero, pos=aim, vel=zero, acc=zero, yaw=np.zeros(F), up=np.zeros(F),
                   judged=np.zeros(F), looked=never, bad=np.zeros(F), now=np.zeros((F, 2)), part=np.zeros(F),
                   worst_of=np.zeros((F, PARTS + 1)), centre=zero, astray=np.zeros((F, 4)), lead=never, left=never, landing=np.zeros(F), leg_from=zero, leg_to=zero, leg_time=np.zeros(F), off=never,
                   ended=never, snap=np.full((F, 2), NOT_YET), hover=np.full((F, 3), NOT_YET), tilt=np.zeros(F), before=np.zeros(F),
                   lowest=np.full(F, np.inf), failed=np.zeros((F, 2)), dropped=np.full((F, 2), NOT_YET), recover=np.full((F, 2), NOT_YET),
                   final=np.full((F, 2), NOT_YET),
                   circle=never, worst=never, path=never, path_worst=np.zeros(F), land=np.full((F, 3), NOT_YET), gave_up=never, why=np.zeros((F, 4)), home=np.full((F, 2), -1))
    return rows(Route, route), seats, flights, fill(Ways, **{k: cat(w[n] for w in ways) for n, k in enumerate(Ways.vars)})


def stiff(plans, dt):
    """The fitted air, stiff rods and compliant welds (stiff.py), and how the modules of every flight are held."""
    drones = [d for p in plans for d in p.drones]
    fit = fill(Fitted, ground=[d.GND_EFF_COEFF for d in drones], lowest=[d.GND_EFF_H_CLIP for d in drones], drag=[d.DRAG_COEFF for d in drones],
               fit=[[d.DW_COEFF_1, d.DW_COEFF_2, d.DW_COEFF_3, d.DW_MIN_WIDTH] for d in drones], scale=[d.scale for d in drones])
    pieces = [_rod_segments(p.vehicle, max(int(p.cfg.drag_rod_segments), 1)) if p.cfg.aero == "analytic" and not p.bends else
              (np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0), np.zeros(0), np.zeros(0, int)) for p in plans]
    first = offsets(p.n for p in plans)
    owner = cat(x[4] + o for x, o in zip(pieces, first)).astype(int)
    swirl = [p.aero.turb[5 * p.n:] if len(x[4]) else np.zeros((0, 3)) for p, x in zip(plans, pieces)]
    rods = fill(Rods, owner=owner, first=np.r_[0, np.cumsum(np.bincount(owner, minlength=first[-1]))], middle=cat(x[0] for x in pieces),
                along=cat(x[1] for x in pieces), size=cat(2 * x[2] * x[3] for x in pieces), swirl=cat(swirl), drag=np.zeros((len(owner), 3)))
    K, C = (cat(getattr(p.bushing, a) if p.bushing else np.zeros((len(p.welds), 6, 6)) for p in plans) for a in "KC")
    n = len(K)
    return rows(FittedLaw, [fitted_law(p.cfg) for p in plans]), fit, rods, fill(Welds, K=K, C=C, middle=np.zeros((n, 3)), e0=np.zeros((n, 6))), wp.array([p.how for p in plans], dtype=int)
