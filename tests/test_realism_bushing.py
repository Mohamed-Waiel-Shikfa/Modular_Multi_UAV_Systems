"""Compliant, breakable welds (realism layer, Task 3; structure: compliant).

Engine tests fly a docked box pair (MuJoCo); the break and energy tests integrate the pair with a small
semi-implicit Euler (the engines' own scheme) so the load path is exact and nothing else acts.
"""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from modular_uav.config.loader import load
from modular_uav.physics.actuators import reference_vehicle
from modular_uav.physics.bushing import Bushing
from modular_uav.physics.realism import Kin

WELD = [(0, 1, np.array([0.12, 0.0, 0.0]), np.array([0.0, 0.0, 0.0, 1.0]))]   # box pair, face to face


def cfg_of(*flags):
    return load(["--scenario", "scenarios/box/pair.yaml", *flags])


def pair_sim(*flags, stretch=0.0):
    from modular_uav import sims
    cfg = cfg_of("--sim", "mujoco", *flags)
    # 3 m up: open loop, the pair sinks about 1 m in 1 s while the motors spin up (motor lag), and must not land
    s = sims.make(cfg, [[0.0, 0.0, 3.0], [0.12 + stretch, 0.0, 3.0]], WELD, no_contact=[(0, 1)])
    s.snap()
    return s


def test_bushing_holds_pair_within_1mm_in_hover():
    s = pair_sim()
    assert not s.realism.bushing.engine_weld
    d = [s.drone(i) for i in range(2)]
    rpm = np.array([[np.sqrt(x.M * x.G / (4 * x.KF))] * 4 for x in d])
    worst = 0.0
    for k in range(s.freq):                                     # 1 s of open-loop hover thrust
        s.step(rpm)
        if k > s.freq // 10:
            worst = max(worst, np.linalg.norm(s.realism.bushing.deflection[0, :3]))
    assert 0 < worst < 1e-3 and not s.realism.bushing.broken
    s.close()


def test_first_mode_above_attitude_bandwidth():
    """Stretch a docked pair by 1 mm, let it go (no thrust): the axial mode rings at about bushing_freq_hz."""
    s = pair_sim("--freq", "960", "--bushing_capture_t", "0", stretch=1e-3)
    x = []
    for _ in range(60):
        s.step(np.zeros((2, 4)))
        x.append(s.realism.bushing.deflection[0, 0])
    x = np.array(x)
    k = np.flatnonzero(np.sign(x[1:]) != np.sign(x[:-1]))[:3]
    t = (k + x[k] / (x[k] - x[k + 1])) / 960                    # zero crossings, s
    f = 1 / (2 * np.mean(np.diff(t)))
    assert 50 < f < 960 / 10
    s.close()


def integrate(b, v, F_ext, T, w0=None, vel0=None):
    """Semi-implicit Euler of the two modules under bushing + external forces; -> times, energies."""
    h = 1 / 960
    pos = np.array([[0.0, 0, 0], [0.12, 0, 0]])
    vel = np.zeros((2, 3)) if vel0 is None else np.array(vel0, float)
    R = np.repeat(np.eye(3)[None], 2, 0)
    w = np.zeros((2, 3)) if w0 is None else np.array(w0, float)
    J = v.J
    out = []
    for n in range(int(T / h)):
        kin = Kin(n * h, pos.copy(), vel.copy(), R.copy(), w.copy(), np.zeros((2, 3)))
        f = b.wrench(kin)
        E = 0.5 * v.mass @ (vel ** 2).sum(1) + 0.5 * np.einsum("ni,nij,nj->", w, J, w) + b.potential(kin)
        out.append(E)
        vel += h * (f[:, :3] + F_ext) / v.mass[:, None]
        tau = np.einsum("nji,nj->ni", R, f[:, 3:])
        w += h * np.linalg.solve(J, (tau - np.cross(w, np.einsum("nij,nj->ni", J, w)))[..., None])[..., 0]
        pos += h * vel
        R = R @ Rotation.from_rotvec(h * w).as_matrix()
    return np.array(out)


@pytest.mark.parametrize("factor, breaks", [(2.0, True), (0.5, False)])
def test_breaks_above_pull_off(factor, breaks):
    cfg = cfg_of()
    v = reference_vehicle(n=2)
    b = Bushing(cfg, v, WELD, np.random.default_rng(0))
    b.snap()
    pull = factor * cfg.bushing_pull_off_force
    integrate(b, v, np.array([[-pull, 0, 0], [pull, 0, 0]]), 0.3)
    if breaks:
        assert len(b.broken) == 1 and b.broken[0][:2] == (0, 1) and 0 < b.broken[0][2] < 0.3
        assert not b.active.any()
    else:
        assert not b.broken and b.active.all()
        assert b.deflection[0, 0] == pytest.approx(pull / b.K[0, 0, 0], rel=0.02)   # static stretch F / k


def test_energy_does_not_grow():
    """A free docked pair, no thrust, zero total momentum: total energy never rises, and the damping takes it out."""
    cfg = cfg_of("--bushing_capture_t", "0")
    v = reference_vehicle(n=2)
    b = Bushing(cfg, v, WELD, np.random.default_rng(0))
    b.snap()
    w = np.array([0.3, -0.2, 0.5])
    E = integrate(b, v, np.zeros((2, 3)), 2.0, w0=[w, -w], vel0=[[-0.01, 0, 0], [0.01, 0, 0]])
    coarse = E[::10]                                             # ~10 ms windows (discrete energy wobbles within a step)
    assert np.all(np.diff(coarse) <= 1e-9 * E[0])
    assert E[-1] < 1e-3 * E[0]
