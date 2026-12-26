"""Compliant, breakable welds (structure: compliant): a docked box pair on MuJoCo, with what else pushes on it under control."""
import numpy as np
import pytest

from modular_uav import sims
from modular_uav.config.loader import load

WELD = [(0, 1, np.array([0.12, 0.0, 0.0]), np.array([0.0, 0.0, 0.0, 1.0]))]   # box pair, face to face
ALONE = ["--aero", "none", "--actuators", "ideal", "--sensing", "truth", "--freq", "960"]        # nothing acts but the weld


def pair(*flags, stretch=0.0, push=None):
    """push: (2, 3) N on the modules on top of everything else, gravity taken away; None: a pair in the usual world."""
    cfg = load(["--scenario", "scenarios/box/pair.yaml", "--structure", "compliant", "--sim", "mujoco", *flags])
    # 3 m up: open loop, the pair sinks about 1 m in 1 s while the motors spin up (motor lag), and must not land
    s = sims.make(cfg, [[0.0, 0.0, 3.0], [0.12 + stretch, 0.0, 3.0]], WELD, no_contact=[(0, 1)])
    if push is not None:
        apply, weight = s.apply, np.array([[0, 0, d.M * d.G, 0, 0, 0] for d in s.drones])
        s.apply = lambda wrench: apply(wrench + weight + np.pad(push, ((0, 0), (0, 3))))
    s.snap()
    return s


def stretched(s):
    """m, how far the joint is open, in the first module's frame."""
    return s.R[0].T @ (s.pos[1] - s.pos[0]) - WELD[0][2]


def test_welds_hold_a_pair_within_1mm_in_hover():
    s = pair()
    rpm = np.array([[np.sqrt(x.M * x.G / (4 * x.KF))] * 4 for x in s.drones])
    worst = 0.0
    for k in range(s.freq):                                     # 1 s of open-loop hover thrust
        s.step(rpm)
        if k > s.freq // 10:
            worst = max(worst, np.linalg.norm(stretched(s)))
    assert 0 < worst < 1e-3 and not s.broken
    s.close()


def test_first_mode_above_attitude_bandwidth():
    """Stretch a docked pair by 1 mm, let it go (no thrust): the axial mode rings at about bushing_freq_hz."""
    s, x = pair(*ALONE, "--bushing_capture_t", "0", stretch=1e-3, push=np.zeros((2, 3))), []
    for _ in range(60):
        s.step(np.zeros((2, 4)))
        x.append(stretched(s)[0])
    s.close()
    x = np.array(x)
    k = np.flatnonzero(np.sign(x[1:]) != np.sign(x[:-1]))[:3]
    f = 1 / (2 * np.mean(np.diff((k + x[k] / (x[k] - x[k + 1])) / 960)))                         # from the zero crossings
    assert 50 < f < 960 / 10


@pytest.mark.parametrize("factor, breaks", [(2.0, True), (0.5, False)])
def test_breaks_above_pull_off(factor, breaks, capsys):
    pull = factor * load(["--scenario", "scenarios/box/pair.yaml"]).bushing_pull_off_force
    s = pair(*ALONE, push=np.array([[-pull, 0, 0], [pull, 0, 0]]))
    for _ in range(288):                                        # 0.3 s
        s.step(np.zeros((2, 4)))
    if breaks:
        assert len(s.broken) == 1 and s.broken[0][:2] == (0, 1) and 0 < s.broken[0][2] < 0.3
        assert "WELD BROKEN: modules 0-1" in capsys.readouterr().out
    else:
        assert not s.broken and stretched(s)[0] == pytest.approx(pull / s.bushing.K[0, 0, 0], rel=0.02)     # static stretch F / k
    s.close()


def test_energy_does_not_grow():
    """A free docked pair, no thrust, zero total momentum: total energy never rises, and the damping takes it out."""
    s = pair(*ALONE, "--bushing_capture_t", "0", push=np.zeros((2, 3)))
    w = np.array([0.3, -0.2, 0.5])
    s.data.qvel[:] = np.r_[-0.01, 0, 0, w, 0.01, 0, 0, -w]
    mass, J, energy = np.array([d.M for d in s.drones]), np.array([np.diag(s.mtypes[k].J) for k in s.kinds]), []
    for _ in range(1920):
        s.step(np.zeros((2, 4)))
        turn = s.R[0].T @ s.R[1]
        e = np.r_[s.R[0].T @ (s.pos[1] - s.R[1] @ WELD[0][2] / 2 - s.pos[0]) - WELD[0][2] / 2,
                  0.5 * np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0], turn[1, 0] - turn[0, 1]])]     # small angles
        energy.append(0.5 * mass @ (s.vel ** 2).sum(1) + 0.5 * np.sum(J * s.w ** 2) + 0.5 * e @ s.bushing.K[0] @ e)
    s.close()
    coarse = np.array(energy[::10])                             # ~10 ms windows (discrete energy wobbles within a step)
    assert np.all(np.diff(coarse) <= 1e-6 * energy[0]) and energy[-1] < 1e-3 * energy[0]
