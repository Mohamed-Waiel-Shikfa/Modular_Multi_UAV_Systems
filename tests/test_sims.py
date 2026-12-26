"""Every engine: the caged model has the right mass, hovers and collides, and all fly it the same way. Tests of an
engine that is not installed are skipped (conftest.py)."""
import numpy as np
import pytest
from test_ideal_regression import gaps

from modular_uav import sims
from modular_uav.config import load
from modular_uav.physics.result import NotFinite
from modular_uav.tasks import run

ENGINES = ["mujoco", "pybullet", "isaac"]


@pytest.mark.parametrize("sim", ENGINES)
@pytest.mark.parametrize("cage", ["box", "tetra", "triangle", "hex", "dodeca"])
def test_caged_module_mass(sim, cage):
    c = load(["--sim", sim, "--cage", cage, "--task", "hover"])
    s = sims.make(c, [[0, 0, 0.1]])
    try:
        d = s.drone(0)
        assert 0.032 < d.M < 0.037 and d.J[0, 0] > 2.7e-5            # bare CF2X: 0.027 kg, 1.4e-5 kg m^2
        if sim == "mujoco":                                          # what the engine itself integrates
            mass, inertia = s.model.body_mass[s.bodies[0]], s.model.body_inertia[s.bodies[0]]
        elif sim == "isaac":
            mass, inertia = s.integrates["mass"][0], s.integrates["inertia"][0]
            assert s.integrates["damping"] == [[0, 0]]
        else:
            import pybullet as p
            info = p.getDynamicsInfo(s.bodies[0], -1, physicsClientId=s.client)
            mass, inertia = info[0], info[2]
        assert mass == pytest.approx(d.M) and list(inertia) == pytest.approx(list(d.J.diagonal()), rel=1e-5)
    finally:
        s.close()


@pytest.mark.parametrize("sim, force", [*((sim, np.nan) for sim in ENGINES), ("mujoco", 1e13), ("isaac", 1e39)])
def test_a_number_that_is_not_finite_ends_the_flight(sim, force):
    """MuJoCo starts again from the ground when an acceleration passes 1e10, PyBullet returns zeros, and PhysX
    ignores what is not finite in 32 bits. The state stays the last good one."""
    s = sims.make(load(["--sim", sim, "--task", "hover", "--realism", "ideal"]), [[0, 0, 1.0]])
    try:
        rpm = np.full((1, 4), 15000.0)
        for _ in range(10):
            s.step(rpm)
        before, work = s.true_state(0), s.physics.work

        def broken():
            work()
            s.physics.bodies.force.numpy()[0, 2] = force
        s.physics.work = broken
        with pytest.raises(NotFinite, match="a position or force is not a number"):
            s.step(rpm)
        assert all((x == y).all() for x, y in zip(before, s.true_state(0)))
    finally:
        s.close()


@pytest.mark.parametrize("sim", ["pybullet", "isaac"])
def test_engines_agree_in_free_flight(sim):
    """Same constants, same rotor order, no drag of the engine's own: half a second of uneven thrust ends in the same
    place as on MuJoCo. The others integrate to first order, which leaves about 1.5 dt / t = 1.2 % of the sideways speed."""
    end = {}
    for sim in ("mujoco", sim):
        s = sims.make(load(["--sim", sim, "--realism", "ideal", "--aero", "none"]), [[0, 0, 1.0]])
        d = s.drone(0)
        for _ in range(120):
            s.step(np.sqrt(d.M * d.G / (4 * d.KF)) * np.array([[1.004, 1.0, 1.002, 1.006]]))
        end[sim] = np.hstack([x[0].ravel() for x in s.true_states()])      # pos m, vel m/s, R, body rates rad/s
        s.close()
    assert np.abs(end["mujoco"][3:5]).min() > 0.05                         # it did pick up speed sideways
    np.testing.assert_allclose(end["mujoco"], end[sim], atol=5e-3)


@pytest.mark.parametrize("scenario", ["pair", "3x3"])
@pytest.mark.parametrize("sim", ["isaac"])
def test_docking_flight_agrees(sim, scenario, tmp_path):
    """A whole ideal flight, take-off to landing, against the two other engines: every module within 3 mm, and within
    8 mm in the 0.4 s around the snap. There PhysX closes the last gap of a weld in one step, the others in about ten."""
    paths = {}
    for name in ENGINES:
        out = tmp_path / name
        assert run(load(["--scenario", f"scenarios/box/{scenario}.yaml", "--sim", name, "--realism", "ideal", "--layers",
                         "none", "--print_every", "0", "--save_log", "true", "--log_rate", "24", "--output_folder", str(out)])) == 0
        with np.load(next(out.glob("*.npy"))) as d:
            paths[name] = d["states"][:, :3]                                # (N, xyz, T) m
    for name in ("mujoco", "pybullet"):
        gap = gaps(paths[sim], paths[name])
        assert gap[-11] < 3e-3 and gap[-1] < 8e-3, (name, gap[-11], gap[-1])


CAGES = ["box", "tetra", "triangle", "hex", "dodeca", "none"]


@pytest.mark.parametrize("sim, cage, realism",
                         [(s, c, "ideal") for s in ENGINES for c in CAGES]
                         + [("mujoco", c, "full") for c in CAGES] + [("pybullet", "box", "full"), ("isaac", "box", "full")])
def test_hover_task_passes(sim, cage, realism, tmp_path):
    """Every cage hovers: on the geometric controller under realism: full (the default hover_controller
    there) and on the stock PID under realism: ideal (docs/dev/realism/control.md). The full models are
    shared code, so the other engines fly one cage with them; the gate covers the rest."""
    assert run(load(["--sim", sim, "--cage", cage, "--task", "hover", "--print_every", "0",
                     "--realism", realism, "--layers", "none", "--output_folder", str(tmp_path)])) == 0


@pytest.mark.parametrize("sim", ENGINES)
@pytest.mark.parametrize("contact", [True, False])
@pytest.mark.parametrize("structure, height", [("rigid", 0.3), ("elastic", 0.12)])    # m; harder drops bend a cage too far
def test_modules_collide_unless_excluded(sim, contact, structure, height):
    """A module dropped (motors off) onto another lands on its cage; with the pair excluded it falls through."""
    c = load(["--sim", sim, "--cage", "box", "--task", "hover", "--structure", structure])
    s = sims.make(c, [[0, 0, 0.03], [0, 0, height]], no_contact=[] if contact else [(0, 1)])
    try:
        lowest = height
        for _ in range(240):
            s.step(np.zeros((2, 4)))
            z = s.state(1)[0][2]
            lowest = min(lowest, z)
        assert (z > 0.05) if contact else (lowest < 0.04)            # on the other cage: 0.06-0.08 m; fallen through: 0.03
    finally:
        s.close()
