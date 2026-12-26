"""The controllers: what each module knows, that their shares add up, and that a batch changes nothing."""

import copy
import json

import numpy as np
import pytest
import warp as wp
from scipy.spatial.transform import Rotation

from modular_uav.batch.control import pull_together
from modular_uav.batch.tables import grips
from modular_uav.config import load
from modular_uav.control.geometric import Controller
from modular_uav.models.drone import YAW_SIGN
from modular_uav.tasks import run

ROTOR = 0.0325 * np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]])
SLOTS = np.array([[-0.12, 0, 0], [0, 0, 0], [0.12, 0, 0]])                         # three modules in a row
UPRIGHT = np.tile(np.eye(3), (3, 1, 1))


def assembly():
    """The controller of the whole row."""
    xy = np.vstack([p[:2] + ROTOR for p in SLOTS])
    J = np.diag([6e-5, 9e-4, 9e-4])
    return Controller(load(["--realism", "ideal"]), xy, np.tile(YAW_SIGN * 0.025, 3), 0.09, J, 0.15, 2.5, 1 / 240)


def modules(*messages):
    """The same, divided among its modules."""
    return assembly().split(4, 1.0, SLOTS, UPRIGHT, *messages)


def flying(pos, vel, R, w):
    """(pos, vel, R, w) of each module when the row flies as one rigid body."""
    arms = SLOTS @ R.T
    return pos + arms, vel + np.cross(R @ w, arms), np.tile(R, (3, 1, 1)), np.tile(w, (3, 1))


SETPOINT = (np.array([0, 0, 1.0]), 0.0, np.zeros(3), np.zeros(3))                       # position, yaw, velocity, acceleration


def test_every_module_sees_the_same_assembly_and_the_shares_add_up():
    """Tilted, moving and turning: each module works out the assembly's state from its own pose, so the shares together
    command what the assembly's controller would (as long as no rotor is at a limit)."""
    R = Rotation.from_euler("xyz", [0.02, -0.01, 0.03]).as_matrix()
    state = np.array([0.01, -0.02, 1.01]), np.array([0.03, 0.01, -0.02]), R, np.array([0.05, -0.04, 0.02])
    states = flying(*state)
    thrust = modules()(*states, *SETPOINT)
    np.testing.assert_allclose(thrust.ravel(), assembly()(*state, *SETPOINT[:2])[0], rtol=1e-9)


def test_decentralised_has_no_neighbour_influence():
    states = flying(np.array([0, 0, 1.0]), np.zeros(3), np.eye(3), np.zeros(3))
    changed = copy.deepcopy(states)
    changed[0][1, 2] += 0.02
    fly = lambda states, *messages: modules(*messages)(*states, *SETPOINT)
    a, b = fly(states), fly(changed)
    np.testing.assert_array_equal(a[[0, 2]], b[[0, 2]])
    assert not np.allclose(a[1], b[1])
    # In distributed mode the same disturbance reaches precisely the adjacent node.
    edge = np.array([[0, 1]]), 4.0, 2.0
    c, d = fly(states, *edge), fly(changed, *edge)
    assert not np.allclose(c[0], d[0])
    np.testing.assert_array_equal(c[2], d[2])


def test_a_module_keeps_the_trim_it_learnt():
    """The attitude integrals of modules flying alone become fixed rotor thrusts with the same torque and no net lift."""
    solo = Controller.stack([Controller(load([]), ROTOR, YAW_SIGN * 0.025, 0.03, np.diag([2e-5, 3e-5, 4e-5]), 0.15, 4.0, 1 / 480) for _ in range(3)])
    solo.iR[:] = np.random.default_rng(1).normal(size=(3, 3)) * 0.01
    trim = solo.attitude_trim()
    torque = np.column_stack([trim @ ROTOR[:, 1], -trim @ ROTOR[:, 0], trim @ (YAW_SIGN * 0.025)])
    np.testing.assert_allclose(torque, -(solo.law["KiR"] * solo.iR) * [2e-5, 3e-5, 4e-5], atol=1e-15)
    np.testing.assert_allclose(trim.sum(1), 0, atol=1e-15)
    parts = modules()
    level = flying(np.array([0, 0, 1.0]), np.zeros(3), np.eye(3), np.zeros(3))
    before = parts(*level, *SETPOINT).copy()
    parts.trim[:] = trim
    np.testing.assert_allclose(parts(*level, *SETPOINT) - before, trim, atol=1e-12)


@pytest.mark.parametrize("controller", ["decentralised", "distributed"])
def test_local_control_follows_a_fast_circle(controller, tmp_path):
    """A 6 s lap tilts the 3 x 3 grid by 25 deg. Modules that held their own level slot with their own gains strayed
    69 cm; the shares trail by 15 cm, and centralised control by 8."""
    out = tmp_path / "s.json"
    code = run(load(["--scenario", "scenarios/box/3x3.yaml", "--realism", "ideal", "--sim", "mujoco", "--circle", "true",
                     "--laps", "1", "--lap_t", "6", "--rise_t", "2", "--check_circle_cm", "20",
                     "--controller", controller, "--print_every", "0", "--layers", "none", "--summary_json", str(out)]))
    assert code == 0 and json.loads(out.read_text())["missions"][0]["log"]["circle"]["err_cm"] < 20


@wp.kernel
def corrections(pair: wp.array(dtype=wp.vec2i), first: wp.array(dtype=int), grip: wp.array(dtype=wp.vec2i), off: wp.array(dtype=wp.vec3d),
                drift: wp.array(dtype=wp.vec3d), out: wp.array(dtype=wp.vec3d)):
    i = wp.tid()
    out[i] = pull_together(i, pair, first, grip, off, drift, wp.float64(4.0), wp.float64(2.0), 3)


def test_messages_push_nobody_on_the_whole():
    """One module with three neighbours that have one each: the corrections still sum to zero."""
    rng, out = np.random.default_rng(21), wp.zeros(4, dtype=wp.vec3d)
    off, drift = (wp.array(rng.normal(size=(4, 3)), dtype=wp.vec3d) for _ in range(2))
    pair = np.array([[0, 1], [0, 2], [0, 3]])
    first, grip = grips(pair, 4)
    wp.launch(corrections, 4, [wp.array(pair, dtype=wp.vec2i), wp.array(first, dtype=int), wp.array(grip, dtype=wp.vec2i), off, drift, out], device="cpu")
    assert np.abs(out.numpy()).max() > 0.1
    np.testing.assert_allclose(out.numpy().sum(0), 0, atol=1e-14)


def test_a_batch_changes_nothing():
    """200 modules in one call command what each would alone, integrals included."""
    rng = np.random.default_rng(3)
    cfg, n = load([]), 200
    one = lambda: Controller(cfg, ROTOR, YAW_SIGN * 0.025, 0.03, np.eye(3) * 2e-5, 0.15, 4.0, 1 / 480)
    alone, batch = [one() for _ in range(n)], Controller.stack([one() for _ in range(n)])
    for _ in range(5):
        state = (rng.normal(size=(n, 3)) * 0.1, rng.normal(size=(n, 3)) * 0.1,
                 Rotation.from_rotvec(rng.normal(size=(n, 3)) * 0.1).as_matrix(), rng.normal(size=(n, 3)) * 0.1)
        together = batch(*state, np.zeros(3), 0.0)
        np.testing.assert_array_equal(together, np.vstack([c(*(x[i] for x in state), np.zeros(3), 0.0)
                                                           for i, c in enumerate(alone)]))
    np.testing.assert_array_equal(batch.i_err, np.vstack([c.i_err for c in alone]))
    assert np.abs(batch.iR).max() > 0

