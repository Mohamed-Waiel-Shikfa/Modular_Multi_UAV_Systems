"""Realism layer contract (Task 1): seeds, frames, rotor order, state vs truth.

The stub layers (ideal actuators, thrust = kf omega^2) must produce exactly upstream's base-physics
wrench, which pins frames, the backend rotor order and the reaction-torque signs for every later layer.
"""
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from modular_uav.config.loader import load
from modular_uav.utils.rng import Rng

ROOT = Path(__file__).resolve().parents[1]


def make_sim(sim, *extra):
    from modular_uav import sims
    cfg = load(["--scenario", "scenarios/hover/tetra.yaml", "--sim", sim, *extra])
    starts = np.array([[0.0, 0.0, 0.5], [0.3, 0.1, 0.6]])
    return sims.make(cfg, starts), cfg


def test_streams_independent():
    a = Rng(7).stream("imu").normal(size=5)
    r = Rng(7)
    r.stream("motors").normal(size=100)       # another stream used first must not matter
    assert np.array_equal(a, r.stream("imu").normal(size=5))
    assert not np.array_equal(a, Rng(8).stream("imu").normal(size=5))
    assert not np.array_equal(a, Rng(7).stream("gyro").normal(size=5))


def run_log(tmp, *extra):
    out = Path(tmp)
    out.mkdir(parents=True, exist_ok=True)
    r = subprocess.run([sys.executable, "simulate.py", "--scenario", "scenarios/hover/tetra.yaml", "--sim", "mujoco",
                        "--save_log", "true", "--log_rate", "48", "--output_folder", str(out), *extra],
                       cwd=ROOT, capture_output=True, text=True, timeout=600)
    (log,) = out.glob("save-flight-*.npy")
    with np.load(log) as d:
        return d["states"], r.stdout


def test_seed_reproducible(tmp_path):
    a, _ = run_log(tmp_path / "a", "--seed", "3")
    b, _ = run_log(tmp_path / "b", "--seed", "3")
    assert np.array_equal(a, b)


def test_seed_null_logged(tmp_path):
    _, out = run_log(tmp_path / "a", "--seed", "null")
    assert "realism seed:" in out


@pytest.mark.parametrize("sim", ["mujoco", "pybullet"])
@pytest.mark.parametrize("actuators", [["--actuators", "ideal"],
                                       ["--actuators", "crazyflie", "--actuator_effects", "battery"]])
def test_stub_wrench_matches_upstream_base_physics(sim, actuators):
    # actuators ideal, or the Crazyflie model with every effect but the battery off (physics/actuators.py; the
    # firmware's battery compensation holds the thrust): the steady thrust is exactly the commanded one
    s, cfg = make_sim(sim, "--aero", "none", "--wind", "off", *actuators)
    e, rl = s.env, s.realism
    rng = np.random.default_rng(0)
    # tilt both modules, then compare with upstream's own base physics on the same state
    for i in range(2):
        s.set_attitude(i, Rotation.from_euler("xyz", rng.uniform(-0.5, 0.5, 3)).as_matrix())
    e._updateAndStoreKinematicInformation()
    rpm = rng.uniform(10000, 20000, (2, 4))
    kin = rl.truth(*e._truth(), e._physics_dt)
    ours = rl.prepare(rpm, kin, e._physics_dt)
    if sim == "mujoco":
        import mujoco
        from multi_drone_mujoco.envs import base_aviary
        for i in range(2):
            e.data.xfrc_applied[:] = 0
            base_aviary.BaseAviary._physics(e, rpm[i], i)
            assert np.allclose(e.data.xfrc_applied[e._body_ids[i]], ours[i], rtol=1e-9, atol=1e-12)
    else:
        import pybullet as p
        from gym_pybullet_drones.envs.BaseAviary import BaseAviary
        sid = p.saveState(physicsClientId=e.CLIENT)
        for i in range(2):
            BaseAviary._physics(e, rpm[i], i)
        p.stepSimulation(physicsClientId=e.CLIENT)
        up = [p.getBaseVelocity(int(b), physicsClientId=e.CLIENT) for b in e.DRONE_IDS]
        p.restoreState(sid, physicsClientId=e.CLIENT)
        for i in range(2):
            e._apply_realism_wrench(i, ours[i])
        p.stepSimulation(physicsClientId=e.CLIENT)
        mine = [p.getBaseVelocity(int(b), physicsClientId=e.CLIENT) for b in e.DRONE_IDS]
        for (vu, wu), (vm, wm) in zip(up, mine):
            assert np.allclose(vu, vm, atol=1e-9) and np.allclose(wu, wm, atol=1e-9)
    s.close()


@pytest.mark.parametrize("sim", ["mujoco", "pybullet"])
def test_state_is_estimate_true_state_is_truth(sim):
    s, _ = make_sim(sim)
    sentinel = (np.full(3, 7.0), np.zeros(3), np.eye(3), np.zeros(3))
    s.realism.estimator.state = lambda i: sentinel
    assert s.state(0) is sentinel
    pos, *_ = s.true_state(1)
    assert np.allclose(pos, [0.3, 0.1, 0.6], atol=1e-6)
    s.close()


def test_ideal_has_no_realism_layer():
    s, cfg = make_sim("mujoco", "--realism", "ideal")
    assert s.realism is None and cfg.freq == 240
    s.close()


def test_physics_hz_must_be_multiple_of_freq():
    with pytest.raises(SystemExit):
        load(["--scenario", "scenarios/hover/tetra.yaml", "--physics_hz", "1000"])
