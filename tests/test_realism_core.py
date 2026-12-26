"""Realism layer contract (Task 1): seeds, frames, rotor order, state vs truth.

With ideal actuators the substep layer must produce exactly the ideal-rotor wrench of sims/base.py,
which pins frames, the backend rotor order and the reaction-torque signs for every later layer.
"""
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from modular_uav.config.loader import load
from modular_uav.models.drone import YAW_SIGN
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
    subprocess.run([sys.executable, "simulate.py", "--scenario", "scenarios/hover/tetra.yaml", "--sim", "mujoco",
                        "--hover_duration", "2", "--save_log", "true", "--log_rate", "48", "--output_folder", str(out),
                        *extra],
                       cwd=ROOT, capture_output=True, text=True, timeout=600)
    (log,) = out.glob("save-flight-*.npy")
    with np.load(log) as d:
        return d["states"]


def test_seed_reproducible(tmp_path):
    a = run_log(tmp_path / "a", "--seed", "3")
    b = run_log(tmp_path / "b", "--seed", "3")
    assert np.array_equal(a, b)


def test_seed_null_logged(capsys):
    make_sim("mujoco", "--seed", "null")[0].close()
    assert "realism seed:" in capsys.readouterr().out


@pytest.mark.parametrize("sim", ["mujoco", "pybullet"])
@pytest.mark.parametrize("actuators", [["--actuators", "ideal"],
                                       ["--actuators", "crazyflie", "--actuator_effects", "battery"]])
def test_substep_wrench_matches_ideal_rotors(sim, actuators):
    # actuators ideal, or the Crazyflie model with every effect but the battery off (physics/actuators.py; the
    # firmware's battery compensation holds the thrust): the steady thrust is exactly the commanded one
    s, cfg = make_sim(sim, "--aero", "none", "--wind", "off", "--structure", "rigid", *actuators)
    rng = np.random.default_rng(0)
    for i in range(2):
        s.set_attitude(i, Rotation.from_euler("xyz", rng.uniform(-0.5, 0.5, 3)).as_matrix())
    rpm = rng.uniform(10000, 20000, (2, 4))
    s._refresh()
    R, kf, km = s.R.copy(), s.drone(0).KF, s.drone(0).KM
    s.physics.rpm.numpy()[:] = rpm
    s.physics.bodies.q.numpy()[:] = s.quat
    s.physics.work()
    x, y = s.drone(0).ROTORS.T
    T = kf * rpm ** 2
    torque = np.column_stack([T @ y, -T @ x, km * rpm ** 2 @ YAW_SIGN])                          # body frame
    expected = np.hstack([R[:, :, 2] * T.sum(1, keepdims=True), np.einsum("nij,nj->ni", R, torque)])
    assert np.allclose(s.result.wrench, expected, rtol=1e-9, atol=1e-12)
    s.close()


@pytest.mark.parametrize("sim", ["mujoco", "pybullet"])
def test_wrench_convention(sim):
    """More thrust at +y rolls about +x, more at +x pitches about -y; the engine turns that wrench into motion."""
    s, _ = make_sim(sim, "--realism", "ideal", "--aero", "none")
    x, y = s.drone(0).ROTORS.T
    rpm = np.vstack([15000 + 500 * np.sign(y), 15000 + 500 * np.sign(x)])
    s.step(rpm)
    W = s.result.wrench
    assert W[0, 3] > 0 and abs(W[0, 4]) < 1e-12 and W[1, 4] < 0 and abs(W[1, 3]) < 1e-12
    d = s.drone(0)
    expected = np.column_stack([W[:, 3:] / np.diag(d.J) * s.physics_dt])
    assert np.allclose(s.true_states()[3], expected, rtol=1e-3, atol=1e-6)
    assert np.allclose(s.true_states()[1][:, 2], (W[:, 2] / d.M - d.G) * s.physics_dt, rtol=1e-3)
    s.close()


@pytest.mark.parametrize("sim", ["mujoco", "pybullet"])
def test_state_is_estimate_true_state_is_truth(sim):
    s, _ = make_sim(sim)
    s.physics.belief.pos.numpy()[0] = 7.0
    assert (s.state(0)[0] == 7.0).all() and (s.states([1, 0])[0][1] == 7.0).all()
    pos, *_ = s.true_state(1)
    assert np.allclose(pos, [0.3, 0.1, 0.6], atol=1e-6)
    s.close()


def test_physics_hz_must_be_multiple_of_freq():
    with pytest.raises(SystemExit):
        load(["--scenario", "scenarios/hover/tetra.yaml", "--physics_hz", "1000"])
