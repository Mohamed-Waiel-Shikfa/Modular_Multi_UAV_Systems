"""Replaying recorded flights (evidence/recordings.py, evidence/prediction.py, tasks/real_flights.py), on flights that
the simulator made itself: the recordings are not in the repository."""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from modular_uav import sims
from modular_uav.config import load
from modular_uav.evidence import prediction, recordings

SCENARIO = ["--scenario", "scenarios/realism/real_flights.yaml"]
RPM = np.pi / 30                       # rad/s per RPM
ENGINES = [pytest.param(e, marks=pytest.mark.skipif(sims.missing(e) is not None, reason=f"no {e}"))
           for e in ("mujoco", "pybullet")]


@pytest.fixture(scope="module")
def cfg():
    """The scenario's drone without the rotors' own inertia: the jump of a held rotor speed just before a window starts
    is not in a recording."""
    return load([*SCENARIO, "--actuator_effects", "none"])


# ------------------------------------------------------------------ starting in the middle of a flight
@pytest.mark.parametrize("engine", ENGINES)
def test_a_module_can_be_placed_in_any_state(engine):
    """Position, velocity, attitude, turn rate and rotor speed: all are there, and the flight goes on from them."""
    cfg = load([*SCENARIO, "--sim", engine, "--actuator_effects", "motor_lag"])
    sim = sims.make(cfg, [[0, 0, 1.0], [6, 0, 1.0]])
    pos, vel = np.array([[0.1, 0.2, 2.0], [6, 1, 3]]), np.array([[1.0, -2, 0.5], [0, 0, 1]])
    R, w = Rotation.from_euler("xyz", [[0.4, -0.3, 1.0], [0, 0.2, 0]]).as_matrix(), np.array([[0.5, -1, 2], [3, 0, 0]])
    speed = np.array([[15000.0, 16000, 17000, 18000]] * 2)
    sim.place(pos, vel, R, w, speed)
    for is_, should in zip(sim.true_states(), (pos, vel, R, w)):
        assert np.allclose(is_, should, atol=1e-9)
    sim.step(speed)
    assert np.allclose(sim.result.rpm, speed, rtol=1e-6)                 # no spinning up from rest
    assert np.allclose(sim.true_states()[0], pos + 0.01 * vel, atol=2e-3)
    turned = Rotation.from_matrix(R) * Rotation.from_rotvec(0.01 * w)
    assert (turned.inv() * Rotation.from_matrix(sim.true_states()[2])).magnitude().max() < 0.02
    sim.close()


# ------------------------------------------------------------------ a recording made by the simulator
def make_flight(cfg, n=160, name="made here"):
    """One drone that shakes at about 5 Hz and drifts: rotor speeds around hover, sampled at 100 Hz like the benchmark."""
    hover = np.sqrt(cfg.drone_mass * 9.81 / (4 * cfg.rotor_kf))
    t = np.arange(n) * 0.01
    rpm = hover * (1 + 0.02 * np.sin(np.outer(t, [31, 43, 37, 29]) + [0, 1, 2, 3]))
    f = recordings.Flight(name, t, *(np.zeros((n, k)) for k in (3, 3, 4, 3, 3)), speed=rpm * RPM)
    sim = sims.make(cfg, [[0, 0, 1.5]])
    sim.place([[0, 0, 1.5]], [[1.0, 0.5, 0]], np.eye(3)[None], [[0.2, -0.1, 0.3]], rpm[:1])
    for k in range(n):
        f.pos[k], f.vel[k], R, f.w[k] = sim.true_state(0)
        f.quat[k] = Rotation.from_matrix(R).as_quat()
        sim.step(rpm[k:k + 1])
        f.acc[k] = R.T @ sim.result.wrench[0, :3] / cfg.drone_mass
    sim.close()
    return f


@pytest.fixture(scope="module")
def flight(cfg):
    return make_flight(cfg)


def drone(cfg, **changes):
    out = copy.copy(cfg)
    for k, v in changes.items():
        setattr(out, k, v)
    return out


@pytest.mark.parametrize("engine", ENGINES)
def test_a_flight_made_by_the_simulator_is_predicted(cfg, flight, engine):
    """Every window starts from the recorded state and gets the recorded inputs: only the engines' integrators differ."""
    guess = prediction.predict(drone(cfg, sim=engine), flight, horizon=50, stride=7)
    e = prediction.errors([flight], [guess])
    assert {k: v.shape for k, v in e.items()} == dict.fromkeys(("position", "velocity", "attitude", "rate"), (50,))
    assert max(v.max() for v in e.values()) < (1e-6 if engine == "mujoco" else 0.02)


def test_a_wrong_drone_is_seen(cfg, flight):
    """10 % too heavy: the vertical acceleration is off by 0.9 m/s^2, so after 0.5 s the speed is off by 0.45 m/s, less
    what the rotors gain by sinking into the air."""
    e = prediction.errors([flight], [prediction.predict(drone(cfg, drone_mass=1.1 * cfg.drone_mass), flight, 50, 20)])
    off = 0.5 * 9.81 * (1 - 1 / 1.1)
    assert 0.8 * off < e["velocity"][-1] < off and 0.2 * off < e["position"][-1] < 0.25 * off


def test_with_the_attitude_given_only_forces_count(cfg, flight):
    """A drone that turns twice as easily: useless alone, right with the recorded attitude."""
    light = drone(cfg, drone_inertia=[x / 2 for x in cfg.drone_inertia])
    assert prediction.errors([flight], [prediction.predict(light, flight, 50, 20)])["attitude"][-1] > 0.05
    e = prediction.errors([flight], [prediction.predict(light, flight, 50, 20, attitude="recorded")])
    assert e["velocity"][-1] < 0.02 and e["attitude"][-1] < 1e-6


def test_a_held_turn_rate_is_the_benchmarks_simplification(cfg, flight):
    guess = prediction.predict(cfg, flight, 50, 20, attitude="held")
    s = guess["start"]
    turned = Rotation.from_quat(flight.quat[s]) * Rotation.from_rotvec(0.5 * flight.w[s])
    assert np.allclose(guess["rate"][:, -1], flight.w[s])
    assert (turned.inv() * Rotation.from_quat(guess["attitude"][:, -1])).magnitude().max() < 1e-9


def test_motor_commands_become_rotor_speeds(cfg, flight):
    """A constant command of 60 % at 3.8 V: the rotors settle at the speed whose thrust is the drone file's curve there."""
    n, c = len(flight.t), cfg.motor_thrust_coeffs
    asked = copy.copy(flight)
    asked.duty, asked.battery = np.full((n, 4), 0.6), np.full(n, 3.8)
    want = np.sqrt(sum(c[k] * (0.6 * 3.8) ** k for k in range(4)) / cfg.rotor_kf)
    lagging = drone(cfg, actuator_effects=["motor_lag"])
    guess = prediction.predict(lagging, asked, 50, 40, attitude="recorded", commands=True)
    start = flight.speed[guess["start"]] / RPM
    share = (guess["rpm"] - want) / (start - want)[:, None]                 # of the way still to go
    assert share[:, 5].mean() == pytest.approx(np.exp(-0.06 / cfg.motor_tau_rise), rel=0.1)
    assert abs(share[:, -1]).max() < 1e-3


# ------------------------------------------------------------------ references and errors
def test_nothing_changes_is_the_reference_to_beat(flight):
    """The benchmark's naive predictor, by hand."""
    e = prediction.errors([flight], [prediction.unchanged(flight, 50)])
    assert e["position"][9] == pytest.approx(np.linalg.norm(flight.pos[10:-40] - flight.pos[:-50], axis=1).mean())
    turn = Rotation.from_quat(flight.quat[:-50]).inv() * Rotation.from_quat(flight.quat[50:])
    assert e["attitude"][49] == pytest.approx(turn.magnitude().mean())


def test_errors_as_the_paper_takes_them(flight):
    """The benchmark stacks its runs before it shifts the truth, so windows at the end of a run meet the next one."""
    runs = [flight, flight]
    paper = prediction.errors(runs, [prediction.unchanged(f, 50) for f in runs], stacked=True)
    x, h = flight.pos, 50
    first, truth = np.vstack([x[:-h]] * 2), np.vstack([x[1:1 - h]] * 2)
    assert paper["position"][h - 1] == pytest.approx(np.linalg.norm(truth[h - 1:] - first[:1 - h], axis=1).mean())


def test_the_floor_is_zero_for_consistent_signals(flight):
    """Integrating the recorded accelerometer and gyro leads back to the recorded motion when the recording is perfect."""
    e = prediction.errors([flight], [prediction.from_sensors(flight, 50)])
    assert e["velocity"][-1] < 0.01 and e["attitude"][-1] < 0.002 and e["position"][-1] < 0.01


# ------------------------------------------------------------------ what a flight says about the drone
def test_the_motor_order_is_found_in_the_flight(flight):
    """The rotors that push a side up make it rise: of the 24 orders only the true one explains every axis."""
    order, share = prediction.motor_orders([flight])[0]
    assert order == (0, 1, 2, 3) and share > 0.9
    swapped = copy.copy(flight)
    swapped.speed = flight.speed[:, [1, 0, 3, 2]]
    assert prediction.motor_orders([swapped])[0][0] == (1, 0, 3, 2)


def test_the_fit_finds_the_constants_that_made_the_flight(cfg, flight):
    found = prediction.fit(cfg, [flight])
    assert found["rotor_kf"] == pytest.approx(cfg.rotor_kf, rel=0.02, abs=0)
    assert found["aero_rotor_drag_kd"] == pytest.approx(cfg.aero_rotor_drag_kd, rel=0.1, abs=0)     # the frame adds its own
    assert found["drone_inertia"] == pytest.approx(cfg.drone_inertia, rel=0.05, abs=0)
    assert abs(found["aero_flap_k"]) < 1e-8


# ------------------------------------------------------------------ the recordings
def test_a_downloaded_file_is_checked(tmp_path, monkeypatch):
    """Files come from a fixed commit and must match its checksum; a broken download is tried again, then refused."""
    good, calls = b"t,x\n0,1\n", []
    pointer = f"version 1\noid sha256:{hashlib.sha256(good).hexdigest()}\nsize {len(good)}\n".encode()

    def get(url):
        calls.append(url)
        return pointer if "raw.githubusercontent" in url else good if len(calls) > 2 else good[:4]
    monkeypatch.setattr(recordings, "_get", get)
    monkeypatch.setattr(recordings.time, "sleep", lambda s: None)
    path = recordings.fetch("abc123", "a.csv", tmp_path)
    assert path.read_bytes() == good and len(calls) == 3 and all("abc123" in u for u in calls)
    assert recordings.fetch("abc123", "a.csv", tmp_path) == path and len(calls) == 3                  # kept
    monkeypatch.setattr(recordings, "_get", lambda url: pointer if "raw." in url else b"broken")
    with pytest.raises(OSError, match="b.csv"):
        recordings.fetch("abc123", "b.csv", tmp_path)


def test_recordings_never_enter_the_repository(cfg):
    assert Path(cfg.flights_folder).parts[0] == "results"
    assert "/results/" in Path(".gitignore").read_text()


# ------------------------------------------------------------------ the task
def test_the_task_scores_every_case_and_writes_its_report(tmp_path, monkeypatch, flight):
    """The scenario's own cases, on made-up flights: every one is there, and the drone that made the flights is right."""
    from modular_uav.tasks import real_flights
    n = len(flight.t)
    flight = copy.copy(flight)
    flight.duty, flight.battery = np.full((n, 4), 0.6), np.full(n, 3.8)
    monkeypatch.setattr(recordings, "benchmark", lambda name, folder, raw=False: flight)
    cfg = load([*SCENARIO, "--engines", "mujoco", "--ensemble_workers", "1", "--output_folder", str(tmp_path)])
    assert real_flights.run(cfg) == 0
    out = json.loads((tmp_path / "real_flights.json").read_text())
    names = [c["name"] for c in real_flights.cases(cfg)]
    assert [r["name"] for r in out["cases"]] == names and "as it is" in names
    assert out["cases"][0]["errors"]["position"][-1] < 0.01 < 0.05 < out["cases"][1]["errors"]["position"][-1]
    text = (tmp_path / "real_flights.md").read_text()
    assert all(name in text for name in names) and "Physics" in text
    assert (tmp_path / "real_flights.png").stat().st_size > 10_000
