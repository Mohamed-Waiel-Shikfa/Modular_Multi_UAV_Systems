"""One mission from take-off to docking: where the targets go, and what that asks of the rotors."""
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from modular_uav import sims
from modular_uav.config import load
from modular_uav.dock.mission import Judge, Mission, Motion, hover_point
from modular_uav.physics.result import NotFinite
from modular_uav.utils.flight_log import FlightLog


def test_approach_targets_start_and_stop_at_rest():
    m = Mission(load(["--scenario", "scenarios/tetra/4.yaml"]))
    c, dt = m.cfg, 1e-3
    slots = m.p + [0, 0, c.meet_z]
    assert np.allclose(m.approach_targets(0.0), np.column_stack([m.ground, m.z0]))
    assert np.allclose(m.approach_targets(c.rise_t + c.close_t), slots)
    assert np.allclose(m.approach_targets(1e3), slots)
    speed = lambda t: np.linalg.norm(m.approach_targets(t + dt) - m.approach_targets(t), axis=1).max() / dt  # noqa: E731
    for t in (0.0, c.rise_t, c.rise_t + c.close_t - dt):
        assert speed(t) < 1e-3                                                     # m/s
    assert speed(c.rise_t / 2) > 0.3


def test_a_tall_structure_docks_higher_unless_a_height_is_set():
    """A pyramid of four M1200 is more than 7 m tall. At 1 m, as high as Crazyflies dock, its lower cages would be in the ground."""
    tall, small = (["--scenario", "scenarios/tetra/4.yaml", "--failure", "true", *more] for more in (["--drone", "t_drones_m1200"], []))
    m = Mission(load(tall))
    assert m.cfg.meet_z == m.cfg.fail_z == m.cfg.land_slow_below == pytest.approx(m.rest_z + m.cfg.stage_clearance, abs=0.01) and m.rest_z > 1.8
    lowest = min(m.approach_targets(1e3)[i, 2] - m.mtypes[k].bottom for i, k in enumerate(m.kinds))
    assert lowest == pytest.approx(m.cfg.stage_clearance, abs=0.01)
    assert Mission(load([*tall, "--meet_z", "3"])).cfg.meet_z == 3 and Mission(load(small)).cfg.meet_z == 1
    with pytest.raises(SystemExit, match="meet_z: 1.5 m is too low"):
        Mission(load([*tall, "--meet_z", "1.5"]))
    hover = lambda *more: hover_point(load(["--task", "hover", "--cage", "dodeca", *more]))[2]                             # noqa: E731
    assert hover() == 1 and hover("--drone", "t_drones_m1200") > 1.5


def test_commands_have_no_step_at_the_end_of_the_rise():
    """The climb target used to stop within one tick, and the motor-lag compensation turned that into a dip of 8700 RPM."""
    c = load(["--scenario", "scenarios/box/pair.yaml", "--sim", "mujoco", "--rise_t", "1", "--print_every", "0"])
    m = Mission(c)
    sim = sims.make(c, m.starts(), m.welds, list(m.yaws), m.mtypes, m.kinds, m.no_contact)
    m.attach(sim, 0, 0)
    command = []
    for k in range(int(1.1 * c.freq)):
        rpm, _ = m.step(k)
        command.append(rpm.mean())
        sim.step(rpm)
    sim.close()
    end = int(c.rise_t * c.freq)
    assert np.abs(np.diff(command[end - 5:end + 5])).max() < 200                    # RPM per tick


def test_a_failure_counts_when_the_modules_lose_thrust():
    """Not when the assembly tilts or drops: a mild failure is felt by nobody, and still happened."""
    from modular_uav.dock.checks import evaluate
    from modular_uav.dock.world import run_world
    c = load(["--scenario", "scenarios/box/pair.yaml", "--sim", "mujoco", "--realism", "ideal", "--failure", "true",
              "--fail_modules", "0", "1", "--outage", "0.95", "--layers", "none", "--print_every", "0"])
    code, (m,) = run_world(c)
    log = m.log["failure"]
    assert code == 0 and np.isclose(log["kept"], 0.95)
    assert log["max_tilt"] < 1.5 and log["drop"] < 0.05              # below what used to count as a failure
    happened = next(name for name in evaluate(c, m.log, 2, m.mask, 0.0) if name.startswith("the failure happened"))
    m.log["failure"] = {**log, "kept": 0.99}                         # e.g. too short for the motors to slow down
    assert not evaluate(c, m.log, 2, m.mask, 0.0)[happened]


def bent(m, rng):
    """(m, rad) of every module, in assembly axes: a random way to bend that carries no momentum, like a vibration of the free structure."""
    J = np.array([m.mtypes[k].J for k in m.kinds])
    own = m.Q @ J @ m.Q.transpose(0, 2, 1)
    total = own.sum(0) + sum(a * (r @ r * np.eye(3) - np.outer(r, r)) for a, r in zip(m.m, m.p))
    d, t = rng.normal(size=(m.N, 3)) * 0.1, rng.normal(size=(m.N, 3))
    d = d - m.m @ d / m.m.sum()
    a = np.linalg.solve(total, (m.m[:, None] * np.cross(m.p, d)).sum(0) + np.einsum("nij,nj->i", own, t))
    return d - np.cross(a, m.p), t - a


def test_a_structure_that_bends_does_not_turn_as_a_whole():
    """`whole` sees neither an angle nor a rate in a vibration, `first` and `mean` see both. Without bending, all three see the same."""
    m = Mission(load(["--scenario", "scenarios/dodeca/tetradeca.yaml"]))
    rng, turn, w = np.random.default_rng(0), Rotation.from_rotvec([0.2, -0.1, 0.9]).as_matrix(), np.array([0.3, -0.2, 0.5])
    m.p_d = np.zeros(3)
    for size in (0.0, 1e-3):
        (d, t), (dd, dt) = bent(m, rng), bent(m, rng)
        p, Q = m.p + size * d, Rotation.from_rotvec(size * t).as_matrix() @ m.Q
        states = (p @ turn.T + [1.0, 2.0, 3.0], (np.cross(w, p) + size * dd) @ turn.T + [0.1, 0.0, -0.2], turn @ Q,
                  np.einsum("nji,nj->ni", Q, w + size * dt))
        for view in ("first", "mean", "whole"):
            seen = m._motion(states, view)
            off = max(np.abs(turn.T @ seen.R - np.eye(3)).max(), np.abs(seen.w - w).max())
            assert off < 1e-9 if size == 0 else off < 5e-6 if view == "whole" else off > 1e-4


def test_the_controller_sees_neither_a_vibration_nor_a_module_that_is_wrong_about_its_place():
    def tilts(view, d, t, swing):
        """rad, what the controller takes for a turn of a structure that stands still, over two seconds."""
        m = Mission(load(["--scenario", "scenarios/box/3x3.yaml", "--assembly_rate", view]))
        m.p_d, out = np.zeros(3), []
        for k in range(2 * m.cfg.freq):
            a, b = swing(k / m.cfg.freq)
            out.append(m._seen((m.p + a * d, b * d, Rotation.from_rotvec(a * t).as_matrix() @ m.Q, np.einsum("nji,nj->ni", m.Q, b * t))).R)
        return np.linalg.norm(Rotation.from_matrix(np.array(out)).as_rotvec(), axis=1)

    m, hz = Mission(load(["--scenario", "scenarios/box/3x3.yaml"])), 2 * np.pi * 12
    shape = [1e-2 * x for x in bent(m, np.random.default_rng(1))]
    shake = {view: tilts(view, *shape, lambda t: (np.sin(hz * t), hz * np.cos(hz * t)))[m.cfg.freq:].max() for view in ("mean", "whole")}
    assert shake["whole"] < 0.1 * shake["mean"]
    lost = np.zeros((m.N, 3))
    lost[0, 2] = 0.03                                            # m, the first module believes that it is 3 cm higher
    fooled = tilts("whole", lost, np.zeros((m.N, 3)), lambda t: (1.0, 0.0))
    assert fooled[0] > np.radians(1) and fooled[m.cfg.freq:].max() < 0.01 * fooled[0]


@pytest.mark.parametrize("off, verdict, when", [
    (lambda t: 0.5, "held", 3),                                                    # good from the start
    (lambda t: 1.5, "no better", 3),                                               # not good enough, and it stays like that
    (lambda t: 8 * np.exp(-t), "held", 5.3),                                       # good after 2.1 s, and it stays like that
    (lambda t: 8 * np.exp(-t / 20), "held", 44.8),                                 # slow, but always better
    (lambda t: 1.2 + 8 * np.exp(-t), "no better", 8.2),                            # it settles just outside
    (lambda t: 3 + np.sin(2 * t), "no better", 3.8),                               # it swings on and on
    (lambda t: 0.1 * np.exp(t), "no better", 3),                                   # it grows out of bounds: 1 after 2.3 s
    (lambda t: 0.2 if t < 2 else 1.5, "no better", 3)])
def test_a_phase_ends_when_it_has_held_or_stops_getting_better(off, verdict, when):
    judge = Judge(3.0)
    judge.start(10.0)
    t, said = next((k / 480, said) for k in range(24_000) if (said := judge(10 + k / 480, off(k / 480))))
    assert said == verdict and t == pytest.approx(when, abs=0.2)


def test_the_judge_does_not_mind_a_cage_that_rings():
    """The shape error of box/diamond swings around 0.7 of its limit, several times a second, with peaks above it."""
    judge = Judge(3.0)
    assert next(said for k in range(2000) if (said := judge(k / 480, 0.7 + 0.5 * np.sin(60 * k / 480), 0.1))) == "held"


def test_a_little_difference_moves_a_verdict_by_little():
    """So that two engines that agree on the flight also agree on its timing."""
    def ends(shift):
        judge = Judge(3.0)
        return next(k for k in range(24_000) if judge(k / 480, 8 * np.exp(-(k / 480 - shift)))) / 480
    assert abs(ends(0.01) - ends(0.0)) < 0.015


def test_the_judge_waits_as_long_as_the_structure_needs_to_settle():
    """Big modules are slower, and so is a structure with a slower controller."""
    from modular_uav.control.geometric import position_gains, settling_time
    c = load(["--scenario", "scenarios/box/pair.yaml"])
    usual = settling_time(*position_gains(c, c.pos_wn, 1.0))
    assert 2 < usual < 3
    assert np.isclose(settling_time(*position_gains(c, c.pos_wn, 4.0)), 2 * usual)                 # four times the size
    assert np.isclose(settling_time(*position_gains(c, c.pos_wn / 2, 1.0)), 2 * usual)


FALL = ["--scenario", "scenarios/box/pair.yaml", "--sim", "mujoco", "--realism", "ideal", "--print_every", "0", "--max_t", "60",
        "--rise_t", "1.5", "--close_t", "1",
        "--failure", "true", "--fail_modules", "0", "--outage", "0", "--outage_t", "0.8"]
ENDED = "flew to the end without being stopped"


def fly(tmp_path, *args):
    """(mission's summary, replay, all checks) of one flight."""
    from modular_uav.tasks import run
    c = load([*FALL, *args, "--layers", "core", "--output_folder", str(tmp_path), "--summary_json", str(tmp_path / "summary.json")])
    assert run(c) == 1
    summary, replay = (json.loads((tmp_path / f"{x}.json").read_text()) for x in ("summary", "replay"))
    return summary["missions"][0], replay, summary["checks"]


NEVER = ["--sensing", "onboard", "--snap_gap", "1e-6"]                          # closer than their sensors can bring them


def events(replay):
    return [(e["label"], e["t"]) for e in replay["events"] if e["label"] not in ("SNAP", "FAILURE")]


def test_modules_that_do_not_dock_fly_home_and_land(tmp_path, capsys):
    m, replay, checks = fly(tmp_path, *NEVER, "--failure", "false")
    gave_up, home = m["log"]["stopped"], m["log"]["home"]
    assert gave_up["reason"].startswith("stuck: did not dock, and no better for 1.7 s") and 4.6 < gave_up["t"] < 12
    assert home["landed"] == home["of"] == 2 and home["reason"] is None
    assert not checks["all 2 modules snapped within snap_gap (0.0001 cm)"] and checks[ENDED] is False
    assert events(replay) == [("NO SNAP", round(gave_up["t"], 4))]
    assert [p["phase"] for p in replay["phases"]] == ["APPROACH", "HOME"]
    frames = np.fromfile(tmp_path / "replay.bin", "<f4").reshape(replay["frames"], -1)
    first, last = (frames[k, 1:15].reshape(2, 7)[:, :3] for k in (0, -1))
    assert np.abs(first - last).max() < 0.05                                                    # m, each at its own start
    assert "landed where they started" in capsys.readouterr().out


def test_a_dodecahedron_that_lands_and_rolls_onto_a_face_is_home():
    """It cannot stand on the vertex below its rotors, so it rests at about 37 degrees."""
    from modular_uav.dock.world import run_world
    code, (m,) = run_world(load(["--scenario", "scenarios/dodeca/quad.yaml", "--sim", "mujoco", "--realism", "ideal", "--rise_t", "1.5",
                                 "--close_t", "1", *NEVER, "--layers", "none", "--print_every", "0"]))
    assert code == 1 and m.log["home"]["landed"] == 4 and m.log["home"]["reason"] is None


def test_a_crashed_structure_is_shown_before_the_run_ends_and_says_why(tmp_path, capsys):
    """It falls from 2.2 m, ends up on its back at 9 s, and used to lie there until max_t."""
    m, replay, checks = fly(tmp_path, "--fail_z", "2.2")
    gave_up, home = m["log"]["stopped"], m["log"]["home"]
    assert gave_up["reason"] == "crashed: upside down" and gave_up["phase"] == "RECOVER" and gave_up["t"] < 19
    assert home["landed"] == 0 and home["reason"] == "crashed: upside down"
    assert 2 < home["t"] - gave_up["t"] < 4                                                     # s, to see that it stays down
    assert checks[ENDED] is False
    assert events(replay) == [("GAVE UP", round(gave_up["t"], 4)), ("STOPPED", round(home["t"], 4))]
    out = capsys.readouterr().out
    assert out.count("GAVE UP: crashed: upside down") == out.count("STOPPED: crashed: upside down") == 1


def test_a_structure_that_falls_and_takes_off_again_flies_on():
    from modular_uav.dock.checks import evaluate
    from modular_uav.dock.world import run_world
    c = load([*FALL, "--fail_z", "1.6", "--layers", "none"])
    _, (m,) = run_world(c)
    assert m.log["recover"]["z_min"] < m.rest_z + 0.02 and "land" in m.log and "stopped" not in m.log
    assert ENDED not in evaluate(c, m.log, m.N, m.mask, m.rest_z)    # the summary of such a flight is what it was


def test_a_structure_that_makes_no_progress_flies_home_as_one():
    from modular_uav.dock.world import run_world
    c = load([*FALL, "--outage_t", "0.1", "--sensing", "onboard", "--recover_vel_tol", "1e-6", "--layers", "none"])  # nothing hovers that still
    code, (m,) = run_world(c)
    stopped, home = m.log["stopped"], m.log["home"]
    assert code == 1 and stopped["reason"] == "stuck: did not recover, and no better for 2.6 s" and stopped["phase"] == "RECOVER"
    assert home["landed"] == home["of"] == 2 and home["reason"] is None and m.phase == "HOME"
    t, phase, com, *_ = m.trace[-1]
    assert np.linalg.norm(com[:2]) < 0.05 and com[2] < m.rest_z + 0.02
    assert "land" not in m.log                                                             # home is not the mission's landing


def test_a_flight_that_blows_up_ends_there(tmp_path, capsys):
    """The published downwash model is singular at equal heights, so the first rounding that sets two modules apart ends the
    flight. MuJoCo used to put everything back on the ground, 314 times, while the mission's clock ran on."""
    m, replay, _ = fly(tmp_path, "--scenario", "scenarios/showcase/box3x3-upstream-downwash.yaml")
    stopped = m["log"]["stopped"]
    assert stopped["reason"] == "crashed: a position or force is not a number" and stopped["t"] < 1
    assert "home" not in m["log"] and events(replay) == [("STOPPED", round(stopped["t"], 4))]
    assert capsys.readouterr().out.count("STOPPED: crashed: a position or force is not a number") == 1


def test_a_flight_that_blows_up_on_the_way_home_keeps_its_first_reason():
    c = load([*FALL, "--layers", "none"])
    m = Mission(c)
    gave_up = m.log["stopped"] = dict(t=3.0, phase="HOVER", reason="crashed: upside down")
    m.phase = "HOME"
    FlightLog(c, m.N, c.freq, missions=[m]).stopped(960, NotFinite())
    assert m.log["stopped"] is gave_up
    assert m.log["home"] == {"t": 4.0, "landed": 0, "of": 2, "reason": "crashed: a position or force is not a number"}


def test_the_heading_is_held_once_a_structure_is_upright_again():
    """While it was left free, the twists of the rotors kept a structure turning at 0.12 rad/s, just above the limit for a recovery."""
    c = load([*FALL])
    m = Mission(c)
    sim = sims.make(c, m.starts(), m.welds, list(m.yaws), m.mtypes, m.kinds, m.no_contact)
    m.attach(sim, 0, 0)
    m.phase, held = "RECOVER", []
    for tilt, yaw in ((40, 10), (10, 20), (1, 30), (1, 40)):                               # deg
        R = (Rotation.from_euler("z", yaw, degrees=True) * Rotation.from_euler("y", tilt, degrees=True)).as_matrix()
        seen = Motion(m.p, m.p_d, np.ones(3), R, np.zeros(3), 0.0)                          # moving, so not stable yet
        m._recover(0.0, seen, seen)
        held.append(np.degrees(m.yaw_d))
    sim.close()
    assert held == pytest.approx([10, 20, 20, 20])


def test_a_module_that_is_thrown_away_ends_the_mission_before_docking_too():
    """The other one still flies home."""
    c = load([*FALL])
    m = Mission(c)
    sim = sims.make(c, m.starts(), m.welds, list(m.yaws), m.mtypes, m.kinds, m.no_contact)
    try:
        m.attach(sim, 0, 0)
        for k in range(240):
            sim.step(m.step(k)[0])
        assert "stopped" not in m.log
        real = sim.true_states
        sim.true_states = lambda ids=None: [x + ([[0, 0, 0], [60, 0, 0]] if n == 0 else 0) for n, x in enumerate(real(ids))]     # m
        while (out := m.step(k := k + 1)) is not None:
            assert (out[0][1] == 0).all()                                                       # its motors are off
            sim.step(out[0])
        assert m.log["stopped"] == {"t": 1.0, "phase": "APPROACH", "reason": "crashed: module 1 left the lab"}
        assert m.log["home"]["landed"] == 1 and m.log["home"]["reason"] == "module 1 left the lab"
    finally:
        sim.close()


@pytest.mark.parametrize("tilt, speed, reason", [(56, 0.01, "crashed: tipped over"), (56, 1.0, None), (70, 1.0, "crashed: tipped over"),
                                                 (5, 0.01, None)])
def test_a_structure_lies_on_its_side_when_it_is_tilted_and_still(tilt, speed, reason):
    """At 56 degrees it can still hold its height, in a tight turn. It cannot stand still."""
    from scipy.spatial.transform import Rotation

    from modular_uav.dock.mission import Motion
    m = Mission(load(FALL))
    m.phase, m.p_d = "CLIMB", np.array([0, 0, 1.0])
    R = Rotation.from_euler("x", tilt, degrees=True).as_matrix()
    now = Motion(m.p, np.array([0, 0, 0.3]), np.array([speed, 0, 0]), R, np.zeros(3), 0.7)
    assert m._down(0.9 * m.judge.patience, now) is None
    assert m._down(1.1 * m.judge.patience, now) == reason


def test_structures_flown_in_turn_take_off_one_after_the_other_and_land_together(tmp_path):
    from modular_uav.dock.world import run_world
    world = tmp_path / "world.yaml"
    world.write_text("task: dock\ninclude: [scenarios/box/pair.yaml, scenarios/triangle/face4.yaml]\ninclude_order: in_turn\n")
    code, (a, b) = run_world(load(["--scenario", str(world), "--sim", "mujoco", "--realism", "ideal", "--rise_t", "1", "--close_t", "1",
                                   "--layers", "none", "--print_every", "0"]))
    starts = [{phase: next(t for t, p, *_ in m.trace if p == phase) for phase in dict.fromkeys(p for _, p, *_ in m.trace)} for m in (a, b)]
    assert code == 0 and [list(s) for s in starts] == [["APPROACH", "HOVER", "WAIT", "LAND", "DONE"]] * 2
    step = 2 / a.cfg.log_rate                                                                    # s, the trace is that coarse
    assert abs(starts[1]["APPROACH"] - starts[0]["WAIT"]) < step                                 # b takes off when a has held its hover
    assert abs(starts[1]["LAND"] - starts[0]["LAND"]) < step and starts[1]["LAND"] - starts[1]["WAIT"] > 2      # s, they hover together first


def test_a_structure_that_is_given_up_does_not_keep_the_next_one_waiting(tmp_path):
    from modular_uav.dock.world import run_world
    world = tmp_path / "world.yaml"
    world.write_text("task: dock\ninclude: [scenarios/dodeca/quad.yaml, scenarios/box/pair.yaml]\ninclude_order: in_turn\n")
    code, (a, b) = run_world(load(["--scenario", str(world), "--sim", "mujoco", "--realism", "ideal", "--rise_t", "1.5", "--close_t", "1",
                                   *NEVER, "--layers", "none", "--print_every", "0"]))
    assert code == 1 and [m.log["stopped"]["phase"] for m in (a, b)] == ["APPROACH"] * 2         # none can dock, and both had their turn
    assert a.log["home"]["landed"] == 4 and b.log["home"]["landed"] == 2 and b.log["stopped"]["t"] > a.log["stopped"]["t"] + 2.5


# ------------------------------------------------------------------ a path of waypoints
SQUARE = ["1,0,1", "1,1,1.5", "0,1,1.5", "0,0,1"]


def planned(*args, points=SQUARE):
    m = Mission(load(["--scenario", "scenarios/box/3x3.yaml", "--waypoints", *points, *args]))
    return m, m.path, 1 / m.cfg.freq


def points_of(m):
    return np.reshape(m.cfg.waypoints, (-1, 3))


@pytest.mark.parametrize("pause", [0, 1.5])
def test_a_path_goes_through_its_points_without_a_jump(pause):
    """From rest to rest, and velocity, acceleration and position belong together: the controller is told all three."""
    m, way, dt = planned("--path_pause", str(pause))
    assert np.allclose(way.pos[0], [0, 0, 1]) and np.allclose(way.pos[-1], [0, 0, 1]) and not way.yaw.any()
    assert not way.vel[[0, -1]].any() and not way.acc[[0, -1]].any()
    for p in points_of(m):
        near = np.linalg.norm(way.pos - p, axis=1) < 1e-2                                       # m
        assert near.any() and near.sum() * dt >= pause
    assert np.abs(np.diff(way.pos, axis=0) / dt - (way.vel[1:] + way.vel[:-1]) / 2).max() < 2e-3        # m/s
    assert np.abs(np.diff(way.vel, axis=0) / dt - (way.acc[1:] + way.acc[:-1]) / 2).max() < 2e-2        # m/s^2
    assert np.linalg.norm(np.diff(way.acc, axis=0), axis=1).max() < 0.05                        # m/s^2 a step: no jump
    length = np.linalg.norm(np.diff(way.pos, axis=0), axis=1).sum()
    assert length / (len(way.pos) * dt - 4 * pause) == pytest.approx(m.cfg.path_speed, rel=0.1)
    slowest = np.linalg.norm(way.vel[np.linalg.norm(way.pos - points_of(m)[1], axis=1).argmin()])
    assert slowest < 1e-3 if pause else slowest > 0.3                                           # m/s, at the second point


def test_what_a_path_asks_too_much_for_is_flown_slower():
    zigzag = ["0.2,0,1", "0.2,0.2,1", "0,0.2,1", "3,3,1", "0,0,1"]
    for pause in ("0", "0.1"):
        _, way, dt = planned("--path_speed", "3", "--path_pause", pause, points=zigzag)
        tilt = np.degrees(np.arctan2(np.linalg.norm(way.acc[:, :2], axis=1), 9.81 + way.acc[:, 2]))
        assert tilt.max() < 35 / 2 + 1 and 1 < np.linalg.norm(way.vel, axis=1).max() < 2.01     # deg; m/s, on the long way
    _, gentle, _ = planned("--path_speed", "3", "--max_tilt_deg", "6", points=zigzag)
    assert len(gentle.pos) > 1.3 * len(way.pos)


def test_the_front_follows_the_way_as_fast_as_the_rotors_can_turn_it():
    for more in ([], ["--path_pause", "1"], ["--size", "8"]):
        _, way, dt = planned("--path_heading", "along", *more)
        assert way.yaw[0] == 0 and way.yaw[-1] == pytest.approx(np.radians(270), abs=0.4)       # it goes on turning left
        rate = np.diff(way.yaw) / dt
        assert np.abs(rate).max() < np.radians(91) and np.abs(np.diff(rate)).max() / dt < 2.5
    turned = [np.ptp(np.flatnonzero((w.yaw > 0.05) & (w.yaw < 1.5))) for w in (planned("--path_heading", "along", "--path_pause", "9", *s)[1] for s in ([], ["--size", "8"]))]
    assert turned[1] > 2 * turned[0]                                                            # a large structure takes its time
    _, there_and_back, _ = planned("--path_heading", "along", "--path_pause", "1", points=["1,0,1", "0,0,1", "0,0,2"])
    assert abs(there_and_back.yaw[-1]) == pytest.approx(np.pi)                                  # up is no direction to look at


def test_a_path_keeps_the_cages_off_the_ground():
    with pytest.raises(SystemExit, match="the path comes down to 0.05 m"):
        planned(points=["1,0,0.05"])
    with pytest.raises(SystemExit, match="three numbers a point"):
        load(["--waypoints", "1,0"])
    with pytest.raises(SystemExit, match="not a valid float"):
        load(["--waypoints", "1,0,nan"])


@pytest.mark.parametrize("more, pause", [([], "0"), (["--failure", "true", "--fail_modules", "0"], "0.5")])
def test_a_flight_along_a_path(more, pause, tmp_path):
    """After a failure it is not where the path begins: it gets there first."""
    from modular_uav.dock.world import run_world
    code, (m,) = run_world(load(["--scenario", "scenarios/box/pair.yaml", "--realism", "ideal", "--print_every", "0", "--rise_t", "1.5", "--close_t", "1",
                                 "--layers", "none", "--waypoints", "-0.5,0,1", "-0.5,0.5,1.2", "--path_pause", pause, "--path_heading", "along", *more]))
    phases = list(dict.fromkeys(p for _, p, *_ in m.trace))
    assert code == 0 and phases[-3:] == ["PATH", "LAND", "DONE"] and 0 < m.log["path"]["err_cm"] < 10
    _, _, com, target, rpy, _ = m.trace[-1]
    assert np.abs(com[:2] - [-0.5, 0.5]).max() < 0.03 and np.sin(rpy[2] - m.path.yaw[-1]) == pytest.approx(0, abs=0.05) and rpy[2] > 1.2
    targets = np.array([x[3] for x in m.trace if x[1] == "PATH"])
    assert np.linalg.norm(np.diff(targets, axis=0), axis=1).max() < 1.5 / m.cfg.log_rate


@pytest.mark.parametrize("structure, experiment, log", [("tetra/4", "path", "path"), ("box/pair", "without-air", "hover")])
def test_an_experiment_flies(structure, experiment, log, tmp_path):
    from modular_uav.tasks import run
    c = load(["--scenario", f"scenarios/{structure}.yaml", "--experiment", experiment, "--realism", "ideal", "--print_every", "0", "--rise_t", "1.5",
              "--close_t", "1", "--layers", "core", "--output_folder", str(tmp_path)])
    assert run(c) == 0
    summary = json.loads((tmp_path / "summary.json").read_text())
    assert log in summary["missions"][0]["log"] and summary["provenance"]["experiment"] == experiment
    again = load(["--scenario", str(tmp_path / "scenario.yaml")])                       # written out, so it flies without the experiment's file too
    assert again.experiment is None and (again.waypoints, again.aero) == (c.waypoints, c.aero)


def test_a_world_keeps_room_for_a_path():
    low, high = Mission(load(["--scenario", "scenarios/box/pair.yaml", "--waypoints", "3,-2,1"])).footprint()
    assert high[0] > 3.1 and low[1] < -2.05
