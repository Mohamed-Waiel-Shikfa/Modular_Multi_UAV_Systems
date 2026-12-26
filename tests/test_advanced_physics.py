"""Analytical structural/fluid checks plus both engine integration boundaries."""

import json

import numpy as np
import pytest
import warp as wp
from scipy.linalg import eigh, solve

from modular_uav import sims
from modular_uav.batch import cages
from modular_uav.config import load as _load
from modular_uav.dock.mission import Mission
from modular_uav.evidence.benches import Stand
from modular_uav.models.module import types
from modular_uav.physics.cfd.flow import FlowBudgetError, LocalFlow, MACGrid
from modular_uav.physics.structure.elastic import beam_matrices
from modular_uav.tasks import run


def load(argv=()):
    """Keep the analytical tests on the ideal preset unless explicitly overridden."""
    return _load(["--realism", "ideal", *argv])




def test_cantilever_matches_euler_bernoulli_solution():
    length, radius, young, density = 0.12, 0.001, 2e9, 0.003
    k, m = beam_matrices(np.zeros(3), np.array([length, 0, 0]), radius, young, young / 2.7, density)
    force = np.zeros(6)
    force[1] = 0.01
    tip = solve(k[6:, 6:], force, assume_a="pos")
    inertia = np.pi * radius**4 / 4
    assert tip[1] == pytest.approx(force[1] * length**3 / (3 * young * inertia), rel=1e-10)
    assert tip[5] == pytest.approx(force[1] * length**2 / (2 * young * inertia), rel=1e-10)
    assert np.allclose(k, k.T) and np.all(np.linalg.eigvalsh(m) > 0)
    tube, _ = beam_matrices(np.zeros(3), np.array([length, 0, 0]), radius, young, young / 2.7, density, inside=0.8 * radius)
    assert tube[7, 7] / k[7, 7] == pytest.approx(1 - 0.8**4) and tube[6, 6] / k[6, 6] == pytest.approx(1 - 0.8**2)               # bent and pulled


def damped(damping):
    """PLA with another damping."""
    return ["--cage_material", "custom", "--cage_density", "1240", "--elastic_young", "2.35e9", "--elastic_shear", "8.64e8",
            "--elastic_damping", str(damping)]


def flexible(*argv):
    """One module with a bending cage, at rest, and its tables."""
    s = Stand(load(["--structure", "elastic", "--aero", "none", *argv]), [[0, 0, 5.0]])
    return s, s.physics.cages, s.cages.frames


def bend(s, dt):
    """The cage moves on under the load in its tables, and pushes its drone back."""
    p = s.physics
    wp.launch(cages.stiff, 1, [p.bodies, p.cages], device="cpu")
    wp.launch(cages.bend, p.cages.load.shape, [p.bodies, p.cages, p.cage_law, p.touches.joined, dt], device="cpu")
    wp.launch(cages.push_back, 1, [p.bodies, p.cages, p.cage_law], device="cpu")


@pytest.mark.parametrize("cage", ["box", "tetra", "triangle", "hex", "dodeca"])
def test_free_cage_conserves_energy_and_damps(cage):
    for damping in (0.0, 0.1):
        s, c, f = flexible("--cage", cage, "--task", "hover", *damped(damping))
        q, v = c.q.numpy(), c.v.numpy()
        q[0, 0] = 1e-7
        energy = lambda: 0.5 * np.sum(v ** 2 + (q * f.omega) ** 2)                               # noqa: E731
        before = energy()
        for _ in range(40):
            s.physics.bodies.force.numpy()[:] = s.physics.bodies.torque.numpy()[:] = 0
            bend(s, 1 / 240)
        assert energy() == pytest.approx(before, rel=1e-10) if damping == 0 else energy() < before * 0.1


@pytest.mark.parametrize("ground", [True, False])
def test_projection_removes_divergence_with_open_boundaries(ground):
    grid = MACGrid([0, 0, 0 if ground else 1], (11, 10, 13), 0.03)
    rng = np.random.default_rng(4)
    for u in grid.u:
        u[:] = rng.normal(size=u.shape)
    before = np.linalg.norm(grid.divergence())
    grid.project(0.004)
    assert np.linalg.norm(grid.divergence()) < before * 1e-12
    if ground:
        assert np.max(np.abs(grid.u[2][:, :, 0])) == 0


def test_force_deposition_conserves_momentum():
    grid = MACGrid([0, 0, 0], (12, 12, 12), 0.02)
    force = np.array([[0.02, -0.03, -0.1]])
    fields = grid.deposit([[0.1, 0.1, 0.05]], force, [[0.02, 0.02, 0.01]])
    assert np.array([f.sum() * grid.h**3 for f in fields]) == pytest.approx(force[0])


def test_quiescent_flow_and_uniform_freestream_are_fixed_points():
    for wind in ([0, 0, 0], [0.2, -0.1, 0.3]):
        grid = MACGrid([0, 0, 1], (8, 8, 8), 0.05, wind=wind)
        grid.advance(0.004, np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3)))
        for i, u in enumerate(grid.u):
            assert u == pytest.approx(np.full(u.shape, wind[i]), abs=1e-12)


def test_viscosity_decays_a_shear_wave():
    # u_x varying in y is divergence free, with no nonlinear self-advection.
    grid = MACGrid([0, 0, 1], (20, 20, 20), 0.05, viscosity=0.01)
    y = (np.arange(20) + 0.5) * grid.h
    grid.u[0][:] = np.sin(np.pi * y)[None, :, None]
    before = np.linalg.norm(grid.u[0])
    grid.advance(0.002, np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3)))
    assert np.linalg.norm(grid.u[0]) < before


def test_cfd_budgets_are_explicit_and_distant_domains_split():
    cfg = load(["--ns_max_cells", "100000"])
    flow = LocalFlow(cfg)
    flow.configure(np.array([[0.0, 0, 1], [5.0, 0, 1]]), np.repeat(np.eye(3)[None], 2, axis=0), np.array([0.1, 0.1]))
    assert len(flow.domains) == 2
    cfg.ns_max_cells = 64
    with pytest.raises(FlowBudgetError, match="cells"):
        flow.configure(np.array([[0.0, 0, 1]]), np.eye(3)[None], np.array([0.1]))
    grid = MACGrid([0, 0, 1], (4, 4, 4), 0.02)
    grid.u[0][:] = 100
    with pytest.raises(FlowBudgetError, match="substeps"):
        grid.advance(0.1, np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3)), max_substeps=1)


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
@pytest.mark.parametrize("flow", [False, True])
def test_coupled_hover_and_current_rotor_sources(backend, flow):
    cfg = load(
        [
            "--sim",
            backend,
            "--task",
            "hover",
            "--structure",
            "elastic",
            "--aero",
            "navier_stokes" if flow else "regularised",
            "--ns_spacing",
            ".04",
            "--ns_boundary_speed",
            "100",
        ]
    )
    sim = sims.make(cfg, [[0, 0, 1.0]])
    try:
        rpm = np.full((1, 4), np.sqrt(sim.drone(0).M * sim.drone(0).G / (4 * sim.drone(0).KF)))
        for _ in range(12):
            sim.step(rpm)
        assert np.isfinite(sim.state(0)[0]).all()
        assert abs(sim.state(0)[0][2] - 1) < 0.01
        assert sim.diagnostics["max_deformation_m"] > 0
        if flow:
            assert sim.diagnostics["divergence_rms"] < 1e-10
            grid = next(iter(sim.flow.flow.domains.values()))
            assert grid.u[2].min() < -0.01  # current commands, including tick zero, drive the air
    finally:
        sim.close()


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
def test_elastic_snap_uses_compliant_connections(backend):
    cfg = load(["--sim", backend, "--structure", "elastic", "--aero", "none"])
    welds = [(0, 1, [0.12, 0, 0], [0, 0, 0, 1])]
    sim = sims.make(cfg, [[0, 0, 1], [0.121, 0, 1]], welds=welds, no_contact=[(0, 1)])
    try:
        sim.snap()
        sim.snap()
        rpm = np.full((2, 4), np.sqrt(sim.drone(0).M * sim.drone(0).G / (4 * sim.drone(0).KF)))
        for _ in range(24):
            sim.step(rpm)
        assert sim.physics.latches.closed.numpy().tolist() == [1]
        assert sim.state(0)[0][0] > 0
        assert sim.state(1)[0][0] < 0.121
        # The latch pulls both modules alike; what is left is the recoil of the moving cages
        assert np.linalg.norm(sim.result.welds[:, :3].sum(0)) < 1e-12
        assert np.linalg.norm((sim.result.wrench - np.pad(sim.result.rotor_force.sum(1), ((0, 0), (0, 3)))).sum(0)[:3]) < 0.02
    finally:
        sim.close()


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
def test_elastic_drop_does_not_gain_height_or_tunnel_through_ground(backend):
    cfg = load(["--sim", backend, "--structure", "elastic", "--aero", "none"])
    sim = sims.make(cfg, [[0, 0, 0.1]])
    try:
        heights = []
        for _ in range(480):
            sim.step(np.zeros((1, 4)))
            heights.append(sim.state(0)[0][2])
        assert max(heights) <= 0.101
        assert min(heights) > 0.018
        assert 0.018 < heights[-1] < 0.04
    finally:
        sim.close()


def test_adaptive_domain_preserves_significant_wake_and_history():
    cfg = load(["--ns_spacing", ".05", "--ns_max_cells", "200000"])
    flow = LocalFlow(cfg)
    pos = np.array([[0.0, 0.0, 1.0]])
    flow.configure(pos, np.eye(3)[None], np.array([0.1]))
    old = next(iter(flow.domains.values()))
    old.u[0][-3:, :, :] = 2.0
    old_high = old.origin + np.array(old.shape) * old.h
    flow.configure(pos, np.eye(3)[None], np.array([0.1]))
    new = next(iter(flow.domains.values()))
    assert (new.origin + np.array(new.shape) * new.h)[0] > old_high[0]
    assert max(np.max(np.abs(u)) for u in new.u) > 0


@pytest.mark.parametrize(
    "arg,value",
    [
        ("--elastic_strain_limit", "nan"),
        ("--air_density", "inf"),
        ("--elastic_modes", "0"),
        ("--ns_max_substeps", "0"),
        ("--elastic_contact_friction", "-.1"),
        ("--ns_spacing", "0"),
    ],
)
def test_invalid_physics_parameters_fail_before_engine_creation(arg, value):
    with pytest.raises(SystemExit):
        load([arg, value])


def test_recoil_conserves_momentum():
    """A force on a cage node moves the module and bends the cage; together they gain the momentum it gives."""
    s, c, f = flexible(*damped(0))
    b, dt, push, at = s.physics.bodies, 0.001, np.array([0.0, 0.0, 0.001]), f.nodes[f.row[-1]]
    given = np.r_[push, np.cross(at, push)]
    b.force.numpy()[0], b.torque.numpy()[0] = given[:3], given[3:]
    c.load.numpy()[0] = push @ f.shape[f.row[-1]]
    bend(s, dt)
    momentum = np.r_[b.force.numpy()[0], b.torque.numpy()[0]] * dt + f.coupling[0] @ c.v.numpy()[0]        # the module's, and its cage's
    assert np.abs(c.v.numpy()).max() > 1e-6 and momentum == pytest.approx(given * dt, abs=1e-15)


def test_modes_match_the_whole_module():
    """A free module rings at the frequencies of the unreduced beam model, with the drone as one more rigid body in it."""
    for cage in ("box", "dodeca"):
        s, _, _ = flexible("--cage", cage, "--task", "hover")
        model, module = s.cages.of[0], s.mtypes[0]
        free, size = 6 * model.cage_nodes, 6 * len(model.nodes)
        ends = np.zeros((size, free + 6))                   # the drone's six motions carry the struts' ends
        ends[:free, :free] = np.eye(free)
        for n in range(model.cage_nodes, len(model.nodes)):
            x, y, z = model.nodes[n]
            ends[6 * n:6 * n + 6, free:] = np.eye(6)
            ends[6 * n:6 * n + 3, free + 3:] = [[0, z, -y], [-z, 0, x], [y, -x, 0]]
        K, M = ends.T @ model.K @ ends, ends.T @ model.M @ ends
        drone = module.drone
        M[free:, free:] += np.diag([drone.mass] * 3 + np.diag(drone.J).tolist())
        whole = np.sqrt(eigh(K, M, eigvals_only=True, subset_by_index=[6, 11]))
        assert len(module.struts) == dict(box=4, dodeca=3)[cage]
        # 24 modes of about 170, and the centre of mass, which the struts lower by 1 mm, left at the drone's centre
        assert model.omega[:6] == pytest.approx(whole, rel=1e-2)


def test_beam_vibrates_like_the_textbook_cantilever():
    """First natural frequency of a clamped rod in two elements: 1.8751^2 / 2 pi sqrt(EI / (m' L^4))."""
    length, radius, young, density = 0.12, 0.001, 2.35e9, 0.0039
    K, M = np.zeros((18, 18)), np.zeros((18, 18))
    for n in range(2):
        k, m = beam_matrices(np.array([n * length / 2, 0, 0]), np.array([(n + 1) * length / 2, 0, 0]), radius, young, young / 2.7, density)
        K[6 * n:6 * n + 12, 6 * n:6 * n + 12] += k
        M[6 * n:6 * n + 12, 6 * n:6 * n + 12] += m
    first = np.sqrt(eigh(K[6:, 6:], M[6:, 6:], eigvals_only=True)[0])
    assert first == pytest.approx(1.875104 ** 2 * np.sqrt(young * np.pi * radius ** 4 / 4 / (density * length ** 4)), rel=1e-3)


def test_sensors_feel_the_cage_ring():
    """The drone hangs in its cage: a cage that rings shakes the drone, and its accelerometer and gyro, at the cage's
    frequency. Nothing outside pushes, so the module's momentum stays."""
    cfg = load(["--task", "hover", "--structure", "elastic", "--aero", "none", "--sensing", "onboard", "--sensor_effects", "none",
                "--freq", "960", "--hover_ctrl_freq", "960"])
    sim = sims.make(cfg, [[0, 0, 5.0]])
    try:
        f, c = sim.cages.frames, sim.physics.cages
        mode = int(np.argmax(np.abs(f.coupling[0, 0, :6])))                       # one that pushes the drone along x
        c.q.numpy()[0, mode] = 2e-5
        acc, drone, cage = [], [], []
        for _ in range(480):
            sim.step(np.zeros((1, 4)))
            acc.append(sim.result.acc[0, 0])
            drone.append(f.mass[0] * sim.vel[0, 0])
            cage.append(f.coupling[0, 0] @ c.v.numpy()[0])
        rings = np.fft.rfftfreq(480, 1 / 960)[np.argmax(np.abs(np.fft.rfft(np.hanning(480) * np.array(acc))))]
        assert max(acc) > 0.05
        assert rings == pytest.approx(f.omega[0, mode] / 2 / np.pi, abs=2.1)
        assert np.abs(np.add(drone, cage)).max() < 0.01 * np.abs(cage).max()
    finally:
        sim.close()


def test_latch_opens_no_further_than_its_spring():
    """Two docked box modules pulled apart with 0.5 N each: the cages bend, and the joint opens by force / stiffness."""
    m = Mission(cfg := load(["--scenario", "scenarios/box/pair.yaml", "--realism", "ideal", "--structure", "elastic", "--aero", "none"]))
    sim = sims.make(cfg, m.p + [0, 0, 5], m.welds, mtypes=m.mtypes, kinds=m.kinds, no_contact=m.no_contact)
    try:
        sim.physics.motors.pull.numpy()[:, 0] = [-0.5, 0.5]             # N, a quarter at each rotor,
        sim.physics.wings.rotors.numpy()[..., 2] = 0                    # level with the centre of mass
        assert sim.latches.centre[0] == pytest.approx(np.array([[0.06, 0, 0], [-0.06, 0, 0]]))        # middle of the face
        sim.snap()
        for _ in range(240):
            sim.step(np.zeros((2, 4)))
        bent, force = sim.physics.cages.q.numpy(), sim.physics.latches.force.numpy()[0]
        left, right = (sim.pos[i] + sim.R[i] @ (sim.latches.centre[0, i] + sim.latches.shape[0, i, :3] @ bent[i]) for i in range(2))
        opened, apart = (right - left)[0], np.diff(sim.pos[:, 0])[0] - 0.12
        assert force[0] == pytest.approx(0.5, rel=1e-3)
        assert opened == pytest.approx(0.5 / cfg.elastic_dock_stiffness, rel=1e-3)
        assert apart > 2 * opened                           # the drones moved in their cages
    finally:
        sim.close()


def test_cages_without_a_shared_face_pass_each_other():
    """Tetrahedra share one vertex once docked. On the way in they may pass: no face holds them apart."""
    m = Mission(cfg := load(["--scenario", "scenarios/tetra/4.yaml", "--realism", "ideal", "--structure", "elastic", "--aero", "none"]))
    sim = sims.make(cfg, m.p * 0.85 + [0, 0, 2], m.welds, mtypes=m.mtypes, kinds=m.kinds, no_contact=m.no_contact)
    try:
        assert not sim.latches.face.any()
        sim.step(np.zeros((4, 4)))
        assert sim.physics.touches.count.numpy()[0] == 0
    finally:
        sim.close()


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
def test_world_tuple_module_kinds_are_not_flattened(backend):
    cfg = load(["--sim", backend, "--structure", "elastic", "--aero", "none"])
    module = types(cfg, [0])[0]
    key = (0, 0)
    sim = sims.make(cfg, [[0, 0, 1], [0.2, 0, 1]], mtypes={key: module}, kinds=[key, key])
    try:
        sim.step(np.full((2, 4), 12000.0))
        frames = sim.cages.frames
        assert len(frames.mass) == 2 and np.diff(frames.first).tolist() == [frames.first[1]] * 2
    finally:
        sim.close()


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
def test_multiple_connectors_share_module_inertia(backend):
    cfg = load(["--sim", backend, "--structure", "elastic", "--aero", "none"])
    positions = np.array([[0.12 * (i % 3), 0.12 * (i // 3), 1.0] for i in range(9)])
    welds = []
    for i in range(9):
        for j in [i + 1 if i % 3 < 2 else -1, i + 3 if i < 6 else -1]:
            if j >= 0:
                welds.append((i, j, positions[j] - positions[i], [0, 0, 0, 1]))
    positions[0, 0] -= 0.0005
    sim = sims.make(cfg, positions, welds=welds, no_contact=[(i, j) for i in range(9) for j in range(i + 1, 9)])
    try:
        sim.snap()
        rpm = np.full((9, 4), np.sqrt(sim.drone(0).M * sim.drone(0).G / (4 * sim.drone(0).KF)))
        for _ in range(120):
            sim.step(rpm)
        assert sim.diagnostics["max_deformation_m"] < 0.006
        assert max(np.linalg.norm(sim.state(j)[0] - sim.state(i)[0] - offset) for i, j, offset, _ in welds) < 0.005
    finally:
        sim.close()


def test_a_cage_that_bends_too_far_fails_the_flight_and_shows_the_rest(tmp_path, capsys):
    """Held at the limit, the cages stay stable: the modules fly on, and home."""
    cfg = _load(["--scenario", "scenarios/box/pair.yaml", "--elastic_strain_limit", "2e-4", "--layers", "core", "--rise_t", "1.5",
                 "--close_t", "1", "--output_folder", str(tmp_path), "--summary_json", str(tmp_path / "summary.json")])
    assert run(cfg) == 1
    summary = json.loads((tmp_path / "summary.json").read_text())
    log = summary["missions"][0]["log"]
    assert log["stopped"]["reason"].startswith("model limit: a cage bent by ")
    assert log["home"]["landed"] == 2 and log["home"]["t"] > log["stopped"]["t"] + 1
    assert "GAVE UP" in [e["label"] for e in json.loads((tmp_path / "replay.json").read_text())["events"]]
    assert capsys.readouterr().out.count("is not a prediction") == 1


def test_cages_stop_the_simulation_at_their_limit_unless_the_runner_shows_the_rest():
    from modular_uav.physics.result import ModelLimit
    cfg = _load(["--structure", "elastic", "--aero", "none", "--elastic_strain_limit", "1e-9"])
    sim = sims.make(cfg, np.array([[0, 0, 1.0]]))
    try:
        with pytest.raises(ModelLimit):
            for _ in range(20):
                sim.step(np.full((1, 4), 15000.0))
    finally:
        sim.close()


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
def test_docked_assembly_settles_on_cages(backend):
    cfg = load(["--sim", backend, "--structure", "elastic", "--aero", "none"])
    positions = np.array([[0.12 * (i % 3), 0.12 * (i // 3), 0.03] for i in range(9)])
    welds = []
    for i in range(9):
        for j in [i + 1 if i % 3 < 2 else -1, i + 3 if i < 6 else -1]:
            if j >= 0:
                welds.append((i, j, positions[j] - positions[i], [0, 0, 0, 1]))
    sim = sims.make(cfg, positions, welds=welds, no_contact=[(i, j) for i in range(9) for j in range(i + 1, 9)])
    try:
        sim.snap()
        for _ in range(160):
            sim.step(np.zeros((9, 4)))
        heights = np.array([sim.state(i)[0][2] for i in range(9)])
        assert np.all((heights > 0.018) & (heights < 0.04))
        assert sim.diagnostics["max_deformation_m"] < 0.006
    finally:
        sim.close()


@pytest.mark.parametrize("ground", [False, True])
def test_native_matches_reference_operators(ground):
    rng = np.random.default_rng(122)
    grids = [
        MACGrid([0.0, 0.0, 0.0 if ground else 1.0], (12, 11, 13), 0.025, wind=(0.1, -0.2, 0.0), backend=b, workers=2)
        for b in ["numpy", "native"]
    ]
    for axis in range(3):
        value = rng.normal(0, 0.05, grids[0].u[axis].shape)
        for g in grids:
            g.u[axis][:] = value
    points = np.array([[0.13, 0.12, 0.1 if ground else 1.1]])
    force = np.array([[0.002, -0.003, -0.01]])
    widths = np.array([[0.02, 0.018, 0.01]])
    for g in grids:
        g.advance(0.002, points, force, widths)
    for a, b in zip(grids[0].u, grids[1].u):
        np.testing.assert_allclose(a, b, atol=3e-14, rtol=1e-11)
    samples = np.array([[-0.01, 0.05, 0.03], [0.1, 0.1, 0.12], [0.3, 0.2, 0.05]])
    if not ground:
        samples[:, 2] += 1.0
    np.testing.assert_allclose(grids[0].sample(samples), grids[1].sample(samples), atol=1e-14)


@pytest.mark.parametrize("backend", ["numpy", "native"])
def test_checked_cfl_replays_from_checkpoint(backend):
    grids = [MACGrid([0, 0, 1], (8, 9, 10), 0.05, backend=backend, workers=1) for _ in range(2)]
    for g in grids:
        g.u[0][:] = 10.0
    grids[0]._last_peak_velocity = 0.0  # Deliberately stale planner estimate.
    grids[1]._last_peak_velocity = 10.0
    for g in grids:
        g.advance(0.01, np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3)))
    assert grids[0].retries == 1
    assert grids[0].last_cfl <= 1 + 1e-12
    for a, b in zip(grids[0].u, grids[1].u):
        np.testing.assert_allclose(a, b, atol=1e-14)


@pytest.mark.parametrize("backend", ["numpy", "native"])
@pytest.mark.parametrize("ratio", [2, 4])
def test_nested_transfer_preserves_composite_continuity(backend, ratio):
    from modular_uav.physics.cfd.refined import RefinedGrid

    cfg = load(
        ["--ns_spacing", ".025", "--ns_farfield_ratio", str(ratio), "--ns_backend", backend, "--ns_threads", "1"]
    )
    h = cfg.ns_spacing * ratio
    g = RefinedGrid(np.zeros(3), (12, 11, 13), h, cfg, np.array([2, 2, 0]) * h, (6 * ratio, 5 * ratio, 8 * ratio))
    rng = np.random.default_rng(22)
    for u in g.coarse.u:
        u[:] = rng.normal(size=u.shape)
    g.coarse.project(0.004)
    g.prolong_boundary()
    g.fine.project(0.004)
    g.restrict()
    assert np.max(np.abs(g.coarse.divergence())) < 2e-11
    assert np.max(np.abs(g.fine.divergence())) < 2e-11
    assert np.max(np.abs(g.fine.u[2][:, :, 0])) == 0


def test_native_general_covariance_and_spectral_floor_match_reference():
    rng = np.random.default_rng(42)
    grids = [MACGrid([0, 0, 0], (12, 13, 14), 0.03, backend=b, workers=1) for b in ("numpy", "native")]
    points = rng.uniform(0.01, 0.32, (67, 3))
    forces = rng.normal(0, 0.01, points.shape)
    a = rng.normal(0, 0.003, (67, 3, 3))
    cov = a @ np.swapaxes(a, 1, 2)
    cov[20:40] *= 100
    cov[40:] = np.eye(3) * np.array([0.02, 0.025, 0.03]) ** 2
    expected = grids[0].deposit(points, forces, cov)
    actual = grids[1].deposit(points, forces, cov)
    for a, b in zip(expected, actual):
        np.testing.assert_allclose(a, b, atol=5e-10, rtol=2e-12)
    assert np.array([a.sum() * grids[1].h ** 3 for a in actual]) == pytest.approx(forces.sum(0), abs=2e-14)


@pytest.mark.skipif(
    __import__("os").environ.get("UAV_TEST_OPENCL") != "1", reason="explicit GPU test; requires OpenCL device access"
)
@pytest.mark.parametrize("boundary,ground", [("open", False), ("open", True), ("coupled", False), ("coupled", True)])
def test_opencl_matches_fp64_reference(boundary, ground):
    # This shape exercises both blocked and small tiled transform stages.
    shape = (32, 24, 32)
    origin = [0, 0, 0 if ground else 1.0]
    grids = [MACGrid(origin, shape, 0.025, backend=b, workers=1, boundary=boundary) for b in ("native", "opencl")]
    rng = np.random.default_rng(25)
    for axis in range(3):
        value = rng.normal(0, 0.01, grids[0].u[axis].shape)
        if boundary == "coupled":
            where = [slice(None)] * 3
            where[axis] = [0, -1]
            value[tuple(where)] = 0.0
        for g in grids:
            g.u[axis][:] = value
    for g in grids:
        g.project(0.004)
    points = np.array([[0.3, 0.3, 0.25 + origin[2]]])
    force = np.array([[0.002, -0.003, -0.02]])
    for _ in range(24):
        for g in grids:
            g.advance(1 / 240, points, force, [[0.025, 0.025, 0.015]])
    for a, b in zip(grids[0].u, grids[1].u):
        np.testing.assert_allclose(a, b, atol=3e-5, rtol=5e-4)
    assert grids[1].divergence_rms < 2e-4
    assert grids[1].last_cfl <= 1.000001


def test_native_significant_bounds_match_reference():
    grids = [
        MACGrid([-0.1, -0.2, 0], (9, 10, 11), 0.03, wind=(0.2, 0.1, 0), backend=b, workers=1)
        for b in ("numpy", "native")
    ]
    for g in grids:
        assert g.active_bounds(0.5) is None
    rng = np.random.default_rng(6)
    for axis in range(3):
        value = rng.normal(0, 0.8, grids[0].u[axis].shape)
        for g in grids:
            g.u[axis][:] = value
    for a, b in zip(grids[0].active_bounds(1.8), grids[1].active_bounds(1.8)):
        np.testing.assert_array_equal(a, b)


def test_grid_reserve_avoids_cell_threshold_churn_without_coarsening():
    cfg = load(["--ns_backend", "native", "--ns_regrid_block", "4", "--ns_adaptive_domain", "false"])
    flow = LocalFlow(cfg)
    rotation = np.eye(3)[None]
    radii = np.array([0.1])
    pos = np.array([[0.03, 0.03, 1.03]])
    flow.configure(pos, rotation, radii)
    old = next(iter(flow.domains.values()))
    for shift in np.linspace(-0.002, 0.002, 9):
        flow.configure(pos + shift, rotation, radii)
        assert next(iter(flow.domains.values())) is old
    assert old.h == cfg.ns_spacing


@pytest.mark.parametrize("backend", ["mujoco", "pybullet"])
@pytest.mark.parametrize(
    "aero,structure,actuators,sensing,wind",
    [
        ("navier_stokes", "elastic", "crazyflie", "onboard", "ou"),
        ("navier_stokes", "compliant", "ideal", "onboard", "mean"),
        ("analytic", "elastic", "ideal", "truth", "mean"),
        ("upstream", "rigid", "crazyflie", "truth", "dryden"),
        ("regularised", "compliant", "crazyflie", "onboard", "off"),
        ("none", "rigid", "crazyflie", "truth", "off"),
    ],
)
def test_independent_models_step_on_both_backends(backend, aero, structure, actuators, sensing, wind):
    cfg = load(
        [
            "--sim",
            backend,
            "--aero",
            aero,
            "--structure",
            structure,
            "--actuators",
            actuators,
            "--sensing",
            sensing,
            "--wind",
            wind,
            "--wind_mean",
            ".5",
            "0",
            "0",
            "--ns_spacing",
            ".05",
        ]
    )
    sim = sims.make(cfg, [[0, 0, 0.8], [0.14, 0, 0.95]])
    try:
        rpm = np.full((2, 4), np.sqrt(sim.drone(0).M * sim.drone(0).G / (4 * sim.drone(0).KF)))
        for _ in range(3):
            sim.step(rpm)
        truth = sim.true_states()
        assert all(np.isfinite(block).all() for block in (*truth, *sim.states()))
        assert sim.physics_dt == pytest.approx(1 / cfg.physics_hz)
        if sensing == "truth":
            assert all(np.array_equal(a, b) for a, b in zip(truth, sim.states()))
        if aero == "navier_stokes":
            assert sim.diagnostics["divergence_rms"] < 1e-9
            assert np.isfinite(sim.velocity_at(truth[0], 0.0)).all()
        if structure == "elastic":
            assert sim.diagnostics["max_deformation_m"] > 0
    finally:
        sim.close()


def test_none_aero_rejects_wind():
    with pytest.raises(SystemExit):
        load(["--aero", "none", "--wind", "ou"])
    assert load(["--aero", "none"]).wind == "off"  # under the full preset wind auto follows aero
