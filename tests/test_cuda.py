"""ns_backend: cuda. The graphics card has to give the processor's numbers, and say clearly when there is no card.

The comparisons need CuPy and an NVIDIA card, so they are skipped on most computers and in CI. They run on the cluster:
docs/dev/performance.md says how.
"""

import json

import numpy as np
import pytest

from modular_uav.config import load as _load
from modular_uav.physics.cfd import cuda
from modular_uav.physics.cfd.flow import FlowBudgetError, LocalFlow, MACGrid
from modular_uav.tasks import run

card = pytest.mark.skipif(cuda.missing() is not None, reason=str(cuda.missing()))
AGREE = 1e-12           # m/s and Pa: rounding of 64-bit numbers. The velocities here reach 1 m/s


def load(*argv):
    return _load(["--realism", "ideal", "--aero", "navier_stokes", *argv])


def sources(rng, count, low, high):
    """Points, forces and covariances: half tilted Gaussians, half round ones."""
    a = rng.normal(0, 0.008, (count, 3, 3))
    covariance = a @ np.swapaxes(a, 1, 2) + np.eye(3) * 0.01**2
    covariance[count // 2 :] = np.eye(3) * 0.011**2
    return rng.uniform(low, high, (count, 3)), rng.normal(0, 0.01, (count, 3)), covariance


@card
@pytest.mark.parametrize("boundary,ground", [("open", False), ("open", True), ("coupled", False), ("coupled", True)])
def test_card_matches_the_processor(boundary, ground):
    rng, shape, h = np.random.default_rng(25), (32, 24, 40), 0.025
    origin = np.array([0.1, -0.2, 0.0 if ground else 1.0])
    grids = [MACGrid(origin, shape, h, wind=(0.3, -0.1, 0.05), backend=b, boundary=boundary) for b in ("native", "cuda")]
    for axis in range(3):
        noise = rng.normal(0, 0.1, grids[0].u[axis].shape)
        for g in grids:
            g.u[axis] += g.xp.asarray(noise)
    forces = sources(rng, 150, origin + 0.1, origin + 0.5)
    steps = [[g.advance(1 / 240, *forces, max_substeps=64) for _ in range(24)] for g in grids]
    assert steps[0] == steps[1]
    for a, b in zip([*grids[0].u, grids[0].pressure], [*grids[1].u, grids[1].pressure]):
        np.testing.assert_allclose(b.get(), a, rtol=0, atol=AGREE)
    points = origin + rng.uniform(-0.1, 1.1, (500, 3)) * np.array(shape) * h
    np.testing.assert_allclose(grids[1].sample(points), grids[0].sample(points), rtol=0, atol=AGREE)
    for name in ("last_cfl", "boundary_speed", "divergence_rms"):
        assert getattr(grids[1], name) == pytest.approx(getattr(grids[0], name), abs=AGREE)
    for threshold in (0.1, 0.5, 100.0):
        for a, b in zip(*(g.active_bounds(threshold) or (0, 0) for g in grids)):
            np.testing.assert_array_equal(a, b)


@card
@pytest.mark.parametrize("ratio", [1, 4])
def test_moving_domains_match_the_processor(ratio):
    """Two modules fly apart: domains grow, move and split, on one grid spacing and on two."""
    seen = []
    for backend in ("native", "cuda"):
        flow = LocalFlow(load("--ns_backend", backend, "--ns_farfield_ratio", str(ratio), "--ns_max_cells", "3000000"))
        rng, air, cells = np.random.default_rng(8), [], []
        for step in range(40):
            pos = np.array([[-0.004 * step, 0, 0.7], [0.13 + 0.012 * step, 0, 0.75 - 0.01 * step]])
            flow.configure(pos, np.repeat(np.eye(3)[None], 2, 0), np.array([0.1, 0.1]), np.array([[0.2, 0, 0], [0.25, 0.1, 0]]))
            rotors = np.repeat(pos, 4, 0) + 0.03 * rng.normal(size=(8, 3))
            flow.advance(1 / 480, rotors, np.tile([[0, 0, -0.08]], (8, 1)), np.eye(3)[None].repeat(8, 0) * 0.0115**2,
                         np.repeat([0, 1], 4))
            air.append(flow.sample(rotors))
            cells.append((flow.diagnostics["cells"], flow.diagnostics["domains"], flow.diagnostics["substeps"]))
        seen.append((np.array(air), cells))
        flow.close()
    assert len({c[0] for c in seen[0][1]}) > 1 and np.abs(seen[0][0]).max() > 0.5
    assert seen[0][1] == seen[1][1]
    np.testing.assert_allclose(seen[1][0], seen[0][0], rtol=0, atol=AGREE)


@card
def test_card_reports_a_source_outside_its_grid():
    grid = MACGrid([0, 0, 1], (8, 8, 8), 0.05, backend="cuda")
    with pytest.raises(FlowBudgetError, match="left its local CFD domain"):
        grid.advance(0.001, np.full((1, 3), 9.0), np.ones((1, 3)), np.full((1, 3), 0.02))


@card
def test_whole_flight_matches_the_processor(tmp_path):
    """The hover with every model on (docs/dev/physics.md): its modules end where they end on the processor."""
    ends = []
    for backend in ("native", "cuda"):
        folder = tmp_path / backend
        code = run(_load(["--scenario", "scenarios/physics/navier-stokes-hover.yaml", "--ns_backend", backend, "--save_log",
                          "--output_folder", str(folder), "--summary_json", str(folder / "summary.json")]))
        assert code == 0
        assert json.loads((folder / "summary.json").read_text())["exit_code"] == 0
        ends.append(np.load(next(folder.glob("save-flight-*.npy")))["states"])
    np.testing.assert_allclose(ends[1], ends[0], rtol=1e-9, atol=1e-9)           # m, m/s, rad, rad/s and RPM


def test_no_card_stops_with_one_line(monkeypatch):
    cfg = load("--ns_backend", "cuda")
    monkeypatch.setattr(cuda, "find_spec", lambda name: None)
    with pytest.raises(SystemExit, match="config error: ns_backend: cuda needs CuPy, which is not installed here"):
        LocalFlow(cfg)


def test_outer_grid_stays_on_the_card():
    with pytest.raises(SystemExit):
        load("--ns_backend", "cuda", "--ns_farfield_ratio", "4", "--ns_farfield_backend", "native")
