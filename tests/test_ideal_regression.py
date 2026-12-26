"""`realism: ideal` keeps flying the trajectories it always has.

tests/data/ideal/ holds every module's position, velocity, attitude and body rates at 24 Hz, recorded
after version 2.0.0, when the engines got one set of constants (docs/dev/engines.md). After a deliberate
change of the ideal physics, record new traces with REALISM_RECORD=1 and say so in the changelog (Isaac Sim's on the
cluster: docs/cluster.md).
"""
import os
from pathlib import Path

import numpy as np
import pytest

from modular_uav.config import load
from modular_uav.tasks import run

DATA = Path(__file__).parent / "data" / "ideal"
CASES = {"hover_tetra": ["scenarios/hover/tetra.yaml"],
         "tetra_4": ["scenarios/tetra/4.yaml"],
         "box_3x3_failure": ["scenarios/box/3x3.yaml", "--failure", "true"],
         "dodeca_quad_circle": ["scenarios/dodeca/quad.yaml", "--circle", "true"]}
# Position m, velocity m/s, attitude rad, body rates rad/s. PyBullet's contact and joint solver amplifies rounding error
# between machines, most of all in the rates at touchdown (0.026 rad/s between a laptop and a GitHub runner).
TOLERANCE = {"mujoco": [1e-6] * 4, "pybullet": [2e-3, 1e-2, 2e-3, 6e-2], "isaac": [1e-6] * 4}


@pytest.mark.parametrize("sim", TOLERANCE)
@pytest.mark.parametrize("case", CASES)
def test_ideal_trajectory_unchanged(case, sim, tmp_path):
    scenario, *flags = CASES[case]
    assert run(load(["--scenario", scenario, *flags, "--sim", sim, "--realism", "ideal", "--layers", "none",
                     "--save_log", "true", "--log_rate", "24", "--output_folder", str(tmp_path)])) == 0
    (log,) = tmp_path.glob("save-flight-*.npy")
    with np.load(log) as d:
        states = d["states"][:, :12]
    reference = DATA / f"{case}_{sim}.npy"
    if os.environ.get("REALISM_RECORD") == "1":
        np.save(reference, states)
        pytest.skip(f"recorded {reference.name}")
    expected = np.load(reference)
    assert states.shape == expected.shape
    off = np.abs(states - expected).reshape(states.shape[0], 4, 3, -1).max(axis=(0, 2, 3))      # per quantity
    assert (off <= TOLERANCE[sim]).all(), dict(zip(("position", "velocity", "attitude", "body rates"), off))


def gaps(one, other):
    """m, how far apart the modules of two flights are, (N, xyz, T) at 24 Hz: the worst module at each moment, sorted. One flight may be
    40 ms ahead, because the experiment judges for each when a phase is over."""
    n = min(one.shape[2], other.shape[2]) - 2
    k, ahead = np.arange(1, n), np.linspace(-1, 1, 21)[:, None]                            # samples
    before = np.floor(k + ahead).astype(int)
    part = (k + ahead - before)[:, None, None]
    shifted = np.moveaxis(other[:, :, before], 2, 0) * (1 - part) + np.moveaxis(other[:, :, before + 1], 2, 0) * part
    return np.sort(np.linalg.norm(one[None, :, :, 1:n] - shifted, axis=2).min(0).max(0))


@pytest.mark.parametrize("a, b", [("mujoco", "pybullet"), ("mujoco", "isaac"), ("pybullet", "isaac")])
@pytest.mark.parametrize("case", CASES)
def test_engines_agree_on_the_recorded_flights(case, a, b):
    """Every module within 7 mm of where it is on another engine, and within 25 mm in the 0.4 s around the snap, where each
    engine closes the last gap of a weld at its own pace. Needs no engine: it compares the recorded traces."""
    gap = gaps(*(np.load(DATA / f"{case}_{sim}.npy")[:, :3] for sim in (a, b)))
    assert gap[-11] < 7e-3 and gap[-1] < 25e-3, (gap[-11], gap[-1])
