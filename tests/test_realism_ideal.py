"""`realism: ideal` must reproduce the pre-realism simulator bit for bit.

The reference traces in tests/data/ideal/ were recorded from commit 59952fb (before any realism
code) with REALISM_RECORD=1. Each trace is every module's logged state (Logger layout: pos 0:3,
quat x y z w 3:7, ...) at the control rate, so any change to the ideal code path shows up.
"""
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "tests" / "data" / "ideal"
CASES = ["hover/tetra", "tetra/4/base", "box/3x3/fail", "dodeca/quad/circle"]
RECORD = os.environ.get("REALISM_RECORD") == "1"


def trace(case, sim, tmp, extra=()):
    """Run one scenario through simulate.py and return (timestamps, states) from its saved flight log."""
    out = Path(tmp) / f"{case.replace('/', '_')}_{sim}"
    out.mkdir(parents=True)
    cmd = [sys.executable, "simulate.py", "--scenario", f"scenarios/{case}.yaml", "--sim", sim,
           "--save_log", "true", "--log_rate", "240", "--output_folder", str(out), *extra]
    subprocess.run(cmd, cwd=ROOT, check=True, capture_output=True, timeout=600)
    (log,) = out.glob("save-flight-*.npy")
    with np.load(log) as d:
        return d["timestamps"], d["states"]


@pytest.mark.parametrize("sim", ["mujoco", "pybullet"])
@pytest.mark.parametrize("case", CASES)
def test_ideal_bit_identical(case, sim, tmp_path):
    ref = DATA / f"{case.replace('/', '_')}_{sim}.npz"
    extra = () if RECORD else ("--realism", "ideal")
    t, states = trace(case, sim, tmp_path, extra)
    if RECORD:
        DATA.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(ref, t=t, states=states)
        pytest.skip(f"recorded {ref.name}")
    with np.load(ref) as d:
        assert np.array_equal(d["t"], t)
        assert np.array_equal(d["states"][:, :7], states[:, :7]), "ideal pose changed"
        assert np.array_equal(d["states"], states), "ideal state changed"
