"""Live views and recorders, without opening a window."""
import contextlib
import threading
import time

import mujoco
import numpy as np
import pytest

from modular_uav import sims
from modular_uav.config import load
from modular_uav.sims import base
from modular_uav.viz.overlay import Overlay


class FakeWindow:
    """Stands in for MuJoCo's passive viewer; remembers the shapes shown at every sync."""

    def __init__(self, model, data, **panels):
        self.user_scn = mujoco.MjvScene(model, maxgeom=2000)
        self.cam, self.shown, self.closed = mujoco.MjvCamera(), [], False

    def lock(self):
        return contextlib.nullcontext()

    def sync(self):
        self.shown.append({int(g.type) for g in self.user_scn.geoms[: self.user_scn.ngeom]})

    def set_texts(self, texts):
        pass

    def close(self):
        self.closed = True


class ThreadedWindow(FakeWindow):
    """Draws in a thread of its own, like the real one, and needs a moment to stop."""

    def __init__(self, model, data, **panels):
        super().__init__(model, data)
        self.stop, self.drawing = threading.Event(), True
        threading.Thread(target=self._draw, daemon=True).start()

    def _draw(self):
        self.stop.wait()
        time.sleep(0.3)
        self.drawing = False

    def close(self):
        self.stop.set()


def test_closing_the_mujoco_window_waits_until_it_stopped_drawing(monkeypatch):
    """Python crashed at exit while MuJoCo's viewer thread still used the graphics library."""
    monkeypatch.setattr("mujoco.viewer.launch_passive", ThreadedWindow)
    sim = sims.make(load(["--sim", "mujoco", "--gui", "true", "--realism", "ideal"]), [[0, 0, 1.0]])
    window = sim.view.window
    sim.close()
    assert not window.drawing


@pytest.mark.parametrize("structure", ["compliant", "elastic"])
def test_mujoco_window_shows_the_overlay(structure, monkeypatch):
    """Force arrows reach the screen, also when flexible cages are drawn into the same scene."""
    monkeypatch.setattr("mujoco.viewer.launch_passive", FakeWindow)
    monkeypatch.setattr("time.sleep", lambda s: None)
    cfg = load(["--sim", "mujoco", "--gui", "true", "--structure", structure])
    sim = sims.make(cfg, [[0, 0, 1.0]])
    window = sim.view.window
    Overlay(sim, cfg, cfg.freq)
    for _ in range(40):
        sim.step(np.full((1, 4), 15000.0))
    sim.close()
    assert window.closed
    assert int(mujoco.mjtGeom.mjGEOM_ARROW) in window.shown[-1]
    assert (int(mujoco.mjtGeom.mjGEOM_CAPSULE) in window.shown[-1]) == (structure == "elastic")


def test_pybullet_view_draws_and_closes(monkeypatch):
    p = pytest.importorskip("pybullet")
    from modular_uav.sims.pybullet_view import View
    monkeypatch.setattr("time.sleep", lambda s: None)
    cfg = load(["--sim", "pybullet", "--realism", "ideal"])
    cfg.plume = "forces"                                      # what gui: true resolves to
    sim = sims.make(cfg, [[0, 0, 1.0]])
    sim.view = View(sim, np.array([[0, 0, 1.0]]))
    sim.drawings.append((1, sim.view.draw))
    Overlay(sim, cfg, cfg.freq)
    for _ in range(20):
        sim.step(np.full((1, 4), 15000.0))
    sim.close()
    sim.close()                                               # twice is fine
    assert not p.isConnected(sim.client)


def test_drawings_run_once_per_control_step_and_the_window_last():
    sim = sims.make(load(["--sim", "mujoco"]), [[0, 0, 1.0]])    # realism: full, two physics steps per control step
    calls = []
    sim.drawings.append((1, lambda: calls.append("window")))
    sim.draw_at(sim.freq / 4, lambda: calls.append(f"smoke {sim.steps}"))
    for _ in range(8):
        sim.step(np.full((1, 4), 15000.0))
    result = sim.result
    sim.close()
    assert calls == ["smoke 0", *["window"] * 4, "smoke 4", *["window"] * 4]
    assert (result.command == 15000).all() and (result.rpm < 15000).all()   # motors lag


@pytest.mark.parametrize("engine", ["mujoco", "pybullet"])
def test_failed_construction_releases_the_engine(engine, monkeypatch):
    closed = []
    disconnect = sims.make(load(["--sim", engine]), [[0, 0, 1.0]]).__class__.disconnect
    monkeypatch.setattr(f"modular_uav.sims.{engine}_sim.Sim.disconnect", lambda s: (closed.append(1), disconnect(s)))
    monkeypatch.setattr(base.BaseSim, "_refresh", lambda s: 1 / 0)
    with pytest.raises(ZeroDivisionError):
        sims.make(load(["--sim", engine]), [[0, 0, 1.0]])
    assert closed == [1]


def test_mujoco_records_frames(tmp_path):
    cfg = load(["--sim", "mujoco", "--realism", "ideal", "--record", "true", "--output_folder", str(tmp_path)])
    try:
        sim = sims.make(cfg, [[0, 0, 1.0]])
    except Exception as e:                                    # no OpenGL on this machine
        pytest.skip(f"no offscreen rendering: {e}")
    for _ in range(20):
        sim.step(np.full((1, 4), 15000.0))
    sim.close()
    assert len(list(tmp_path.glob("recording_*/frame_*.png"))) == 2
