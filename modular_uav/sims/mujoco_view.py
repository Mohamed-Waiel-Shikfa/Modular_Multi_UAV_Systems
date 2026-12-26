"""MuJoCo live viewer (gui: true) and PNG recorder (record: true)."""
import threading
import time
from datetime import datetime
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from modular_uav.viz.overlay import RAMP_DARK, ramp

EYE = np.eye(3).flatten()
CORNER = (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT)
RECORD_FPS = 24


class View:
    """The window redraws everything it adds to the scene (cages, isolines, overlay) just before each sync,
    from the shapes each drawing last left in `self.shapes`."""

    def __init__(self, sim, starts):
        self.sim, self.steps, self.start = sim, 0, None
        self.window = self.renderer = None
        self.shapes = {}                 # drawing name -> [(kind, rgba, size, pos) or (kind, rgba, width, a, b)]
        xy = starts[:, :2]
        self.camera = dict(lookat=[*xy.mean(0), 0.65], distance=min(1.4 + 2.5 * np.ptp(xy), 8), azimuth=30, elevation=-20)
        try:
            if sim.cfg.record:
                self.renderer = mujoco.Renderer(sim.model, height=480, width=640)
                self.film = self._aim(mujoco.MjvCamera())
                self.folder = Path(sim.cfg.output_folder) / f"recording_{datetime.now():%Y-%m-%d_%H.%M.%S}"
                self.folder.mkdir(parents=True, exist_ok=True)
            if sim.cfg.gui:
                before = set(threading.enumerate())
                # MuJoCo's own panels would cover most of the window; Tab and Shift+Tab bring them back
                self.window = mujoco.viewer.launch_passive(sim.model, sim.data, show_left_ui=False, show_right_ui=False)
                self.threads = [t for t in threading.enumerate() if t not in before]
                self._aim(self.window.cam)
        except Exception:
            self.close()
            raise

    def _aim(self, cam):
        cam.lookat[:] = self.camera["lookat"]
        cam.distance, cam.azimuth, cam.elevation = (self.camera[k] for k in ("distance", "azimuth", "elevation"))
        return cam

    def draw(self):
        """After each control step: record a frame if one is due, redraw, and hold to wall-clock time."""
        self.steps += 1
        every = max(1, self.sim.freq // RECORD_FPS)
        if self.renderer is not None and self.steps % every == 0:
            import matplotlib.image
            self.renderer.update_scene(self.sim.data, self.film)
            matplotlib.image.imsave(self.folder / f"frame_{self.steps // every:06d}.png", self.renderer.render())
        if self.window is None:
            return
        if self.sim.bends:
            points = self.sim.cage_nodes
            self.shapes["cages"] = [(mujoco.mjtGeom.mjGEOM_CAPSULE, t.color, t.rod_radius, points[a], points[b])
                                    for rods, t in self.sim.cage_rods for a, b in rods]
        self._fill_scene()
        self.window.sync()
        if self.start is None:                                   # the first step can include compile time
            self.start = time.time() - self.steps / self.sim.freq
        ahead = self.steps / self.sim.freq - (time.time() - self.start)
        if ahead > 0:
            time.sleep(ahead)

    def _fill_scene(self):
        """Write every drawing's shapes into the window's scene, as many as it holds."""
        scene = self.window.user_scn
        with self.window.lock():
            shapes = [shape for name in ("cages", "plume", "overlay") for shape in self.shapes.get(name, [])]
            for geom, (kind, rgba, size, *where) in zip(scene.geoms[:scene.maxgeom], shapes):
                rgba = np.asarray(rgba, np.float32)
                if len(where) == 1:
                    mujoco.mjv_initGeom(geom, kind, np.asarray(size, float), np.asarray(where[0], float), EYE, rgba)
                else:
                    mujoco.mjv_initGeom(geom, kind, np.zeros(3), np.zeros(3), EYE, rgba)
                    mujoco.mjv_connector(geom, kind, size, *where)
            scene.ngeom = min(len(shapes), scene.maxgeom)

    def plume(self, segs, rgb, legend):
        """Isolines (viz/plume.py), colour bar boxes beside the modules, and the scale printed top left."""
        if self.window is None:
            return
        pos, labels = legend
        self.shapes["plume"] = (
            [(mujoco.mjtGeom.mjGEOM_BOX, [*c, 1], [0.02] * 3, q) for q, (_, _, c) in zip(pos, labels)]
            + [(mujoco.mjtGeom.mjGEOM_LINE, [*c, 1], 2, a, b) for (a, b), c in zip(segs, rgb)])
        self.window.set_texts((*CORNER, "\n".join(t for _, t, _ in labels[::-1]), None))

    def overlay(self, smoke, arrows, legend):
        """Live air (viz/overlay.py): a speed colour bar, the force arrows, then as many smoke spheres as fit.
        smoke: (points (P, 3), speed / scale (P,), alpha (P,), radius m) or None; arrows: (from (K, 3),
        to (K, 3), rgba, width m); legend: (x, y, z of the bar's foot, top of the speed scale m/s)."""
        if self.window is None:
            return
        x0, y0, z0, vmax = legend
        shapes = [(mujoco.mjtGeom.mjGEOM_BOX, [*c, 1], (0.012, 0.012, 0.02), (x0, y0, z0 + 0.04 * k))
                  for k, c in enumerate(ramp(np.linspace(0, 1, 6), RAMP_DARK))]
        shapes += [(mujoco.mjtGeom.mjGEOM_ARROW, rgba, width, a, b) for starts, ends, rgba, width in arrows
                   for a, b in zip(starts, ends) if np.linalg.norm(b - a) >= 1e-3]
        if smoke is not None:
            points, speed, alpha, radius = smoke
            shapes += [(mujoco.mjtGeom.mjGEOM_SPHERE, [*c, 0.9 * a], [radius] * 3, x)
                       for x, c, a in zip(points, ramp(speed, RAMP_DARK), alpha)]
        self.shapes["overlay"] = shapes
        cfg = self.sim.cfg
        self.window.set_texts((*CORNER, "wake smoke, air speed\nwhite arrows\norange arrows",
                               f"0 to {vmax:g} m/s, dim to bright (bar beside the modules)\n"
                               f"rotor thrust, {100 * cfg.arrow_length:g} cm = hover\n"
                               f"air's force on a module, {100 * cfg.aero_arrow_length:g} cm = 10% of its weight"))

    def close(self):
        if self.window is not None:
            self.window.close()
            for t in self.threads:                               # they still draw; Python crashes if it ends before them
                t.join(10)
            self.window = None
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
