"""PyBullet live viewer (gui: true) and MP4 recorder (gui and record: true), drawn with debug items."""
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import pybullet as p

from modular_uav.viz.overlay import RAMP_LIGHT, THRUST_RGBA, ramp

BACKGROUND = np.array([0.72, 0.76, 0.80])
INK = [0.1, 0.1, 0.12]                                     # labels, and the thrust arrows, which are white in MuJoCo's dark window
DITHER = np.random.default_rng(0).uniform(-0.5, 0.5, (8, 3))   # colour bar swatch points, x swatch size
POINTS_PER_SEG = 4          # isolines are dots: PyBullet has one call for many points, none for many lines


class View:
    def __init__(self, sim, starts):
        self.sim, self.client, self.steps = sim, sim.client, 0
        self.start = None
        for panel in (p.COV_ENABLE_GUI, p.COV_ENABLE_RGB_BUFFER_PREVIEW, p.COV_ENABLE_DEPTH_BUFFER_PREVIEW,
                      p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW):         # PyBullet's own panels cover most of the window; g brings them back
            p.configureDebugVisualizer(panel, 0, physicsClientId=self.client)
        # Set once, then the mouse owns the camera.
        xy = starts[:, :2]
        p.resetDebugVisualizerCamera(min(1.0 + 1.8 * np.ptp(xy), 6), 30, -20, [*xy.mean(0), 0.65],
                                     physicsClientId=self.client)
        self.video = None
        if sim.cfg.record:
            folder = Path(sim.cfg.output_folder)
            folder.mkdir(parents=True, exist_ok=True)
            self.video = p.startStateLogging(p.STATE_LOGGING_VIDEO_MP4,
                                             str(folder / f"video-{datetime.now():%Y-%m-%d_%H.%M.%S}.mp4"),
                                             physicsClientId=self.client)
        self.lines = {}             # debug item ids to replace, per drawing
        self.points = {}
        self.labels = {}

    def draw(self):
        """After each control step: hold to wall-clock time."""
        if self.sim.bends:
            points = self.sim.cage_nodes
            self._lines("cages", [(points[a], points[b], t.color[:3], 2)
                                  for rods, t in self.sim.cage_rods for a, b in rods])
        self.steps += 1
        if self.start is None:                                   # the first step can include compile time
            self.start = time.time() - self.steps / self.sim.freq
        ahead = self.steps / self.sim.freq - (time.time() - self.start)
        if ahead > 0:
            time.sleep(ahead)

    # Each redraw replaces the previous items of the same name, so nothing flickers or piles up.

    def _lines(self, name, segments):
        old = self.lines.get(name, [])
        new = [p.addUserDebugLine(list(a), list(b), list(color), lineWidth=width,
                                  replaceItemUniqueId=old[k] if k < len(old) else -1, physicsClientId=self.client)
               for k, (a, b, color, width) in enumerate(segments)]
        for extra in old[len(new):]:
            p.removeUserDebugItem(extra, physicsClientId=self.client)
        self.lines[name] = new

    def _points(self, name, xyz, rgb, size):
        self.points[name] = p.addUserDebugPoints(xyz.tolist(), rgb.tolist(), pointSize=size,
                                                 replaceItemUniqueId=self.points.get(name, -1),
                                                 physicsClientId=self.client)

    def _labels(self, name, labels):
        old = self.labels.get(name, [-1] * len(labels))
        self.labels[name] = [p.addUserDebugText(text, list(pos), list(color), textSize=1.1, replaceItemUniqueId=item,
                                                physicsClientId=self.client)
                             for (pos, text, color), item in zip(labels, old)]

    def plume(self, segs, rgb, legend):
        """Isolines (viz/plume.py) as dots, with a colour bar and its labels."""
        pos, labels = legend
        t = np.linspace(0, 1, POINTS_PER_SEG)[None, :, None]
        dots = (segs[:, :1] + t * (segs[:, 1:] - segs[:, :1])).reshape(-1, 3)
        bar = (pos[:, None] + 0.04 * DITHER[None]).reshape(-1, 3)
        colors = np.vstack([np.repeat(rgb, POINTS_PER_SEG, 0),
                            np.repeat([c for _, _, c in labels[:len(pos)]], len(DITHER), 0)])
        self._points("plume", np.vstack([dots, bar]), colors, 3)
        self._labels("plume", labels)

    def overlay(self, smoke, arrows, legend):
        """Live air (viz/overlay.py): smoke as dots (no transparency here, so faded tracers blend into the
        background), arrows as a line with a two-line head, and a speed colour bar. Arguments as in
        mujoco_view.View.overlay."""
        x0, y0, z0, vmax = legend
        swatches = np.column_stack([np.full(6, x0), np.full(6, y0), z0 + 0.04 * np.arange(6)])
        dots = (swatches[:, None] + 0.012 * DITHER[None]).reshape(-1, 3)
        colors = np.repeat(ramp(np.linspace(0, 1, 6), RAMP_LIGHT), len(DITHER), 0)
        if smoke is not None and len(smoke[0]):
            points, speed, alpha, _ = smoke
            dots = np.vstack([dots, points])
            colors = np.vstack([colors, BACKGROUND + alpha[:, None] * (ramp(speed, RAMP_LIGHT) - BACKGROUND)])
        self._points("overlay", dots, colors, 4)

        segments = []
        for starts, ends, rgba, width in arrows:
            for a, b in zip(starts, ends):
                length = np.linalg.norm(b - a)
                if length < 1e-3:
                    continue
                u, head = (b - a) / length, min(length, 0.04)
                side = np.cross(u, [0, 0, 1] if abs(u[2]) < 0.9 else [1, 0, 0])
                side *= 0.25 * head / np.linalg.norm(side)
                style = (INK if rgba is THRUST_RGBA else rgba[:3], 4 if width > 0.004 else 2)
                segments += [(a, b, *style), (b, b - 0.3 * head * u + side, *style), (b, b - 0.3 * head * u - side, *style)]
        self._lines("overlay", segments)
        self._labels("overlay", [(swatches[0] + [0.05, 0, 0], "0 m/s", INK),
                                 (swatches[5] + [0.05, 0, 0], f"{vmax:g} m/s", INK),
                                 *((swatches[5] + [0, 0, 0.08 + 0.06 * k], text, INK) for k, text in enumerate(
                                     ("wake smoke: air speed", "orange arrow: the air's force", "black arrows: rotor thrust")))])

    def close(self):
        if self.video is not None and p.isConnected(self.client):
            p.stopStateLogging(self.video, physicsClientId=self.client)
        self.video = None
