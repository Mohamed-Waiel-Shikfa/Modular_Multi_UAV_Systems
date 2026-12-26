"""Flight log of a run: a numpy file (save_log), plots (plot), and the replay recording (layers).

At log_rate Hz it samples the truth of every module, 16 numbers each, in this order:

    pos (world, m)  vel (world, m/s)  roll pitch yaw (rad, extrinsic xyz)  body rates (rad/s)  rotor RPM

The file holds timestamps (N, T), states (N, 16, T) and controls (N, 12, T): the target position, then
zeros. Logging only reads the simulation, so it never changes a flight.
"""
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.config.fields import FIELDS
from modular_uav.config.resolve import recorded_layers

PLOTS = ["x (m)", "y (m)", "z (m)", "vx (m/s)", "vy (m/s)", "vz (m/s)", "roll (rad)", "pitch (rad)", "yaw (rad)",
         "wx (rad/s)", "wy (rad/s)", "wz (rad/s)", "rotor 0 (RPM)", "rotor 1 (RPM)", "rotor 2 (RPM)", "rotor 3 (RPM)"]


class FlightLog:
    def __init__(self, cfg, n, freq, missions=()):
        """n modules; freq: Hz of log() calls; missions: the dock task's missions, for the replay's phases."""
        self.cfg, self.n, self.freq, self.missions = cfg, n, freq, missions
        self.on = cfg.plot or cfg.save_log
        self.every = max(1, int(round(freq / cfg.log_rate)))
        self.times, self.states, self.targets, self.physics_samples = [], [], [], []
        self.replay = None
        layers = recorded_layers(cfg)
        if layers:
            from modular_uav.viz.export import Replay
            self.replay = Replay(cfg, n, freq, missions, layers)

    def log(self, k, sim, rpm, targets):
        """k: call index, rpm: (n, 4), targets: (n, 3) target positions, m."""
        if self.replay is not None:
            self.replay.record(k, sim, rpm, targets)
        if not self.on or k % self.every:
            return
        t = k / self.freq
        self.physics_samples.append({"time_s": t, **sim.diagnostics})
        pos, vel, R, w = sim.true_states()
        self.times.append(t)
        self.states.append(np.hstack([pos, vel, Rotation.from_matrix(R).as_euler("xyz"), w, rpm]))
        self.targets.append(np.array(targets, float))

    def stopped(self, k, reason):
        """The physics cannot go on after call k: say why, and mark it in the replay, which is kept up to here."""
        t, reason = k / self.freq, f"{reason.kind}: {reason}"
        print(f"t={t:5.2f}s STOPPED: {reason}")
        reason = reason.split(". ")[0]                       # the summary carries the first sentence
        for m in self.missions:
            if not m.done:
                m.log.setdefault("stopped", dict(t=t, phase=m.phase, reason=reason))
                if m.phase == "HOME":
                    m.log["home"] = dict(t=t, landed=0, of=m.N, reason=reason)
        if self.replay is not None:
            self.replay.events.append(dict(t=round(t, 4), label="STOPPED", mission=None))

    def finish(self):
        if self.replay is not None:
            for n, m in enumerate(self.missions):            # only missions that were given up have any
                if m.events:
                    self.replay.events += [dict(t=round(t, 4), label=label, mission=n) for t, label in m.events]
                    self.replay.events.sort(key=lambda e: e["t"])
            self.replay.finish()
        if not self.on or not self.times:
            return
        if self.cfg.save_log:
            self._save()
        if self.cfg.plot:
            self._plot()

    def _save(self):
        folder = Path(self.cfg.output_folder)
        folder.mkdir(parents=True, exist_ok=True)
        targets = np.stack(self.targets, axis=2)
        with open(folder / f"save-flight-{datetime.now():%m.%d.%Y_%H.%M.%S}.npy", "wb") as f:
            np.savez(f, timestamps=np.tile(self.times, (self.n, 1)), states=np.stack(self.states, axis=2),
                     controls=np.concatenate([targets, np.zeros((self.n, 9, len(self.times)))], axis=1))
        if self.physics_samples:
            config = {f.name: getattr(self.cfg, f.name) for f in FIELDS}
            path = folder / f"physics-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}.json"
            path.write_text(json.dumps({"config": config, "samples": self.physics_samples}, indent=2) + "\n")
        print(f"flight log saved in {folder}/")

    def _plot(self):
        import matplotlib.pyplot as plt
        states = np.stack(self.states, axis=2)
        fig, axes = plt.subplots(8, 2, sharex=True, figsize=(12, 14), layout="constrained")
        for k, (ax, label) in enumerate(zip(axes.T.flat, PLOTS)):
            ax.plot(self.times, states[:, k].T)
            ax.set_ylabel(label)
        for ax in axes[-1]:
            ax.set_xlabel("time (s)")
        if self.n <= 10:
            fig.legend([f"module {i}" for i in range(self.n)], loc="outside right upper")
        plt.show()
