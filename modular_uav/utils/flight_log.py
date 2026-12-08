"""Flight log for any backend, on top of the shared Logger (utils/Logger.py).

Samples every module at cfg.log_rate Hz in Logger's 20-float state layout:
pos (world, m), quat (x, y, z, w), roll/pitch/yaw (rad, extrinsic xyz), vel (world, m/s),
body rates (body frame, rad/s; upstream PyBullet logs world-frame rates here), rotor RPM.
Control targets: target position (world, m), the rest zero.
When the run records replay layers (field `layers`, all by default; config/loader.recorded_layers) every call
also goes to viz/export.Replay (frames at replay_rate for task: replay); with layers none nothing else runs.
Either way the log is unchanged: recording only reads the simulation.
"""
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.utils.Logger import Logger


class FlightLog:
    def __init__(self, cfg, n, freq, duration, missions=()):
        """n modules, freq: Hz of log() calls, duration: s, expected (preallocates); missions: the dock
        task's missions (phases for the replay), if any."""
        self.on = cfg.plot or cfg.save_log
        self.replay = None
        from modular_uav.config.loader import recorded_layers
        layers = recorded_layers(cfg)
        if layers:
            from modular_uav.viz.export import Replay
            self.replay = Replay(cfg, n, freq, missions, layers)
        self.cfg, self.n, self.freq = cfg, n, freq
        self.every = max(1, int(round(freq / cfg.log_rate)))
        if self.on:
            self.physics_samples = []
            self.logger = Logger(logging_freq_hz=cfg.log_rate, output_folder=cfg.output_folder, num_drones=n,
                                 duration_sec=int(np.ceil(duration)) + 1)

    def log(self, k, sim, rpm, targets):
        """k: call index, rpm: (n, 4), targets: (n, 3) target positions, m."""
        if self.replay is not None:
            self.replay.record(k, sim, rpm, targets)
        if not self.on or k % self.every:
            return
        t = k / self.freq
        advanced = getattr(sim, "advanced", None)
        if advanced is not None:
            self.physics_samples.append({"time_s": t, **advanced.diagnostics})
        for i in range(self.n):
            pos, vel, R, w = sim.true_state(i)        # the log records what really happened
            state = np.hstack([pos, sim.quat_xyzw(i), Rotation.from_matrix(R).as_euler("xyz"), vel, w, rpm[i]])
            self.logger.log(drone=i, timestamp=t, state=state, control=np.hstack([targets[i], np.zeros(9)]))

    def finish(self):
        if self.replay is not None:
            self.replay.finish()
        if not self.on:
            return
        lg = self.logger
        k = int(lg.counters.min())                  # drop unused preallocated samples
        lg.timestamps, lg.states, lg.controls = lg.timestamps[:, :k], lg.states[:, :, :k], lg.controls[:, :, :k]
        if self.cfg.save_log:
            lg.save()
            if self.physics_samples:
                from modular_uav.config.fields import FIELDS
                metadata = {f.name: getattr(self.cfg, f.name) for f in FIELDS
                            if f.group in ("physics", "module", "run")}
                path = Path(self.cfg.output_folder) / ("physics-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + ".json")
                path.write_text(json.dumps({"config": metadata, "samples": self.physics_samples}, indent=2)+"\n")
            print(f"flight log saved in {self.cfg.output_folder}/")
        if self.cfg.plot:
            lg.plot()
