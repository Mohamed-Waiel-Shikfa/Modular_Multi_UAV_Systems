"""task: hover. One module (caged or bare, per cfg.cage) hovers at hover_target.

hover_controller: stock (the realism: ideal default) flies the simulator's own stock PID, gains
untouched: DSLPIDControl in PyBullet, PIDControl in MuJoCo, at hover_ctrl_freq (physics at freq, the
RPM held between control steps); it checks that the cage model flies with the stock controller.
geometric (the realism: full default) flies the project's geometric controller (dock/controller.py,
module_wn, every physics step) on the onboard estimate, its target ramped from the start over rise_t
like a firmware takeoff: the stock PID has no roll/pitch integral and
runs at 48 Hz, so it cannot trim the torque biases of real unit spread behind a 72 ms rotor lag
(docs/dev/realism/realism_control.md). Passes if the final position error is below hover_tol.
"""
import copy
import time
from pathlib import Path

import numpy as np

from modular_uav import sims
from modular_uav.config.loader import recorded_layers
from modular_uav.dock.mission import start_height
from modular_uav.utils.flight_log import FlightLog


def run(cfg):
    if cfg.sim == "both":                     # no trace to compare here: run in each, pass if both pass
        codes = []
        for name in ("pybullet", "mujoco"):
            c = copy.copy(cfg)
            c.sim = name
            if recorded_layers(cfg):
                c.output_folder = str(Path(cfg.output_folder) / name)
            if cfg.summary_json:
                c.summary_json = str(Path(cfg.summary_json).with_suffix(f".{name}.json"))
            print(f"\n===== {name} =====")
            codes.append(run(c))
        return max(codes)
    t0 = time.perf_counter()
    target = np.array(cfg.hover_target, float)
    sim = sims.make(cfg, [[0.0, 0.0, start_height(cfg)]])
    if cfg.hover_controller == "geometric":
        from modular_uav.dock.controller import YAW_SIGN, Controller
        d = sim.drone(0)
        geo = Controller(cfg, d.ROTORS, YAW_SIGN * d.KM / d.KF, d.M, d.J, d.G, d.KF * d.MAX_RPM ** 2,
                         cfg.module_wn, 1 / cfg.freq)
        hold = 1

        p0 = sim.true_state(0)[0].copy()

        def pid(i, dt, tgt, t=0.0):                       # takeoff ramp over rise_t, like the dock approach
            f = min(t / cfg.rise_t, 1.0)
            return np.sqrt(geo(*sim.state(i), p0 + f * (tgt - p0), 0.0) / d.KF)
    else:
        pid = sim.stock_pid()
        hold = cfg.freq // cfg.hover_ctrl_freq
    flog = FlightLog(cfg, 1, cfg.freq, cfg.hover_duration)
    every = int(round(cfg.print_every * cfg.freq))
    rpm = np.zeros(4)
    for k in range(int(cfg.hover_duration * cfg.freq)):
        if k % hold == 0:
            rpm = np.asarray(pid(0, hold / cfg.freq, target, k / cfg.freq) if cfg.hover_controller == "geometric"
                             else pid(0, hold / cfg.freq, target), float)
        flog.log(k, sim, rpm[None], target[None])
        sim.step(rpm[None])
        if every and k % every == every - 1:
            print(f"t={(k + 1) / cfg.freq:5.2f}s pos={np.round(sim.true_state(0)[0], 3)}")
    err = np.linalg.norm(sim.true_state(0)[0] - target)
    sim.close()
    flog.finish()
    ok = err < cfg.hover_tol
    check = f"{cfg.cage} cage on {cfg.sim} ({cfg.hover_controller} controller): final position error {100 * err:.1f} cm (< {100 * cfg.hover_tol:g} cm)"
    print(f"\n  [{'PASS' if ok else 'FAIL'}] {check}")
    if cfg.summary_json:                                   # evidence harness (utils/run_summary.py)
        from modular_uav.utils import run_summary
        run_summary.write(cfg, {check: ok}, [dict(name="", n=1, log={"final": {"err_cm": 100 * err}}, checks={check: ok},
                                                  phases={"HOVER": [0.0, cfg.hover_duration]})],
                          time.perf_counter() - t0, sim, 0 if ok else 1)
    return 0 if ok else 1
