"""task: hover. One module (caged or bare, per cfg.cage) hovers at hover_target.

hover_controller: stock (the realism: ideal default) flies the stock Crazyflie PID
(control/stock_pid.py), gains untouched, at hover_ctrl_freq (physics at freq, the RPM held between
control steps); it checks that the cage model flies with the stock controller.
geometric (the realism: full default) flies the project's geometric controller (control/geometric.py,
module_wn, every physics step) on the onboard estimate, its target ramped from the start over rise_t
like a firmware takeoff: the stock PID has no roll/pitch integral and
runs at 48 Hz, so it cannot trim the torque biases of real unit spread behind a 72 ms rotor lag
(docs/dev/realism/control.md). Passes if the final position error is below hover_tol.
"""
import time

import numpy as np

from modular_uav import sims
from modular_uav.control.geometric import Controller
from modular_uav.dock.mission import hover_point, start_height
from modular_uav.models.drone import YAW_SIGN
from modular_uav.physics.result import ModelLimit
from modular_uav.utils.flight_log import FlightLog


def controller(cfg, sim):
    """command(k) -> (1, 4) RPM of control step k: module 0 of sim flies to hover_target on hover_controller."""
    target = hover_point(cfg)
    if cfg.hover_controller == "stock":
        pid, hold, rpm = sim.stock_pid(), cfg.freq // cfg.hover_ctrl_freq, np.zeros((1, 4))

        def command(k):
            if k % hold == 0:
                rpm[0] = pid(0, hold / cfg.freq, target)
            return rpm.copy()
        return command
    d = sim.drone(0)
    geometric = Controller(cfg, d.ROTORS, YAW_SIGN * d.KM / d.KF, d.M, d.J, d.KF * d.MAX_RPM ** 2,
                           cfg.module_wn, 1 / cfg.freq, rolloff_hz=cfg.module_rolloff_hz)
    start = sim.true_state(0)[0].copy()

    def command(k):                                       # take-off ramp over rise_t, like the dock approach
        rise = min(k / cfg.freq / cfg.rise_t, 1.0)
        return np.sqrt(geometric(*sim.states(), start + rise * (target - start), 0.0) / d.KF)
    return command


def run(cfg):
    if not isinstance(cfg.sim, str):          # no trace to compare here: fly in each engine, pass if all pass
        return max([run(one) for one in sims.each(cfg)], default=1)
    t0 = time.perf_counter()
    target = hover_point(cfg)
    sim = sims.make(cfg, [[0.0, 0.0, start_height(cfg)]])
    command = controller(cfg, sim)
    flog = FlightLog(cfg, 1, cfg.freq)
    every = int(round(cfg.print_every * cfg.freq))
    stopped = False
    for k in range(int(cfg.hover_duration * cfg.freq)):
        rpm = command(k)
        flog.log(k, sim, rpm, target[None])
        try:
            sim.step(rpm)
        except ModelLimit as reason:
            flog.stopped(k, reason)
            stopped = True
            break
        if every and k % every == every - 1:
            print(f"t={(k + 1) / cfg.freq:5.2f}s pos={np.round(sim.true_state(0)[0], 3)}")
    err = np.linalg.norm(sim.true_state(0)[0] - target)
    sim.close()
    flog.finish()
    ok = err < cfg.hover_tol and not stopped
    check = f"{cfg.cage} cage on {cfg.sim} ({cfg.hover_controller} controller): final position error {100 * err:.1f} cm (< {100 * cfg.hover_tol:g} cm)"
    print(f"\n  [{'PASS' if ok else 'FAIL'}] {check}")
    if cfg.summary_json:                                   # evidence harness (utils/run_summary.py)
        from modular_uav.utils import run_summary
        run_summary.write(cfg, {check: ok}, [dict(name="", n=1, log={"final": {"err_cm": 100 * err}}, checks={check: ok},
                                                  phases={"HOVER": [0.0, cfg.hover_duration]})],
                          time.perf_counter() - t0, sim, 0 if ok else 1)
    return 0 if ok else 1
