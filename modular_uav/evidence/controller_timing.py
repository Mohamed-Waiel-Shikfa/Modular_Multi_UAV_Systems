"""How long the controllers take, by structure size. No physics, near-hover states.

    python -m modular_uav.evidence.controller_timing

Two costs that are easy to mix up (docs/dev/performance.md):
  on each drone   one module's own work: seeing the assembly from its pose, and its share of the control
  on one machine  the work of all modules together, as a simulation has to do it
Each number is the best of many repeats, in microseconds per control step, so other work on the machine matters little.
"compiled" leaves out the Python call around the compiled code, as a drone's own computer would.
"""
import time

import numpy as np
import warp as wp

from modular_uav.config import load
from modular_uav.control.geometric import Controller
from modular_uav.models.drone import YAW_SIGN, constants

SIZES = (4, 9, 16, 64, 144, 256)


def grid(n, realism="full"):
    """(centralised controller, slots) of a square box grid of n modules, 12 cm apart."""
    side = int(round(np.sqrt(n)))
    slots = 0.12 * np.array([[i % side, i // side, 0] for i in range(n)], float)
    slots -= slots.mean(0)
    cfg = load(["--realism", realism])
    drone = constants(cfg)
    m = drone.mass + 0.003
    J = np.diag([2.4e-5 * n + m * (slots[:, k] ** 2).sum() for k in (1, 0)] + [3.7e-5 * n + m * (slots ** 2).sum()])
    xy = np.vstack([p[:2] + drone.ROTORS for p in slots])
    return Controller(cfg, xy, np.tile(YAW_SIGN * drone.KM / drone.KF, n), n * m, J,
                      drone.MAX_THRUST, 2.5, 1 / 480, rolloff_hz=20), slots


def best(f, repeats=300, inner=20):
    """us per call, the fastest of `repeats` batches."""
    f()
    out = np.inf
    for _ in range(repeats):
        t = time.perf_counter_ns()
        for _ in range(inner):
            f()
        out = min(out, time.perf_counter_ns() - t)
    return out / inner / 1e3


def compiled(c):
    """us per step of the compiled work alone, without the Python that hands it the states."""
    def step():
        c.i_err[:] = c.iR[:] = 0                             # or they wind up over the repeats, into other branches
        wp.capture_launch(c._step)
    return best(step)


def measure(n):
    whole, slots = grid(n)
    pos, Q = slots + [0.01, 0.02, 1.0], np.tile(np.eye(3), (n, 1, 1))
    side = int(round(np.sqrt(n)))
    pairs = np.array([(i, j) for i in range(n) for j in (i + 1, i + side) if j < n and (j - i == side or j % side)])
    parts, talking = whole.split(4, 0.6, slots, Q), whole.split(4, 0.6, slots, Q, pairs, 4.0, 2.0)
    one = grid(1)[0].split(4, 0.6, slots[:1], Q[:1])
    states = pos, np.full((n, 3), 0.02), Q, np.full((n, 3), 0.05)
    setpoint = np.array([0, 0, 1.0]), 0.0, np.zeros(3), np.zeros(3)
    return dict(modules=n, central=best(lambda: whole(pos.mean(0), states[1][0], Q[0], states[3][0], *setpoint)),
                drone=best(lambda: one(*(x[:1] for x in states), *setpoint)), all_modules=best(lambda: parts(*states, *setpoint)),
                with_messages=best(lambda: talking(*states, *setpoint)), central_compiled=compiled(whole), drone_compiled=compiled(one),
                all_compiled=compiled(parts))


def main():
    head = ("modules", "centralised", "one drone, decentralised", "all, decentralised", "all, distributed",
            "centralised, compiled", "one drone, compiled", "all, compiled")
    print("| " + " | ".join(head) + " |\n|" + "---|" * len(head))
    for n in SIZES:
        print("| " + " | ".join(f"{v}" if k == "modules" else f"{v:.1f}" for k, v in measure(n).items()) + " |")


if __name__ == "__main__":
    main()
