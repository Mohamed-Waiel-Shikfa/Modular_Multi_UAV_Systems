"""The plan that ros2/dock_pair.py flies: two modules rise, close in, dock, hover and land.

It needs no ROS 2, so the tests can fly the same plan without it. World frame, m, s."""
import numpy as np

SLOTS = np.array([[-0.06, 0.0, 1.0], [0.06, 0.0, 1.0]])     # m, docked: 12 cm cages side by side, 1 m up
LANDED = SLOTS - [0.0, 0.0, 1.05]                           # m, under the ground, or they float on their ground effect
RISE, CLOSE, HOVER, DESCEND = 3.0, 4.0, 4.0, 4.0            # s
NEAR = 0.02                                                 # m, distance to the docked position at which to dock


def glide(t, seconds, start, end):
    """From start to end in `seconds`, at rest at both -> position, velocity, acceleration at time t."""
    s, turn = np.clip(t / seconds, 0, 1), 2 * np.pi
    way = end - start
    return (start + way * (s - np.sin(turn * s) / turn), way * (1 - np.cos(turn * s)) / seconds,
            way * turn * np.sin(turn * s) / seconds ** 2)


class PairPlan:
    def __init__(self):
        self.t0 = self.ground = self.docked = None          # s, start; (2, 3) m, where they stood; s, docking

    def time_to_dock(self, t, positions):
        """Whether to send the docking command at time t. positions: (2, 3) m, where the modules report to be."""
        if self.ground is None:
            self.t0, self.ground = t, np.array(positions)
        gap = np.linalg.norm((positions[1] - positions[0]) - (SLOTS[1] - SLOTS[0]))
        return self.docked is None and t - self.t0 > RISE and gap < NEAR

    def setpoints(self, t):
        """(position, velocity, acceleration), each (2, 3), for time t."""
        above = np.column_stack([self.ground[:, :2], SLOTS[:, 2]])
        if t - self.t0 < RISE:
            return glide(t - self.t0, RISE, self.ground, above)
        if self.docked is None or t < self.docked + HOVER:
            return glide(t - self.t0 - RISE, CLOSE, above, SLOTS)
        return glide(t - self.docked - HOVER, DESCEND, SLOTS, LANDED)
