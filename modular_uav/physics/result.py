"""What one physics step worked out, besides the new state.

sims/base.py builds a StepResult in every physics step, under both presets, and keeps the last one in `sim.result`.
The recorder, the live overlays and the run summary read it. None of it feeds back into the flight, except `rpm`:
the fitted air model uses the rotor speeds of the step before.
"""
from dataclasses import dataclass

import numpy as np


class ModelLimit(RuntimeError):
    """The state left the range a model is valid for, or its budget. The runner ends the flight and keeps its replay."""
    kind = "model limit"              # what the reason in the log starts with


class NotFinite(ModelLimit):
    """A force, or the state it led to, is not a finite number, or so large that the engine gives up."""
    kind = "crashed"

    def __init__(self):
        super().__init__("a position or force is not a number")


@dataclass
class StepResult:
    """N modules with 4 rotors each. World frame and SI units unless noted."""
    command: np.ndarray               # (N, 4) RPM, asked for by the controller
    rpm: np.ndarray                   # (N, 4) RPM, what the rotors turned at
    rotor_pos: np.ndarray             # (N, 4, 3) m
    axes: np.ndarray                  # (N, 4, 3) unit vectors along each thrust
    thrust: np.ndarray                # (N, 4) N
    still_thrust: np.ndarray          # (N, 4) N, the same rotors at the same speed, alone in still air
    yaw: np.ndarray                   # (N, 4) N m, reaction torque of each rotor on its module, about body z
    rotor_force: np.ndarray           # (N, 4, 3) N, everything that acts at a rotor: thrust, drag, imbalance
    body_air: np.ndarray              # (N, 3) N, the air on frames and cages
    wrench: np.ndarray                # (N, 6) N and N m about the centre of mass: the sum the engine gets
    rotor_drag: np.ndarray | None = None      # (N, 4, 3) N, the air's pull on each rotor across its axis
    welds: np.ndarray | None = None           # (N, 6) N and N m, compliant welds or latches
    battery: np.ndarray | None = None         # (N,) V
    current: np.ndarray | None = None         # (N,) A
    gyro: np.ndarray | None = None            # (N, 3) rad/s, body frame, as the estimator received it
    acc: np.ndarray | None = None             # (N, 3) m/s^2, body frame, same

    @property
    def air_force(self):
        """(N, 3) N, what the air does to each module beyond its rotors' thrust alone in still air."""
        out = self.body_air + np.einsum("nr,nrk->nk", self.thrust - self.still_thrust, self.axes)
        return out if self.rotor_drag is None else out + self.rotor_drag.sum(axis=1)

    def add(self, wrench, body_air):
        """Add a load (N, 6) and the part of its force (N, 3) that is the air's."""
        self.wrench = self.wrench + wrench
        self.body_air = self.body_air + body_air
