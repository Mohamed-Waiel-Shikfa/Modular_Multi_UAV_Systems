"""L1 post-dock module PIDs, without an assembly state estimate or wrench allocator.

All modules receive their assigned world trajectory and heading, fixed before flight.
The decentralised API accepts exactly ONE module's state, target and PID. Distributed
coordination adds messages (position/velocity tracking errors) along docking edges.
No module receives a CoM, global attitude, other modules' integrals or rotor commands.
Rigid docking and mission phase supervision are shared with the L0 baseline.
"""
import numpy as np


def local_arguments(state, target, yaw, velocity, acceleration):
    """Own pose/velocity feedback (including local attitude/rates), own reference only."""
    return (*state, target, yaw, velocity, acceleration)


def neighbour_corrections(errors, velocity_errors, pairs, kp, kd):
    """Symmetric edge exchange: correction sums to zero, no central mean/leader.

    Divide every edge by maximum graph degree, preserving momentum balance even on
    irregular graphs. Messages are evaluated from the same pre-step snapshot.
    """
    delta = np.zeros_like(errors)
    degree = np.zeros(len(errors), dtype=int)
    for i, j in pairs:
        degree[i] += 1
        degree[j] += 1
    norm = max(1, int(degree.max(initial=0)))
    for i, j in pairs:
        edge = (kp * (errors[j] - errors[i]) + kd * (velocity_errors[j] - velocity_errors[i])) / norm
        delta[i] += edge
        delta[j] -= edge
    return delta


def commands(executor, controllers, states, slots, yaws, position, velocity, acceleration, pairs=(), kp=0, kd=0):
    """N independent calls. Empty pairs is the strictly no-message decentralised mode."""
    targets = position + slots
    correction = np.zeros_like(targets)
    if pairs:
        errors = np.array([s[0] - target for s, target in zip(states, targets)])
        velocity_errors = np.array([s[1] - velocity for s in states])
        correction = neighbour_corrections(errors, velocity_errors, pairs, kp, kd)
    args = [local_arguments(s, target, yaw, velocity, acceleration + corr)
            for s, target, yaw, corr in zip(states, targets, yaws, correction)]
    return executor(controllers, args)
