"""How the modules and a simulated flow act on each other (`aero: navier_stokes`). Level: L2.

In every physics step the flow says how the air moves at every frame and piece of rod (look), the kernels work out the drag
from that like in any other flight, and every force on a module then enters the flow with the opposite sign (advance): rotor
thrust, rotor torque as a force couple, frame drag and rod drag. World frame.
"""
import numpy as np
import warp as wp

from modular_uav.batch import cages
from modular_uav.physics.cfd.flow import LocalFlow


class Flow:
    def __init__(self, sim):
        self.sim, self.cfg, self.flow = sim, sim.cfg, LocalFlow(sim.cfg)
        self.radii = np.array([max(t.radius, np.linalg.norm(t.vertices, axis=1).max() if len(t.vertices) else 0.0)
                               for t in (sim.mtypes[k] for k in sim.kinds)])
        p = sim.physics
        self.ends, self.owner = p.cages.rods.numpy(), p.cages.rod_owner.numpy()
        self.points, self.rods, self.frames = p.cages.point.numpy(), p.cages.air.numpy(), p.wings.air.numpy()

    @property
    def diagnostics(self):
        return self.flow.diagnostics

    def sample(self, points, t=None):
        """(K, 3) m/s at the points (K, 3) m, now."""
        return self.flow.sample(points)

    def close(self):
        self.flow.close()

    def look(self):
        """The air at the frames and rods, where they are now."""
        s, p = self.sim, self.sim.physics
        p.bodies.R.numpy()[:] = s.R
        wp.launch(cages.follow, p.M, [p.bodies, p.cages], device=p.device)
        wp.launch(cages.place, len(self.points), [p.bodies, p.cages], device=p.device)
        self.flow.configure(s.pos, s.R, self.radii, p.wings.wind.numpy() if self.cfg.wind != "off" else None)
        self.frames[:, 4] = self.flow.sample(s.pos)
        self.middles = self.points[self.ends].mean(axis=1)
        if len(self.middles):
            self.rods[:] = self.flow.sample(self.middles)

    def advance(self):
        """The forces of this step, on the air."""
        s, c, r, p = self.sim, self.cfg, self.sim.result, self.sim.physics
        half, n = c.ns_spacing / 2, s.n
        radius = p.wings.radius.numpy()[:, None]
        outer = r.axes[..., None] * r.axes[..., None, :]
        disk = ((radius / 2)[..., None, None] ** 2 * (np.eye(3) - outer)
                + np.maximum(half, radius / 5)[..., None, None] ** 2 * outer).reshape(-1, 3, 3)
        x = s.R[:, None, :, 0]                               # a force couple in each disk gives the air the reaction torque
        across = x - np.sum(x * r.axes, axis=-1, keepdims=True) * r.axes
        across /= np.linalg.norm(across, axis=-1, keepdims=True)
        arm, tangent = radius[..., None] / 2, np.cross(r.axes, across)
        rotors, modules = np.repeat(np.arange(n), 4), np.arange(n)
        frame = np.maximum(0.015 * s.vehicle.scale, half)[:, None, None]
        rods = p.cages.drag.numpy()
        dragged = r.body_air - np.stack([np.bincount(self.owner, rods[:, k], n) for k in range(3)], axis=1)      # N, the frames' part
        parts = [(r.rotor_pos, -r.thrust[..., None] * r.axes, disk, rotors),
                 *((r.rotor_pos + sign * arm * across, -sign * r.yaw[..., None] / (2 * arm) * tangent, disk, rotors) for sign in (-1, 1)),
                 (s.pos, -dragged, np.eye(3) * frame ** 2, modules),
                 (self.middles, -rods, np.broadcast_to(np.eye(3) * half ** 2, (len(rods), 3, 3)), self.owner)]
        points, forces, widths, owners = zip(*parts)
        self.flow.advance(p.dt, np.concatenate([x.reshape(-1, 3) for x in points]), np.concatenate([x.reshape(-1, 3) for x in forces]),
                          np.concatenate(widths), np.concatenate(owners))
