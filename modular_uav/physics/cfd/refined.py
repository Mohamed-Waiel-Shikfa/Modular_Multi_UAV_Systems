"""Two-way nested MAC grids with conservative normal-flux transfer.

The outer grid solves full Navier–Stokes over the significant wake. A fixed
fine patch follows the modules. The coarse predictor supplies fine boundary
velocities; a Neumann fine projection holds their flux. Area-average restriction
then preserves coarse continuity, including at the coarse/fine interface.
"""

import numpy as np

from modular_uav.physics.cfd.flow import MACGrid


class RefinedGrid:
    def __init__(self, origin, shape, spacing, cfg, fine_origin, fine_shape, old=None, wind=None):
        self.h = spacing
        self.origin = np.asarray(origin)
        self.shape = shape
        self.cfg = cfg
        self.ratio = cfg.ns_farfield_ratio
        args = (
            cfg.air_density,
            cfg.air_viscosity,
            cfg.wind_mean if wind is None else wind,
            cfg.ns_backend,
            cfg.ns_threads,
            cfg.ns_timestep,
        )
        same = lambda g, o, s: g.shape == s and np.allclose(g.origin, o)
        if isinstance(old, RefinedGrid) and same(old.coarse, origin, shape):
            self.coarse = old.coarse
        else:
            outer = list(args)
            if cfg.ns_farfield_backend != "same":
                outer[3] = cfg.ns_farfield_backend
            self.coarse = MACGrid(origin, shape, spacing, *outer, fft_workers=cfg.ns_fft_threads)
        if isinstance(old, RefinedGrid) and same(old.fine, fine_origin, fine_shape):
            self.fine = old.fine
        else:
            self.fine = MACGrid(
                fine_origin, fine_shape, cfg.ns_spacing, *args, boundary="coupled", fft_workers=cfg.ns_fft_threads
            )
        self._build_transfer()
        self.time = self.coarse.time
        self.last_cfl = 0.0
        self.retries = 0
        self.boundary_speed = 0.0
        self.divergence_rms = 0.0

    @property
    def cells(self):
        return self.coarse.cells + self.fine.cells

    @property
    def device(self):
        return self.fine.device

    def _build_transfer(self):
        coarse, fine = self.coarse, self.fine
        self._surface = []
        for axis, u in enumerate(fine.u):
            mask = np.zeros(u.shape, dtype=bool)
            for d in range(3):
                lo, hi = [slice(None)] * 3, [slice(None)] * 3
                lo[d], hi[d] = 0, -1
                mask[tuple(lo)] = True
                mask[tuple(hi)] = True
            coordinates = np.array(np.nonzero(mask)).T
            points = fine.origin + fine.h * (coordinates + fine.offsets[axis])
            x = (points - coarse.origin) / coarse.h
            # Normal component is face-centred, tangential coordinates are in
            # parent cells. Centred slopes have zero mean over each parent face.
            base = np.floor(x).astype(int)
            normal = x[:, axis]
            base[:, axis] = np.floor(normal + 1e-10).astype(int)
            normal_fraction = normal - base[:, axis]
            normal_fraction[np.abs(normal_fraction) < 1e-10] = 0
            fractions = x - base - 0.5
            fractions[:, axis] = normal_fraction
            indices, weights = [], []
            dims = np.array(coarse.u[axis].shape)
            for side in (0, 1):
                parent = base.copy()
                parent[:, axis] += side
                scale = (1 - normal_fraction) if side == 0 else normal_fraction

                def append(at, w):
                    at = np.clip(at, 0, dims - 1)
                    indices.append(np.ravel_multi_index(at.T, dims))
                    weights.append(w)

                append(parent, scale)
                for d in range(3):
                    if d == axis:
                        continue
                    for direction in (-1, 1):
                        at = parent.copy()
                        at[:, d] += direction
                        append(at, scale * fractions[:, d] * (direction * 0.5))
            self._surface.append(
                (
                    tuple(coordinates.T),
                    *map(fine.xp.asarray, (np.array(indices), np.array(weights), np.ravel_multi_index(coordinates.T, u.shape))),
                )
            )
        self._offset = np.rint((fine.origin - coarse.origin) / coarse.h).astype(int)
        self._counts = np.array(fine.shape) // self.ratio

    def prolong_boundary(self):
        for axis, (where, indices, weights, flat) in enumerate(self._surface):
            if self.fine.native is not None:
                self.fine.native.mac_prolong(
                    len(flat), len(indices), flat, indices, weights, self.coarse.u[axis], self.fine.u[axis]
                )
            else:
                self.fine.u[axis][where] = (self.coarse.u[axis].reshape(-1)[indices] * weights).sum(0)

    def restrict(self):
        ratio = self.ratio
        for axis, u in enumerate(self.fine.u):
            if self.fine.native is not None:
                self.fine.native.mac_restrict(
                    *self.coarse.u[axis].shape, *u.shape, axis, ratio, *self._offset, u, self.coarse.u[axis]
                )
                continue
            sample = [slice(None)] * 3
            sample[axis] = slice(None, None, ratio)
            values = u[tuple(sample)]
            counts = self._counts.copy()
            counts[axis] += 1
            factors = np.full(3, ratio)
            factors[axis] = 1
            reshape = tuple(x for pair in zip(counts, factors) for x in pair)
            restricted = values.reshape(reshape).mean(axis=(1, 3, 5))
            where = tuple(slice(a, a + n) for a, n in zip(self._offset, counts))
            self.coarse.u[axis][where] = restricted

    def advance(self, dt, points, forces, widths, cfl=1.0, max_substeps=16):
        outer = self.coarse.advance(dt, points, forces, widths, cfl, max_substeps)
        self.prolong_boundary()
        inner = self.fine.advance(dt, points, forces, widths, cfl, max_substeps)
        self.restrict()
        self.divergence_rms = max(self.fine.divergence_rms, self.coarse.measure_divergence())
        self.boundary_speed = self.coarse.boundary_speed
        self.last_cfl = max(self.fine.last_cfl, self.coarse.last_cfl)
        self.retries = self.fine.retries + self.coarse.retries
        self.time = self.coarse.time
        return max(outer, inner)

    def sample(self, points):
        points = np.asarray(points)
        out = self.coarse.sample(points)
        inside = np.all(
            (points >= self.fine.origin) & (points <= self.fine.origin + np.array(self.fine.shape) * self.fine.h),
            axis=1,
        )
        out[inside] = self.fine.sample(points[inside])
        return out

    def active_bounds(self, threshold):
        return self.coarse.active_bounds(threshold)

    def inherit(self, old):
        coarse = old.coarse if isinstance(old, RefinedGrid) else old
        if self.coarse is not coarse:
            self.coarse.inherit(coarse)
        if isinstance(old, RefinedGrid) and self.fine is not old.fine:
            # Fill newly exposed fine cells from the existing outer solution
            # before preserving the overlapping fine wake.
            for axis, u in enumerate(self.fine.u):
                points = self.fine.origin + self.fine.h * (
                    np.moveaxis(np.indices(u.shape), 0, -1).reshape(-1, 3) + self.fine.offsets[axis]
                )
                u[:] = self.fine.xp.asarray(self.coarse.sample(points)[:, axis].reshape(u.shape))
            self.fine.inherit(old.fine)
        self.prolong_boundary()
        self.fine.project(1.0)
        self.time = self.coarse.time
