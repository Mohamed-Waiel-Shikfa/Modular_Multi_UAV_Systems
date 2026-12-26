"""Local 3-D incompressible Navier–Stokes on a staggered MAC grid.

Operator split: semi-Lagrangian self-advection, explicit molecular viscosity,
normalised actuator/drag body forces, pressure projection. Pressure is solved
with separable direct sine/cosine transforms, using the SAME discrete D/G
operators as continuity. Open faces have zero gauge pressure; the ground has
zero normal flow (slip wall). No periodic wrap, turbulence closure, or blades.
"""

import math
import warnings

import numpy as np
from scipy.fft import dct, dctn, dstn, idct, idctn, idstn
from scipy.ndimage import map_coordinates
from scipy.spatial import cKDTree

from modular_uav.physics.cfd import cuda
from modular_uav.physics.result import ModelLimit


class FlowBudgetError(ModelLimit):
    pass


class MACGrid:
    def __init__(
        self,
        origin,
        shape,
        spacing,
        density=1.225,
        viscosity=1.5e-5,
        wind=(0, 0, 0),
        backend="numpy",
        workers=1,
        timestep="checked",
        boundary="open",
        fft_workers=1,
    ):
        self.origin, self.shape = np.asarray(origin, float), tuple(shape)
        self.h, self.rho, self.nu = spacing, density, viscosity
        self.wind = np.asarray(wind, float)
        self.ground = abs(self.origin[2]) < 1e-10
        self.neumann = boundary == "coupled"
        self.offsets = [np.array([0 if j == i else 0.5 for j in range(3)]) for i in range(3)]
        self.native = self.gpu = self.solve = self.device = None      # device: name of the graphics card, if any
        self.xp = xp = cuda.arrays() if backend == "cuda" else np      # what holds the grid's arrays
        self.u, self.coords = [], []
        for i in range(3):
            s = np.array(shape)
            s[i] += 1
            self.u.append(xp.full(tuple(s.tolist()), float(self.wind[i])))
            if backend == "numpy":
                self.coords.append(np.indices(s, dtype=float))
        self.pressure = xp.zeros(shape)
        self._eigen = np.zeros(shape)
        for axis, n in enumerate(shape):
            k = np.arange(n) + (0 if self.neumann else 0.5 if axis == 2 and self.ground else 1)
            eig = -4 * np.sin(np.pi * k / (2 * n)) ** 2 / spacing**2
            s = [1, 1, 1]
            s[axis] = n
            self._eigen += eig.reshape(s)
        self._inverse_eigen = np.divide(1.0, self._eigen, out=np.zeros_like(self._eigen), where=self._eigen != 0)
        self.time, self.boundary_speed, self.divergence_rms = 0.0, 0.0, 0.0
        self.workers = workers
        self.fft_workers = fft_workers
        self.timestep = timestep
        self.last_cfl, self.retries = 0.0, 0
        self._last_peak_velocity = None
        if backend == "cuda":
            self.native, self.solve = cuda.library(), cuda.pressure_solver(self)
            self.device = self.native.device
        elif backend != "numpy":
            from modular_uav.physics.cfd.native import library

            self.native = library()
        if self.native is not None:
            self._advection = [xp.empty_like(u) for u in self.u]
            self._rhs = xp.empty(shape)
            self._source = [xp.empty_like(u) for u in self.u]
            self._numbers = xp.empty(6)
            self._marks = xp.empty(int(sum(shape)), dtype=np.int64)
        if backend == "opencl":
            from modular_uav.physics.cfd.opencl import OpenCLGrid

            self.gpu = OpenCLGrid(self)
            self.device = self.gpu.device

    @property
    def cells(self):
        return int(np.prod(self.shape))

    def _host(self, array):
        return array if self.xp is np else array.get()

    def _reduced(self, kernel, size, *args):
        """Run a kernel that leaves `size` numbers, and return them."""
        out = self._numbers[:size]
        out.fill(0)
        kernel(*self.shape, *args, out, self.workers)
        return self._host(out).tolist()

    def sample(self, points):
        if self.native is not None:
            points = self.xp.asarray(points, dtype=float, order="C")
            out = self.xp.empty_like(points)
            self.native.mac_sample(*self.shape, self.h, *self.origin, *self.wind, *self.u, len(points), points, out)
            return self._host(out)
        x = (np.asarray(points) - self.origin) / self.h
        out = [
            map_coordinates(u, (x - offset).T, order=1, mode="grid-constant", cval=self.wind[i], prefilter=False)
            for i, (u, offset) in enumerate(zip(self.u, self.offsets))
        ]
        return np.array(out).T

    def divergence(self):
        return sum(np.diff(u, axis=i) for i, u in enumerate(self.u)) / self.h

    def measure_divergence(self):
        if self.native is not None:
            return self._disturbance_and_divergence()[1]
        return float(np.sqrt(np.mean(self.divergence() ** 2)))

    def _disturbance_and_divergence(self):
        """Largest |u - wind| on the open boundary, m/s, and the root mean square divergence, 1/s."""
        boundary, squares = self._reduced(self.native.mac_stats, 2, self.h, int(self.ground), *self.wind, *self.u)
        return boundary, math.sqrt(squares / self.cells)

    def gradient(self, pressure):
        out = []
        for axis in range(3):
            shape = list(self.shape)
            shape[axis] += 1
            g = np.empty(shape)
            inner = [slice(None)] * 3
            inner[axis] = slice(1, -1)
            lo, hi = [slice(None)] * 3, [slice(None)] * 3
            lo[axis], hi[axis] = 0, -1
            g[tuple(inner)] = np.diff(pressure, axis=axis) / self.h
            g[tuple(lo)] = (0 if self.neumann or (axis == 2 and self.ground) else 2 * pressure.take(0, axis)) / self.h
            g[tuple(hi)] = 0 if self.neumann else -2 * pressure.take(-1, axis) / self.h
            out.append(g)
        return out

    def project(self, dt, measure=True):
        if self.native is not None:
            self.native.mac_rhs(
                *self.shape, self.rho / (dt * self.h), int(self.ground), *self.u, self._rhs, self.workers
            )
            rhs = self._rhs
        else:
            if self.ground:
                self.u[2][:, :, 0] = 0
            rhs = self.rho / dt * self.divergence()
        if self.solve is not None:
            p = self.solve(rhs)
        elif self.neumann:
            p = idctn(
                dctn(rhs, type=2, norm="ortho", workers=self.fft_workers) * self._inverse_eigen,
                type=2,
                norm="ortho",
                workers=self.fft_workers,
            )
        elif self.ground:
            spectral = dct(
                dstn(rhs, type=2, axes=(0, 1), norm="ortho", workers=self.fft_workers),
                type=4,
                axis=2,
                norm="ortho",
                workers=self.fft_workers,
            )
            p = idstn(
                idct(spectral / self._eigen, type=4, axis=2, norm="ortho"),
                type=2,
                axes=(0, 1),
                norm="ortho",
                workers=self.fft_workers,
            )
        else:
            p = idstn(
                dstn(rhs, type=2, norm="ortho", workers=self.fft_workers) / self._eigen,
                type=2,
                norm="ortho",
                workers=self.fft_workers,
            )
        self.pressure[:] = p
        if self.native is not None:
            self.native.mac_project_apply(
                *self.shape,
                dt / (self.rho * self.h),
                int(self.ground),
                int(self.neumann),
                self.pressure,
                *self.u,
                self.workers,
            )
        else:
            for u, g in zip(self.u, self.gradient(p)):
                u -= dt / self.rho * g
        if measure:
            self.divergence_rms = self.measure_divergence()

    def deposit(self, points, forces, widths):
        """Gaussian regularised body force; each source integrates to its force.

        widths are world-axis standard deviations or full covariance matrices.
        Principal standard deviations are floored at h/2. Force deposition is
        normalised per MAC component, including truncated support near ground.
        """
        if self.native is not None:
            return self._deposit_native(points, forces, widths)
        fields = [np.zeros_like(u) for u in self.u]
        points, forces, widths = np.asarray(points), np.asarray(forces), np.asarray(widths)
        if not len(points):
            return fields
        active = np.any(forces != 0, axis=1)
        points, forces, widths = points[active], forces[active], widths[active]
        for first in range(0, len(points), 64):
            x = (points[first : first + 64] - self.origin) / self.h
            force = forces[first : first + 64]
            width = widths[first : first + 64]
            if width.ndim == 2:
                covariance = np.eye(3)[None] * width[:, None, :] ** 2
            else:
                covariance = width
            eigen, basis = np.linalg.eigh(covariance)
            covariance = (basis * np.maximum(eigen, (self.h / 2) ** 2)[:, None, :]) @ np.swapaxes(basis, 1, 2)
            precision = np.linalg.inv(covariance)
            sigma = np.sqrt(np.diagonal(covariance, axis1=1, axis2=2))
            extent = tuple(np.ceil(3 * sigma.max(0) / self.h).astype(int) + 1)
            if not hasattr(self, "_stencils"):
                self._stencils = {}
            if extent not in self._stencils:
                self._stencils[extent] = (
                    np.array(np.meshgrid(*[np.arange(-n, n + 1) for n in extent], indexing="ij")).reshape(3, -1).T
                )
            stencil = self._stencils[extent]
            for axis, (field, offset) in enumerate(zip(fields, self.offsets)):
                indices = np.floor(x - offset).astype(int)[:, None, :] + stencil[None]
                valid = np.all((indices >= 0) & (indices < np.array(field.shape)), axis=2)
                delta = (indices + offset - x[:, None, :]) * self.h
                exponent = np.einsum("sni,sij,snj->sn", delta, precision, delta)
                weights = np.exp(-0.5 * exponent) * valid
                total = weights.sum(1)
                if np.any(total <= 0):
                    raise FlowBudgetError("force source left its local CFD domain")
                value = weights * (force[:, axis] / (total * self.h**3))[:, None]
                # Batched scatter avoids one Python loop per source and face.
                idx = indices[valid]
                flat = (idx[:, 0] * field.shape[1] + idx[:, 1]) * field.shape[2] + idx[:, 2]
                np.add.at(field.reshape(-1), flat, value[valid])
        return fields

    def _deposit_native(self, points, forces, widths):
        points, forces, widths = np.asarray(points), np.asarray(forces), np.asarray(widths)
        active = np.any(forces != 0, axis=1) if len(forces) else np.zeros(0, dtype=bool)
        points, forces = points[active].reshape(-1, 3), forces[active].reshape(-1, 3)
        widths = widths[active]
        if len(points):
            covariance = np.eye(3)[None] * widths[:, None, :] ** 2 if widths.ndim == 2 else widths
            # Gershgorin's upper bound proves when every principal width will
            # be floored. This common case needs no eigenvectors. Exact diagonal
            # matrices also have a direct path; retain eigh for general tensors.
            floor = (self.h / 2) ** 2
            small = np.max(np.abs(covariance).sum(2), axis=1) <= floor
            diagonal = np.diagonal(covariance, axis1=1, axis2=2).copy()
            off = covariance.copy()
            off[:, np.arange(3), np.arange(3)] = 0
            direct = small | np.all(off == 0, axis=(1, 2))
            precision = np.zeros_like(covariance)
            diagonal = np.maximum(diagonal, floor)
            diagonal[small] = floor
            precision[:, np.arange(3), np.arange(3)] = 1 / diagonal
            covariance = covariance.copy()
            covariance[direct] = np.eye(3) * diagonal[direct, None, :]
            if np.any(~direct):
                eigen, basis = np.linalg.eigh(covariance[~direct])
                eigen = np.maximum(eigen, floor)
                covariance[~direct] = (basis * eigen[:, None, :]) @ np.swapaxes(basis, 1, 2)
                precision[~direct] = (basis / eigen[:, None, :]) @ np.swapaxes(basis, 1, 2)
            # Cells each source reaches, the same for every 64 sources as in the reference
            reach = np.ceil(3 * np.sqrt(np.diagonal(covariance, axis1=1, axis2=2)) / self.h) + 1
            reach = np.maximum.reduceat(reach, np.arange(0, len(reach), 64))[np.arange(len(reach)) // 64]
        self.native.mac_clear(*self.shape, *self._source, self.workers)
        if not len(points):
            return self._source
        xp = self.xp
        a, b, c = (2 * int(n) + 1 for n in reach.max(axis=0))
        stride = a * b * c + a + b + c
        room = xp.empty(3 * stride * (1 if xp is np else len(points)))
        failed = self._numbers[:1]
        failed.fill(0)
        rows = xp.asarray(np.concatenate([points, forces, precision.reshape(-1, 9), reach], axis=1), order="C")
        self.native.mac_deposit(
            *self.shape, self.h, *self.origin, len(rows), rows, *self._source, room, stride, failed, self.workers
        )
        if self._host(failed)[0]:
            raise FlowBudgetError("force source left its local CFD domain")
        return self._source

    def _step_count(self, dt, vmax, amax, cfl):
        limit = cfl * self.h
        if self.timestep == "conservative":
            advective = int(np.ceil((vmax + amax * dt) * dt / limit))
        else:
            # Advection uses the beginning-of-substep velocity. Measure every
            # actual backtrace and replay if later stages exceed the limit;
            # a hypothetical full-tick acceleration is not an advection CFL.
            advective = int(np.ceil(vmax * dt / limit))
        return max(1, advective, int(np.ceil(6 * self.nu * dt / self.h**2)))

    def advance(self, dt, points, forces, widths, cfl=1.0, max_substeps=16):
        source = self.deposit(points, forces, widths)
        if self.timestep == "checked" and self._last_peak_velocity is not None:
            vmax, amax = self._last_peak_velocity, 0.0
        elif self.native is not None:
            peaks = self._reduced(self.native.mac_peaks, 6, *self.u, *source)
            vmax, amax = math.hypot(*peaks[:3]), math.hypot(*peaks[3:]) / self.rho
        else:
            vmax = np.sqrt(sum(float(np.max(np.abs(u))) ** 2 for u in self.u))
            amax = np.sqrt(sum(float(np.max(np.abs(f / self.rho))) ** 2 for f in source))
        planning_speed = (
            vmax if self._last_peak_velocity is None or self.timestep == "conservative" else self._last_peak_velocity
        )
        steps = self._step_count(dt, planning_speed, amax, cfl)
        if steps > max_substeps:
            raise FlowBudgetError(
                f"CFD requires {steps} substeps, budget is {max_substeps}; increase ns_max_substeps or physics frequency"
            )
        checkpoint = [u.copy() for u in self.u]
        self.retries = 0
        while True:
            sub = dt / steps
            if self.gpu is not None:
                peak = self.gpu.advance(dt, steps, self.u, source, self.pressure)
            elif self.native is not None:
                peak2 = self._numbers[:1]               # rises over all substeps, and is read once
                peak2.fill(0)
                for _ in range(steps):
                    self.native.mac_advect(
                        *self.shape,
                        sub / self.h,
                        *self.wind,
                        *self.u,
                        *self._advection,
                        peak2,
                        int(self.neumann),
                        self.workers,
                    )
                    self.native.mac_diffuse_force(
                        *self.shape,
                        self.nu * sub / self.h**2,
                        sub / self.rho,
                        *self._advection,
                        *source,
                        *self.u,
                        int(self.neumann),
                        self.workers,
                    )
                    self.project(sub, measure=False)
                peak = math.sqrt(self._host(peak2)[0])
            else:
                peak = self._evolve_numpy(sub, steps, source)
            if not np.isfinite(peak):
                raise RuntimeError("nonfinite Navier–Stokes advection velocity")
            actual = peak * sub / self.h
            tolerance = 1e-6 if self.gpu is not None else 1e-12
            if actual <= cfl * (1 + tolerance):
                break
            for u, previous in zip(self.u, checkpoint):
                u[:] = previous
            steps = max(steps + 1, int(np.ceil(peak * dt / (cfl * self.h))))
            self.retries += 1
            if steps > max_substeps:
                raise FlowBudgetError(f"CFD requires {steps} checked substeps, budget is {max_substeps}")
        self.last_cfl = actual
        self._last_peak_velocity = peak
        if self.native is not None:
            self.boundary_speed, self.divergence_rms = self._disturbance_and_divergence()
        else:
            self.divergence_rms = float(np.sqrt(np.mean(self.divergence() ** 2)))
            boundary = []
            for axis, u in enumerate(self.u):
                for face in range(3):
                    for end in (0, -1):
                        if face == 2 and end == 0 and self.ground:
                            continue
                        boundary.append(np.max(np.abs(u.take(end, axis=face) - self.wind[axis])))
            self.boundary_speed = float(max(boundary))
        if not np.isfinite(self.divergence_rms):
            raise RuntimeError("nonfinite Navier–Stokes velocity")
        self.time += dt
        return steps

    def _evolve_numpy(self, sub, steps, source):
        peak = 0.0
        for _ in range(steps):
            centered = []
            for axis, u in enumerate(self.u):
                lo, hi = [slice(None)] * 3, [slice(None)] * 3
                lo[axis], hi[axis] = slice(None, -1), slice(1, None)
                centered.append(0.5 * (u[tuple(lo)] + u[tuple(hi)]))
            advected = []
            for axis, (u, coords) in enumerate(zip(self.u, self.coords)):
                back = coords.copy()
                speed2 = np.zeros(u.shape)
                for component in range(3):
                    if component == axis:
                        velocity = u
                    else:
                        pad = [(0, 0)] * 3
                        pad[axis] = (1, 1)
                        value = (
                            np.pad(centered[component], pad, mode="edge")
                            if self.neumann
                            else np.pad(centered[component], pad, mode="constant", constant_values=self.wind[component])
                        )
                        lo, hi = [slice(None)] * 3, [slice(None)] * 3
                        lo[axis], hi[axis] = slice(None, -1), slice(1, None)
                        velocity = 0.5 * (value[tuple(lo)] + value[tuple(hi)])
                    back[component] -= velocity * (sub / self.h)
                    speed2 += velocity * velocity
                peak = max(peak, float(np.sqrt(speed2.max())))
                advected.append(
                    map_coordinates(
                        u,
                        back,
                        order=1,
                        mode="nearest" if self.neumann else "grid-constant",
                        cval=self.wind[axis],
                        prefilter=False,
                    )
                )
            for axis, value in enumerate(advected):
                padded = np.pad(value, 1, mode="edge")
                lap = (
                    sum(
                        np.diff(padded, n=2, axis=j)[tuple(slice(None) if k == j else slice(1, -1) for k in range(3))]
                        for j in range(3)
                    )
                    / self.h**2
                )
                result = value + sub * (self.nu * lap + source[axis] / self.rho)
                if self.neumann:
                    lo, hi = [slice(None)] * 3, [slice(None)] * 3
                    lo[axis], hi[axis] = 0, -1
                    result[tuple(lo)] = self.u[axis][tuple(lo)]
                    result[tuple(hi)] = self.u[axis][tuple(hi)]
                self.u[axis][:] = result
            self.project(sub, measure=False)
        return peak

    def inherit(self, old):
        """Copy overlapping faces when a domain moves/grows by whole cells."""
        shift = np.rint((self.origin - old.origin) / self.h).astype(int)
        for new, previous in zip(self.u, old.u):
            lo = np.maximum(0, -shift)
            hi = np.minimum(new.shape, np.array(previous.shape) - shift)
            if np.all(hi > lo):
                new[tuple(slice(a, b) for a, b in zip(lo, hi))] = previous[
                    tuple(slice(a + s, b + s) for a, b, s in zip(lo, hi, shift))
                ]
        self.time = old.time
        self._last_peak_velocity = old._last_peak_velocity
        self.project(1.0)

    def active_bounds(self, threshold):
        if self.native is not None:
            self._marks.fill(0)
            self.native.mac_active(*self.shape, *self.wind, *self.u, threshold, self._marks, self.workers)
            rows = [np.flatnonzero(m) for m in np.split(self._host(self._marks), np.cumsum(self.shape)[:2])]
            if not len(rows[0]):
                return None
            low = self.origin + (np.array([r[0] for r in rows]) - 3) * self.h
            high = self.origin + (np.array([r[-1] for r in rows]) + 4) * self.h
            low[2] = max(0, low[2])
            return low, high
        centered = []
        for axis, u in enumerate(self.u):
            lo, hi = [slice(None)] * 3, [slice(None)] * 3
            lo[axis], hi[axis] = slice(None, -1), slice(1, None)
            centered.append(0.5 * (u[tuple(lo)] + u[tuple(hi)]) - self.wind[axis])
        active = np.nonzero(sum(v * v for v in centered) > threshold**2)
        if not len(active[0]):
            return None
        low = self.origin + (np.array([a.min() for a in active]) - 3) * self.h
        high = self.origin + (np.array([a.max() for a in active]) + 4) * self.h
        low[2] = max(0, low[2])
        return low, high


class LocalFlow:
    """Merge overlapping wake boxes, solve each connected air volume once.

    Cost follows occupied CFD cells, not the number of ordered module pairs.
    Disjoint volumes share no flow; boundary disturbance is reported explicitly.
    """

    def __init__(self, cfg):
        if cfg.ns_backend == "cuda":
            cuda.require()
        self.cfg, self.domains = cfg, {}
        self._warned = False
        self.ambient = np.asarray(cfg.wind_mean if cfg.wind != "off" else np.zeros(3))
        self.diagnostics = {}
        self._last_shrink = {}

    def configure(self, positions, rotations, radii, ambient=None):
        # The open boundary of each local CFD domain takes the mean wind of its modules.
        self.ambient = np.asarray(self.cfg.wind_mean if self.cfg.wind != "off" else np.zeros(3))
        if ambient is not None:
            self.ambient = ambient.mean(axis=0)
        c = self.cfg
        ratio = c.ns_farfield_ratio
        h = c.ns_spacing * ratio
        end = positions - rotations[:, :, 2] * c.ns_wake_length
        lo = np.minimum(positions, end) - radii[:, None] - c.ns_padding
        hi = np.maximum(positions, end) + radii[:, None] + c.ns_padding
        lo[:, 2] = np.maximum(0, lo[:, 2])
        if ratio > 1:
            lo[:, 2] = np.where(lo[:, 2] < 2 * h, 0, lo[:, 2])
        base_lo, base_hi = lo.copy(), hi.copy()
        if c.ns_adaptive_domain:
            for key, grid in self.domains.items():
                bounds = grid.active_bounds(c.ns_boundary_speed)
                if bounds is not None:
                    lo[list(key)] = np.minimum(lo[list(key)], bounds[0])
                    hi[list(key)] = np.maximum(hi[list(key)], bounds[1])
        center, reach = (lo + hi) / 2, np.linalg.norm((hi - lo) / 2, axis=1)
        parent = np.arange(len(positions))

        def root(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        for i, j in cKDTree(center).query_pairs(2 * reach.max()):
            if np.all(lo[i] <= hi[j]) and np.all(lo[j] <= hi[i]):
                parent[root(j)] = root(i)
        groups = {}
        for i in range(len(parent)):
            groups.setdefault(root(i), []).append(i)
        plans = []
        for group in groups.values():
            key = tuple(group)
            low = np.floor(lo[group].min(0) / h + 1e-9).astype(int)
            high = np.ceil(hi[group].max(0) / h - 1e-9).astype(int)
            fine_low = np.floor(base_lo[group].min(0) / h + 1e-9).astype(int)
            fine_high = np.ceil(base_hi[group].max(0) / h - 1e-9).astype(int)
            block = c.ns_regrid_block
            low = (low // block) * block
            high = ((high + block - 1) // block) * block
            old = self.domains.get(key)
            if old is not None:
                old_low = np.rint(old.origin / h).astype(int)
                old_high = old_low + old.shape
                shrink = (
                    np.prod(high - low) * c.ns_regrid_ratio < np.prod(old.shape)
                    and old.time - self._last_shrink.get(key, 0) >= c.ns_regrid_interval
                )
                if not shrink:
                    low = np.minimum(low, old_low)
                    high = np.maximum(high, old_high)
                else:
                    self._last_shrink[key] = old.time
                if ratio > 1 and hasattr(old, "fine"):
                    previous_low = np.rint(old.fine.origin / h).astype(int)
                    previous_high = previous_low + np.array(old.fine.shape) // ratio
                    fine_shrink = np.prod(fine_high - fine_low) * c.ns_regrid_ratio < np.prod(
                        previous_high - previous_low
                    )
                    if not fine_shrink:
                        fine_low = np.minimum(fine_low, previous_low)
                        fine_high = np.maximum(fine_high, previous_high)
                low = np.minimum(low, fine_low)
                high = np.maximum(high, fine_high)
            shape = np.maximum(high - low, 4)
            fine_shape = tuple((fine_high - fine_low) * ratio)
            plans.append((key, low * h, tuple(shape), fine_low * h, fine_shape))
        cells = sum(
            int(np.prod(shape)) + (int(np.prod(fine_shape)) if ratio > 1 else 0) for _, _, shape, _, fine_shape in plans
        )
        if cells > c.ns_max_cells:
            raise FlowBudgetError(
                f"local Navier–Stokes requires {cells} cells, ns_max_cells={c.ns_max_cells}; "
                "increase the budget or explicitly choose a coarser ns_spacing"
            )
        domains = {}
        for key, origin, shape, fine_origin, fine_shape in plans:
            old = self.domains.get(key)
            wind = self.ambient if ambient is None else ambient[list(key)].mean(axis=0)
            if old is not None:
                for level in (old.coarse, old.fine) if hasattr(old, "coarse") else (old,):
                    level.wind = wind
            fine_same = ratio == 1 or (
                hasattr(old, "fine") and old.fine.shape == fine_shape and np.allclose(old.fine.origin, fine_origin)
            )
            if old is not None and old.shape == shape and np.allclose(old.origin, origin) and fine_same:
                domains[key] = old
                continue
            if ratio > 1:
                from modular_uav.physics.cfd.refined import RefinedGrid

                new = RefinedGrid(origin, shape, h, c, fine_origin, fine_shape, old, wind=wind)
            else:
                new = MACGrid(
                    origin,
                    shape,
                    h,
                    c.air_density,
                    c.air_viscosity,
                    wind,
                    c.ns_backend,
                    c.ns_threads,
                    c.ns_timestep,
                    fft_workers=c.ns_fft_threads,
                )
            # Preserve wake history on split/merge, as well as translations.
            for old_key, grid in self.domains.items():
                if set(key).intersection(old_key):
                    new.inherit(grid)
            domains[key] = new
        self.domains = domains
        self.diagnostics["cells"] = cells
        self.diagnostics["domains"] = len(domains)
        self.diagnostics["finest_spacing_m"] = c.ns_spacing
        self.diagnostics["farfield_spacing_m"] = h

    def sample(self, points):
        points = np.asarray(points)
        out = np.broadcast_to(self.ambient, points.shape).copy().astype(float)
        for grid in self.domains.values():
            inside = np.all((points >= grid.origin) & (points <= grid.origin + np.array(grid.shape) * grid.h), axis=1)
            out[inside] = grid.sample(points[inside])
        return out

    def close(self):
        for grid in self.domains.values():
            for level in (grid.coarse, grid.fine) if hasattr(grid, "coarse") else (grid,):
                if level.gpu:
                    level.gpu.close()
        self.domains.clear()

    def advance(self, dt, points, forces, widths, owners):
        substeps = 0
        for key, grid in self.domains.items():
            ids = np.isin(owners, key)
            substeps = max(
                substeps,
                grid.advance(dt, points[ids], forces[ids], widths[ids], self.cfg.ns_cfl, self.cfg.ns_max_substeps),
            )
        self.diagnostics.update(
            substeps=substeps,
            max_cfl=max(g.last_cfl for g in self.domains.values()),
            cfl_retries=sum(g.retries for g in self.domains.values()),
            divergence_rms=max(g.divergence_rms for g in self.domains.values()),
            boundary_speed=max(g.boundary_speed for g in self.domains.values()),
        )
        self.diagnostics["boundary_resolved"] = self.diagnostics["boundary_speed"] <= self.cfg.ns_boundary_speed
        if self.diagnostics["boundary_speed"] > self.cfg.ns_boundary_speed and not self._warned:
            warnings.warn(
                "significant wake reached the local CFD boundary; adaptive domains expand next tick "
                "when enabled. Increase ns_wake_length/ns_padding and check domain convergence "
                "(physics diagnostics include boundary_speed and boundary_resolved)",
                RuntimeWarning,
            )
            self._warned = True
