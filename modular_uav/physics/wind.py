"""Ambient wind and turbulence (analytic aerodynamics and CFD). Frames: world, z up. SI units.

wind:
  ou      (default, indoor, valid in hover) a random spatial field with Gaussian correlation
          exp(-|dx|^2 / (2 L^2)), L = wind_length, built from M random Fourier modes whose amplitudes are
          Ornstein-Uhlenbeck processes with time constant wind_tau:
              u(x, t) = wind_mean + wind_sigma sqrt(1/M) sum_m [A_m(t) cos(k_m . x) + B_m(t) sin(k_m . x)]
          k_m ~ N(0, I / L^2); every component of A_m, B_m is a unit-variance OU. Each velocity component has
          std wind_sigma at every point. Not divergence-free (engineering model). The indoor sigma 0.1 m/s,
          tau 1 s and L 1 m are engineering judgement (Bauersfeld 2024 measured 0.06-0.12 m/s ambient air
          motion in a flight arena), flagged *unverified*.
  dryden  MIL-F-8785C low-altitude Dryden filters per module (outdoor). Altitude h (ft) = module height,
          clamped to [10, 1000] ft; sigma_w = 0.1 W20, sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4,
          L_w = h, L_u = L_v = h / (0.177 + 0.000823 h)^1.2. The filters need an airspeed V; in hover they
          degenerate, so V = max(|wind_mean - v|, wind_dryden_vmin). Modules get independent realisations.
          u: first order (OU, time constant L_u / V); v, w: (1 + sqrt3 L s / V) / (1 + L s / V)^2.
  mean    wind_mean only.

`wind: off` turns all of it off (mean included). Randomness: the generator passed in (a child of
the aero stream), never the global numpy state.
"""
import numpy as np

FT = 0.3048


class Wind:
    def __init__(self, cfg, n, rng):
        self.cfg, self.n, self.rng = cfg, n, rng
        self.model = cfg.wind
        self.mean = np.asarray(cfg.wind_mean, float) if cfg.wind != "off" else np.zeros(3)
        if self.model == "ou":
            M = int(cfg.wind_modes)
            self.k = rng.normal(0.0, 1.0 / cfg.wind_length, (M, 3))
            self.amp = rng.normal(size=(2, M, 3))                  # A_m, B_m: stationary start
        elif self.model == "dryden":
            self.x = np.zeros((n, 5))                              # u, v (2 states), w (2 states)
        self.u = np.repeat(self.mean[None], n, 0)                  # (N, 3) at the module CoMs

    def step(self, pos, vel, dt):
        """Advance by dt; pos, vel (N, 3) module CoMs -> (N, 3) wind at the CoMs, world m/s."""
        c = self.cfg
        if self.model == "ou":
            e = np.exp(-dt / c.wind_tau)
            self.amp = self.amp * e + np.sqrt(1 - e * e) * self.rng.normal(size=self.amp.shape)
            self.u = self.at(pos)
        elif self.model == "dryden":
            h = np.clip(pos[:, 2] / FT, 10.0, 1000.0)
            Lw = h * FT
            Lu = h / (0.177 + 0.000823 * h) ** 1.2 * FT
            sw = 0.1 * c.wind_w20 * np.ones(self.n)
            su = sw / (0.177 + 0.000823 * h) ** 0.4
            V = np.maximum(np.linalg.norm(self.mean[None] - vel, axis=1), c.wind_dryden_vmin)
            n3 = self.rng.normal(size=(self.n, 3))
            x = self.x
            # u: Dryden first order = OU, variance su^2, time constant Tu = Lu / V (exact update)
            e = np.exp(-dt * V / Lu)
            x[:, 0] = x[:, 0] * e + np.sqrt(1 - e * e) * n3[:, 0]
            out = [su * x[:, 0]]
            for col, L, s, ni in ((1, Lu, su, n3[:, 1]), (3, Lw, sw, n3[:, 2])):
                # y = (1 + sqrt3 T s) / (1 + T s)^2 w, T = L / V; white w of two-sided PSD q = T gives var(y) = 1
                T = L / V
                w = np.sqrt(T / dt) * ni
                x1, x2 = x[:, col], x[:, col + 1]
                x1 += dt * (w - x1) / T
                x2 += dt * (x1 - x2) / T
                out.append(s * (x2 + np.sqrt(3) * (x1 - x2)))
            turb = np.stack(out, 1)
            self.u = self.mean[None] + turb
        else:
            self.u = np.repeat(self.mean[None], self.n, 0)
        return self.u

    def at(self, points):
        """Wind at arbitrary points (P, 3) world m -> (P, 3) world m/s (ou: the field; dryden: nearest module
        is not known here, so the mean plus the module-average turbulence)."""
        points = np.asarray(points, float).reshape(-1, 3)
        if self.model == "ou":
            ph = points @ self.k.T                                   # (P, M)
            M = len(self.k)
            v = (np.cos(ph) @ self.amp[0] + np.sin(ph) @ self.amp[1]) * (self.cfg.wind_sigma / np.sqrt(M))
            return self.mean[None] + v
        if self.model == "dryden":
            return np.repeat(self.u.mean(0)[None], len(points), 0)
        return np.repeat(self.mean[None], len(points), 0)
