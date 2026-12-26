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

`wind: off` turns all of it off (mean included). This file has the field at the start; batch/air.py has the step.
"""
import numpy as np


class Wind:
    def __init__(self, cfg, rng):
        self.mean = np.asarray(cfg.wind_mean, float) if cfg.wind != "off" else np.zeros(3)
        if cfg.wind == "ou":
            M = int(cfg.wind_modes)
            self.k = rng.normal(0.0, 1.0 / cfg.wind_length, (M, 3))
            self.amp = rng.normal(size=(2, M, 3))                  # A_m, B_m: stationary start
