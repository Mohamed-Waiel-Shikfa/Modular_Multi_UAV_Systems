"""Rotor jets (aero: analytic): Crazyflie-measured jet law, transport delay, skew, wake turbulence.

Level: L1 (closed-form, quasi-steady jet with a measured far field). Frames: world, z up. SI units.

Jet of one source module (rotors r = 1..4, thrust T_r along unit axis a_r, centre c_r), at a point p:

  near field, one jet per rotor (actuator-disk slipstream that mixes like a round jet):
      U_i = sqrt(T_r / (2 rho A))                      induced velocity at the disk (momentum theory)
      U_J = 2 U_i, r_half0 = sqrt(3a/4) sqrt(2) R      fully contracted slipstream (area A/2) carried by
                                                       the self-similar profile with the same momentum flux
      r_half(z) = r_half0 + S z                        Kiran's spreading rate S
      u_c(z) = U_J r_half0 / r_half(z)                 momentum flux conserved (u_c r_half = const)
  far field, one merged jet per module (Kiran, Ayanian and Breuer 2025, arXiv 2507.09463, Eqs. 1-5):
      U_i = sqrt(F / (2 rho A n)),  F = |sum_r T_r a_r|, n = 4
      u_c = U_i Bd / (zeta - z0),  r_half = S (zeta - z0) l,  zeta = z / l
  radial profile (both): u = u_c / (1 + a xi^2)^2, a = sqrt(2) - 1, xi = r / r_half
  merging (Kiran 2025: merged at zeta = 6.5; Bauersfeld 2024: between 1.5 and 2.5 motor distances):
      u = (1 - w) sum_r u_rotor + w u_merged, w = smoothstep over [jet_merge_start, jet_merge]
  The air moves along -a (downwash). z, r: downstream (along -a) and radial distance from the source; z <= 0 gets nothing.

Receivers that are rotor disks see the disk average: r_half_eff^2 = r_half^2 + a R_recv^2 and the
amplitude x r_half^2 / r_half_eff^2 (keeps the volume flux; exact for jets much narrower or much wider
than the disk; derived).

Transport delay and skew: each source stores its rotor thrusts, centres and axes every substep in a
ring buffer. A point at axial distance zeta sees the jet emitted at t - tau(zeta), tau = Phi(zeta) l / U_conv,
Phi(zeta) = int_0^zeta dz' / phi(z') along the blended centreline (phi = u_c / U_i), U_conv from the
source thrust low-passed over jet_speed_tau (so a motor cut does not freeze the jet in mid-air). The
jet is centred where the source was at t - tau, drifted by the ambient wind over tau (skew).

Wake turbulence: inside a jet the velocity fluctuates with the round-jet turbulence intensities
(jet_ti_axial, jet_ti_lateral times the local mean jet speed) and integral time scale
jet_time_scale x r_half / u_c; receivers that are rotor disks see it filtered by their disk
(sigma / sqrt(1 + (R / r_half)^2), derived). The fluctuation itself is an Ornstein-Uhlenbeck process
per receiving point (batch/air.py).

Superposition: the four rotor jets of one module combine by Reichardt's momentum superposition,
|u| = sqrt(sum_r u_r^2) along the u^2-weighted mean direction (Reichardt 1943, the standard model for
arrays of parallel turbulent jets; a linear sum would put more than one jet's centreline speed between
the jets). Velocities of different sources add linearly (Gielis 2023 found linear sums of forces
under-predict dense aggregates at distance; recorded as a validity limit in docs/dev/realism/aero.md).
"""
import numpy as np

A_PROF = np.sqrt(2.0) - 1.0                       # Kiran 2025 Eq. 5: (1 + (sqrt2 - 1) xi^2)^-2
RH0 = np.sqrt(3.0 * A_PROF / 4.0) * np.sqrt(2.0)  # r_half0 / R: profile with the contracted slipstream's momentum


def centreline(zeta, r_over_l, S, bd, z0, za, zm):
    """phi(zeta) = u_c / U_i on the blended centreline (no delay, steady); numpy, used for the delay table."""
    zeta = np.asarray(zeta, float)
    rotor = 2.0 / (1.0 + S * zeta / (RH0 * r_over_l))
    merged = bd / (zeta - z0)
    x = np.clip((zeta - za) / (zm - za), 0, 1)
    w = x * x * (3 - 2 * x)
    return (1 - w) * rotor + w * merged


def delay_table(r_over_l, cfg, n=2048):
    """Phi on a uniform zeta grid [0, jet_range + 2]: tau = Phi(zeta) l / U_i. -> (step, Phi (n,))."""
    zmax = cfg.jet_range + 2.0
    z = np.linspace(0.0, zmax, n)
    inv = 1.0 / centreline(z, r_over_l, cfg.jet_spread, cfg.jet_bd, cfg.jet_z0, cfg.jet_merge_start, cfg.jet_merge)
    phi = np.concatenate([[0.0], np.cumsum(0.5 * (inv[1:] + inv[:-1]) * np.diff(z))])
    return z[1] - z[0], phi
