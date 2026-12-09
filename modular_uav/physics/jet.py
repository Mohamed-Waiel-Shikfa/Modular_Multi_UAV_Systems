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
per receiving point (physics/aero.py), driven by the aero stream's turbulence child generator.

Superposition: the four rotor jets of one module combine by Reichardt's momentum superposition,
|u| = sqrt(sum_r u_r^2) along the u^2-weighted mean direction (Reichardt 1943, the standard model for
arrays of parallel turbulent jets; a linear sum would put more than one jet's centreline speed between
the jets). Velocities of different sources add linearly (Gielis 2023 found linear sums of forces
under-predict dense aggregates at distance; recorded as a validity limit in docs/dev/realism/realism_aero.md).
"""
import types

import numba as nb
import numpy as np

A_PROF = np.sqrt(2.0) - 1.0                       # Kiran 2025 Eq. 5: (1 + (sqrt2 - 1) xi^2)^-2
RH0 = np.sqrt(3.0 * A_PROF / 4.0) * np.sqrt(2.0)  # r_half0 / R: profile with the contracted slipstream's momentum


@nb.njit(cache=True, inline="always")
def _smooth(x):
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    return x * x * (3.0 - 2.0 * x)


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


@nb.njit(cache=True, inline="always")
def _lookup(tab, step, zeta):
    x = zeta / step
    if x <= 0.0:
        return 0.0
    i = int(x)
    if i >= tab.shape[0] - 1:
        return tab[tab.shape[0] - 1]
    f = x - i
    return tab[i] * (1.0 - f) + tab[i + 1] * f


def _jet_field(P, Ns, pts, owner, self_ok, r_avg,
               hT, hC, hA, hM, head, filled, dt, delay_on,
               tabs, tab_step, Uconv, wind_src, speed_src, lk, Rk, Ak, rho,
               S, bd, z0, za, zm, zrange, cut, max_delay, ti_ax, ti_lat, tscale,
               u, sig_ax, sig_lat, tax, tl):
    """Body shared by the serial and parallel kernels (see jet_field)."""
    H = hT.shape[0]
    for ip in nb.prange(P):
        px, py, pz = pts[ip, 0], pts[ip, 1], pts[ip, 2]
        ux = uy = uz = 0.0
        var_a = var_l = 0.0
        best = 0.0
        bax = bay = baz = 0.0
        btl = 1.0
        ra = r_avg[ip]
        for j in range(Ns):
            if j == owner[ip] and not self_ok[ip]:
                continue
            l = lk[j]
            # current merged pose (cull): origin, unit axis, |net thrust|
            cx, cy, cz = hM[head, j, 0], hM[head, j, 1], hM[head, j, 2]
            ax, ay, az = hM[head, j, 3], hM[head, j, 4], hM[head, j, 5]
            dx, dy, dz = px - cx, py - cy, pz - cz
            zc = -(dx * ax + dy * ay + dz * az)      # downstream distance (jet moves along -a)
            tau = 0.0
            if delay_on and Uconv[j] > 0.0:
                tau = _lookup(tabs[j], tab_step[j], max(zc, 0.0) / l) * l / Uconv[j]
                if tau > max_delay:
                    tau = max_delay
            skew = speed_src[j] * tau                 # speed_src: |v| + |wind| of the source
            if zc < -skew - 2.0 * Rk[j] or zc > zrange * l + skew:
                continue
            rad2 = dx * dx + dy * dy + dz * dz - zc * zc
            zp = max(zc, 0.0) / l
            rh_reach = max(S * (zp - z0) * l, RH0 * Rk[j] + S * zp * l)
            rcut = cut * np.sqrt(rh_reach * rh_reach + A_PROF * ra * ra) + 2.0 * Rk[j] + skew
            if rad2 > rcut * rcut:
                continue
            # history sample at t - tau (linear interpolation, clamped to what is stored)
            k = tau / dt
            i0 = int(k)
            f = k - i0
            if i0 >= filled - 1:
                i0 = filled - 1
                f = 0.0
            ia = head - i0
            if ia < 0:
                ia += H
            ib = ia - 1
            if ib < 0:
                ib += H
            if i0 + 1 > filled - 1:
                ib = ia
            ox = wind_src[j, 0] * tau
            oy = wind_src[j, 1] * tau
            oz = wind_src[j, 2] * tau
            # merged jet at that time
            g = 1.0 - f
            mx = hM[ia, j, 0] * g + hM[ib, j, 0] * f + ox
            my = hM[ia, j, 1] * g + hM[ib, j, 1] * f + oy
            mz = hM[ia, j, 2] * g + hM[ib, j, 2] * f + oz
            a1x = hM[ia, j, 3] * g + hM[ib, j, 3] * f
            a1y = hM[ia, j, 4] * g + hM[ib, j, 4] * f
            a1z = hM[ia, j, 5] * g + hM[ib, j, 5] * f
            an = np.sqrt(a1x * a1x + a1y * a1y + a1z * a1z)
            a1x /= an
            a1y /= an
            a1z /= an
            F = hM[ia, j, 6] * g + hM[ib, j, 6] * f
            d1x, d1y, d1z = px - mx, py - my, pz - mz
            z1 = -(d1x * a1x + d1y * a1y + d1z * a1z)
            zeta1 = z1 / l
            w = _smooth((zeta1 - za) / (zm - za))
            if w > 0.0 and zeta1 > 0.0 and F > 0.0 and zeta1 <= zrange:
                Ui = np.sqrt(F / (2.0 * rho * Ak[j] * 4.0))
                uc = Ui * bd / (zeta1 - z0)
                rh = S * (zeta1 - z0) * l
                r2 = max(d1x * d1x + d1y * d1y + d1z * d1z - z1 * z1, 0.0)
                rhe2 = rh * rh + A_PROF * ra * ra
                amp = rh * rh / rhe2
                q = 1.0 + A_PROF * r2 / rhe2
                prof = 1.0 / (q * q)
                um = w * uc * amp * prof
                ux -= a1x * um
                uy -= a1y * um
                uz -= a1z * um
                s = w * uc * amp * np.sqrt(prof) / np.sqrt(1.0 + ra * ra / (rh * rh))
                var_a += (ti_ax * s) ** 2
                var_l += (ti_lat * s) ** 2
                if s > best:
                    best, bax, bay, baz, btl = s, a1x, a1y, a1z, tscale * rh / uc
            if w < 1.0:
                qx = qy = qz = 0.0           # u^2-weighted direction of the rotor jets (Reichardt)
                q2 = 0.0
                for r in range(4):
                    Tr = hT[ia, j, r] * (1.0 - f) + hT[ib, j, r] * f
                    if Tr <= 0.0:
                        continue
                    arx = hA[ia, j, r, 0] * (1.0 - f) + hA[ib, j, r, 0] * f
                    ary = hA[ia, j, r, 1] * (1.0 - f) + hA[ib, j, r, 1] * f
                    arz = hA[ia, j, r, 2] * (1.0 - f) + hA[ib, j, r, 2] * f
                    nn = np.sqrt(arx * arx + ary * ary + arz * arz)
                    arx /= nn
                    ary /= nn
                    arz /= nn
                    drx = px - (hC[ia, j, r, 0] * (1.0 - f) + hC[ib, j, r, 0] * f + ox)
                    dry = py - (hC[ia, j, r, 1] * (1.0 - f) + hC[ib, j, r, 1] * f + oy)
                    drz = pz - (hC[ia, j, r, 2] * (1.0 - f) + hC[ib, j, r, 2] * f + oz)
                    zr = -(drx * arx + dry * ary + drz * arz)
                    if zr <= 0.0:
                        continue
                    Ui = np.sqrt(Tr / (2.0 * rho * Ak[j]))
                    rh0 = RH0 * Rk[j]
                    rh = rh0 + S * zr
                    uc = 2.0 * Ui * rh0 / rh
                    r2 = max(drx * drx + dry * dry + drz * drz - zr * zr, 0.0)
                    rhe2 = rh * rh + A_PROF * ra * ra
                    amp = rh * rh / rhe2
                    q = 1.0 + A_PROF * r2 / rhe2
                    prof = 1.0 / (q * q)
                    ur = (1.0 - w) * uc * amp * prof
                    q2 += ur * ur
                    qx += arx * ur * ur
                    qy += ary * ur * ur
                    qz += arz * ur * ur
                    s = (1.0 - w) * uc * amp * np.sqrt(prof) / np.sqrt(1.0 + ra * ra / (rh * rh))
                    var_a += (ti_ax * s) ** 2
                    var_l += (ti_lat * s) ** 2
                    if s > best:
                        best, bax, bay, baz, btl = s, arx, ary, arz, tscale * rh / uc
                if q2 > 0.0:
                    qn = np.sqrt(qx * qx + qy * qy + qz * qz)
                    um = np.sqrt(q2)
                    ux -= qx / qn * um
                    uy -= qy / qn * um
                    uz -= qz / qn * um
        u[ip, 0] += ux
        u[ip, 1] += uy
        u[ip, 2] += uz
        sig_ax[ip] = np.sqrt(var_a)
        sig_lat[ip] = np.sqrt(var_l)
        tax[ip, 0] = bax
        tax[ip, 1] = bay
        tax[ip, 2] = baz
        tl[ip] = btl


def _renamed(f, name):
    g = types.FunctionType(f.__code__, f.__globals__, name, f.__defaults__, f.__closure__)
    g.__qualname__ = name              # its own numba cache index, apart from the serial build
    return g


_serial = nb.njit(cache=True)(_jet_field)
_parallel = nb.njit(cache=True, parallel=True)(_renamed(_jet_field, "_jet_field_parallel"))


class JetHistory:
    """Ring buffer of every source rotor's thrust (N), centre and axis (world), one sample per substep."""

    def __init__(self, n, horizon, dt):
        self.H = max(int(np.ceil(horizon / dt)) + 2, 2)
        self.T = np.zeros((self.H, n, 4))
        self.C = np.zeros((self.H, n, 4, 3))
        self.A = np.zeros((self.H, n, 4, 3))
        self.A[..., 2] = 1.0
        self.M = np.zeros((self.H, n, 7))         # merged jet: origin (3), unit axis (3), |sum T a| (1)
        self.head, self.filled, self.dt = 0, 0, dt

    @staticmethod
    def merged(thrust, centres, axes):
        f = np.einsum("nr,nri->ni", thrust, axes)
        F = np.linalg.norm(f, axis=1)
        s = axes.sum(1)
        a = np.where(F[:, None] > 1e-12, f / np.maximum(F, 1e-300)[:, None],
                     s / np.maximum(np.linalg.norm(s, axis=1), 1e-300)[:, None])
        return np.concatenate([centres.mean(1), a, F[:, None]], axis=1)

    def push(self, thrust, centres, axes):
        m = self.merged(thrust, centres, axes)
        if self.filled == 0:                       # steady state before the first substep
            self.T[:], self.C[:], self.A[:], self.M[:] = thrust, centres, axes, m
            self.filled = self.H
            return
        self.head = (self.head + 1) % self.H
        self.T[self.head], self.C[self.head], self.A[self.head], self.M[self.head] = thrust, centres, axes, m


def jet_field(pts, owner, self_ok, r_avg, hist, delay_on, tabs, tab_step, Uconv, wind_src, speed_src,
              lk, Rk, Ak, cfg, parallel):
    """Mean jet velocity at points (P, 3) world m/s, plus the local turbulence statistics:
    sigma_axial (P,), sigma_lateral (P,) m/s, dominant jet axis (P, 3), integral time scale (P,) s.
    owner (P,): module a point belongs to (-1 none); self_ok (P,): include that module's own jets
    (cage rods: yes; its rotors and frame: no, kf already contains them); r_avg (P,): disk radius to
    average over (rotor receivers), m."""
    P, Ns = len(pts), hist.T.shape[1]
    u = np.zeros((P, 3))
    sa, sl, ta, tl = np.zeros(P), np.zeros(P), np.zeros((P, 3)), np.ones(P)
    if P == 0 or hist.filled == 0:
        return u, sa, sl, ta, tl
    k = _parallel if parallel else _serial
    k(P, Ns, pts, owner, self_ok, r_avg, hist.T, hist.C, hist.A, hist.M, hist.head, hist.filled, hist.dt, delay_on,
      tabs, tab_step, Uconv, wind_src, speed_src, lk, Rk, Ak, cfg.air_density,
      cfg.jet_spread, cfg.jet_bd, cfg.jet_z0, cfg.jet_merge_start, cfg.jet_merge, cfg.jet_range, cfg.jet_cutoff,
      cfg.jet_max_delay, cfg.jet_ti_axial, cfg.jet_ti_lateral, cfg.jet_time_scale, u, sa, sl, ta, tl)
    g = cfg.jet_gain                                 # sensitivity knob: scales the jet velocity seen by receivers
    if g != 1.0:
        u *= g
        sa *= g
        sl *= g
    return u, sa, sl, ta, tl
