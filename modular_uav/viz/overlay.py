"""Live air and force overlay in the simulator viewer (plume: smoke | forces | air, needs gui).

  smoke   wake tracers (viz/smoke.py) as small translucent spheres (MuJoCo) or points (PyBullet),
          coloured by the local air speed on one sequential blue ramp: dim = still, bright (MuJoCo's dark
          viewer) or dark (PyBullet's light one) = the speed at the top of the scale, printed in m/s with
          the legend. Fading with age.
  forces  a thin neutral arrow on every rotor along its axis, length arrow_length x thrust / hover thrust
          (hover thrust = a quarter of the module's weight; x Froude scale k), and one orange arrow per
          module from its centre along the air's force on it beyond its isolated rotors (viz/smoke.air_state:
          the realism layer's aero force; under realism: ideal the simulator's downwash),
          aero_arrow_length per 10% of the module's weight.
  air     both.
Redrawn plume_rate times per second of sim time; the smoke is advected at that rate. MuJoCo draws into
the viewer's user scene (Sim.draw_overlay), PyBullet with debug points and lines. Units: m, s, N.
"""
import numpy as np

from modular_uav.viz.smoke import Smoke, air_state, choose_flow, flow, speed_scale

# Sequential smoke ramps (one hue, about 245 deg in OKLCH), slow -> fast. Dark ramp for MuJoCo's dark viewer,
# light ramp for PyBullet's light one: in both, slow air recedes into the background and fast air stands out.
RAMP_DARK = np.array([[0.13, 0.20, 0.30], [0.20, 0.38, 0.58], [0.33, 0.60, 0.86], [0.62, 0.82, 0.98],
                      [0.93, 0.97, 1.00]])
RAMP_LIGHT = np.array([[0.80, 0.87, 0.95], [0.53, 0.71, 0.94], [0.16, 0.47, 0.84], [0.10, 0.31, 0.62],
                       [0.05, 0.17, 0.36]])
THRUST_RGBA = np.array([0.88, 0.90, 0.93, 0.95])
AERO_RGBA = np.array([1.00, 0.45, 0.16, 1.00])       # the one accent: force of the air on a module


def ramp(v, stops):
    """(K,) in [0, 1] -> (K, 3) rgb, piecewise linear through the stops."""
    x = np.clip(np.nan_to_num(v), 0, 1) * (len(stops) - 1)
    i = np.minimum(x.astype(int), len(stops) - 2)
    return stops[i] + (x - i)[:, None] * (stops[i + 1] - stops[i])


def fade(age, life):
    """Alpha factor: 0.06 s fade-in, then linear fade-out to 0 at life."""
    return np.clip(age / 0.06, 0, 1) * np.clip(1 - age / life, 0, 1)


class Overlay:
    def __init__(self, sim, cfg, freq):
        """Wrap sim.step: every freq / plume_rate steps, advance the smoke and draw (Sim.draw_overlay)."""
        self.sim, self.cfg = sim, cfg
        self.smoke_on, self.forces_on = cfg.plume in ("smoke", "air"), cfg.plume in ("forces", "air")
        self.every, self.k, self.dt = max(1, int(freq // cfg.plume_rate)), 0, 0.0
        self.dt = self.every / freq
        self.mode, self.smoke, self.vmax = "pending", None, None
        what = {"smoke": "wake smoke", "forces": "thrust and aero-force arrows", "air": "wake smoke and force arrows"}
        print(f"overlay: {what[cfg.plume]} (plume: {cfg.plume}). Thrust arrows: {100 * cfg.arrow_length:g} cm = hover "
              f"thrust; orange arrow: the air's force on a module, {100 * cfg.aero_arrow_length:g} cm per 10% of its weight.")
        step = sim.step

        def step_and_draw(rpm):
            step(rpm)
            if self.k % self.every == 0:
                self.draw(np.asarray(rpm, float))
            self.k += 1
        sim.step = step_and_draw

    def draw(self, rpm):
        air = air_state(self.sim, rpm)
        t = self.k / self.cfg.freq
        if self.vmax is None:
            self.vmax = speed_scale(air)
        smoke = None
        if self.smoke_on:
            if self.mode == "pending" and air["thrust"].sum() > 0:
                self.mode, note = choose_flow(self.cfg.smoke_flow, air, t)
                if self.mode == "none":
                    print(f"overlay: no smoke: {note}")
                else:
                    self.smoke = Smoke(self.cfg, self.cfg.smoke_max, prop_radius=air["prop_radius"])
            if self.smoke is not None:
                p, s, a = self.smoke.step(t, air["rotor_pos"], air["axes"], air["thrust"], flow(self.mode, air), self.dt)
                smoke = (p, s / self.vmax, fade(a, self.cfg.smoke_life), 0.004 * float(np.median(air["scale"])))
        arrows = []                     # (from (K, 3), to (K, 3), rgba (4,), width m)
        if self.forces_on:
            hover = air["weight"] / air["thrust"].shape[1]
            L = self.cfg.arrow_length * air["scale"][:, None] * air["thrust"] / hover[:, None]
            a0 = air["rotor_pos"].reshape(-1, 3)
            arrows.append((a0, a0 + (L[..., None] * air["axes"]).reshape(-1, 3), THRUST_RGBA,
                           0.0025 * float(np.median(air["scale"]))))
            F = air["aero"]
            frac = np.linalg.norm(F, axis=1) / air["weight"]
            show = frac * self.cfg.aero_arrow_length / 0.1 > 0.005
            if show.any():
                c = air["rotor_pos"].mean(axis=1)[show]
                u = F[show] / np.linalg.norm(F[show], axis=1, keepdims=True)
                arrows.append((c, c + (frac[show] * self.cfg.aero_arrow_length / 0.1)[:, None] * u, AERO_RGBA,
                               0.005 * float(np.median(air["scale"]))))
        centre = air["rotor_pos"].reshape(-1, 3)
        legend = (centre[:, 0].max() + 0.4, centre[:, 1].min(), max(centre[:, 2].min(), 0.25), self.vmax)
        self.sim.draw_overlay(smoke, arrows, legend)
