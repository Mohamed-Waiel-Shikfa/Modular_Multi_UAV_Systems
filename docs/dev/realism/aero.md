# Air: rotors, jets, ground, drag and wind (`aero: analytic`)

Video: [Downwash](https://youtu.be/TpzPkl3GD14) (3:02)

Code: `modular_uav/batch/air.py` (what runs in a step: wind, jets with their delay, thrust, drag, ground and ceiling)
and `modular_uav/physics/air/` (`analytic.py`, `jet.py`, `wind.py`: what stays the same during a flight). Tests: `tests/test_realism_aero.py`. Bench scenarios:
`scenarios/realism/{stacked_pair,offset_pair,ground_sweep}.yaml`. Level: **L1** (quasi-steady closed form with
measured constants). `aero: none` is thrust only (kf ω²).

Frames: world z up; body (rotor plane z = 0, origin at the centre of mass, CoM). Units: SI, rotor speed in rad/s.
Output of a step, in `sim.result` (`physics/result.py`): `thrust` (N, 4) along each rotor axis, `rotor_force` (N, 4, 3)
world force at each rotor, `body_air` (N, 3) world force of the air on frame and cage. Every force acts where it
arises, so a jet that hits one side of a module also turns it, through its rotor thrusts and its rods.

The `aero_effects` entries are `inflow`, `vrs`, `rotor_drag`, `ground`,
`jets`, `jet_delay`, `turbulence` and `body_drag`. Select ambient flow with `wind`.

## 1. Rotor thrust at fixed rotor speed

Per rotor, the airspeed is `V = v_rotor − u_air`, where `v_rotor = v + R (ω × r)`. The air velocity `u_air` is
the ambient wind, plus the jets of every other module at the rotor centre (averaged over the disk), plus the
wake turbulence. The axial component is `V_c = V·a` (positive when moving along the thrust axis, as in a
climb), the edgewise component is `V_e`, `λ_c = V_c/(ωR)` and `μ = V_e/(ωR)`.

Blade element (uniform inflow, untwisted-equivalent, one parameter b = σa/4) and momentum theory:

    C_T = b (θ (1 + 1.5 μ²) − λ_c − λ_i)
    λ_i = λ_h f(λ_c/λ_h) / sqrt(1 + (μ/λ_h)²),   λ_h = sqrt(C_T / 2)
    f(x) = −x/2 + sqrt(x²/4 + 1)                       climb (x ≥ 0)
         = (1.15 − 1.125x − 1.372x² − 1.718x³ − 0.655x⁴)/1.15   vortex-ring state (−2 < x < 0)
         = −x/2 − sqrt(x²/4 − 1)                       windmill (x ≤ −2)
    θ = C_T0/b + sqrt(C_T0/2),  C_T0 = kf/(ρ A R²)      (from hover)
    T = kf ω² · C_T / C_T0

The vortex-ring-state curve is Leishman's empirical induced-velocity fit (Leishman 2006, the correction NeuroBEM
uses, Bauersfeld 2021). It is divided by its hover value of 1.15 so that f(0) = 1. **With zero inflow,
T = kf ω² exactly** (the controllers' nominal model). This is tested bit for bit. C_T is solved by under-relaxed
fixed-point iteration (contraction factor about 0.3) per rotor. Thrust is floored at 0: the
windmill-brake state is outside the flight envelope. Edgewise flow gives translational lift (+1.8% at 1 m/s).

**b is identified, not measured.** b = 0.156 makes the lower module of Kiran's stacked pair keep 65% of hover
thrust at Δz = 13 cm in calm air (`aero_blade_slope`). A change of the rotor positions needs a new identification. The far
point (62 cm) barely depends on b. It is plausible for a
Crazyflie prop: σ ≈ 0.12–0.15 and a ≈ 4.5–5 /rad at Re ≈ 10⁴ give b ≈ 0.14–0.19 (derived, *unverified*).

Cross-check against RotorPy's induced-inflow term: RotorPy's k_z = 7.553e-7 means dT/dV_c = k_z ω, which is
about 1.7%/(m/s) at hover. This model's slope at hover is about 6%/(m/s). RotorPy says its drag values are
"mostly made up". With RotorPy's sensitivity, no jet velocity a Crazyflie can produce (≤ 2 v_h ≈ 8 m/s) could
cost the 35% that Kiran measured at 13 cm.

## 2. Rotor drag and flapping (RotorPy, Folk 2023)

    H = −k_d ω V_e(vector),  k_d = 1.025e-6 kg/rad × k³   (aero_rotor_drag_kd)
    M_flap = −k_flap ω (a × V),  k_flap = 0 for the Crazyflie × k⁴   (aero_flap_k)

RotorPy's axial k_z term is replaced by §1, so the inflow effect is not counted twice. Check: a bare module
moving at 1 m/s at hover rotor speed decelerates at 0.241 m/s² against RotorPy's 0.230 m/s². The 4.6% gap is
the frame drag of §5 (`bench_drag_decel`, test < 5%).

## 3. Ground and ceiling effect (Carter 2021)

Per rotor, the distance to the plane is measured along the rotor axis, s = h / a_z, with ẑ = s/r. This only
applies when a_z > 0.05; a rotor tilted more than about 87° gets no effect.

    ground:  T/T∞ = 1 / (1 − [D(ẑ) − D(ẑ_range)]),   D = 1/(16ẑ²) + ẑ/(d̂²+4ẑ²)^1.5 + (ẑ/2)/(2d̂²+4ẑ²)^1.5
                                                            + 2K_b ẑ/(d̂²/2+4ẑ²)^1.5
    ceiling: T/T∞ = 1/2 + 1/2 sqrt(1 + 1/(8ẑ²))        (only when `ceiling_z` is set)

The ground formula is the multirotor model with the fountain term (Sanchez-Cuevas, Heredia and Ollero 2017).
K_b = 2 and d̂ = 3.9 are Carter 2021's Crazyflie values (l = 90 mm, r = 23 mm). D(ẑ_range = 20) is subtracted
so that the effect is exactly 0 far from the ground and the curve stays continuous. The gain is capped at
`ground_max` = 1.25, because the model is singular near ẑ ≈ 0.3; Carter bounded it the same way.

The ceiling formula is Carter's Eq. 3, the model of Hsiao and Chirarattananon 2018. *Unverified*: the
equation was read from a text extraction of the PDF. The gain is capped at `ceiling_max` = 1.6 (Carter measured up to +60%).

Bench (`bench_ground_effect`): gain +21.4% at ẑ = 1, 10.9% at 2, 3.8% at 4, 0.93% at 8, 0.32% at 12.
Carter reports up to +20%, significant below ẑ = 4. The ground is the plane z = 0 of both simulators.

## 4. Rotor jets (Kiran 2025), delay, skew, turbulence (`jet.py`)

**Near field: one jet per rotor.** This is the actuator-disk slipstream mixing like a round jet:

    U_i = sqrt(T_r / (2ρA)), U_J = 2 U_i, r½0 = sqrt(3a/4)·sqrt(2) R = 0.788 R   (same momentum flux as the
          contracted slipstream, area A/2, at speed U_J, carried by the profile below)
    r½(z) = r½0 + S z,  u_c(z) = U_J r½0 / r½(z)      (momentum flux conserved)

**Far field: one merged jet per module** (Kiran, Ayanian and Breuer 2025, arXiv 2507.09463, Eqs. 1–5, Table I):

    U_i = sqrt(F/(2ρAn)), n = 4, F = |Σ T_r a_r|
    u_c = U_i Bd/(ζ − z0), r½ = S (ζ − z0) l, ζ = z/l
    Bd = 9.508, z0 = −6.0585, S = 0.0667, l = 32.5 mm × k

**Both** use the profile u = u_c / (1 + a ξ²)², with a = √2 − 1 and ξ = r/r½. The air moves along −a.

**`jet_gain`** (default 1 = the calibrated model) multiplies the jet velocity every receiver sees, near and far field and its turbulence; velocity-based effects (inflow, thrust loss) scale ~gain, momentum-based forces (frame and rod drag) ~gain², and a module's own thrust is untouched. A sensitivity knob, not a calibrated parameter.

**Merging.** u = (1 − w) u_rotors + w u_merged, with w a smoothstep over ζ ∈ [4.2, 6.5]. Kiran 2025 has the
jets merged by 6.5 l. Bauersfeld 2024 says merging happens between 1.5 and 2.5 motor distances, and 4.2 l is
1.5 × 92 mm (derived). The four rotor jets of one module combine by Reichardt's momentum superposition
(|u| = sqrt(Σ u_r²), along the u²-weighted direction; Reichardt 1943, the standard model for arrays of parallel
turbulent jets, *unverified*). A linear sum would put about 6 m/s between the jets at 13 cm,
more than one jet's own centreline speed. Different modules' jets add linearly. Gielis 2023 found that linear
sums of downwash forces under-predict dense aggregates at distance: this is a validity limit.

**Disk average.** A receiving rotor sees r½_eff² = r½² + a R² with the amplitude multiplied by r½²/r½_eff². This
keeps the volume flux, and it is exact for jets much narrower or much wider than the disk (derived).

**Why Kiran's merged law is used only beyond the merge.** It was fitted to particle image velocimetry (PIV, measured air speeds) of the merged jet. It carries
only about 8% of the thrust as momentum flux, so it cannot describe the near field. The near-field model
conserves momentum. Kiran's measured force on the lower module at 62 cm (95–98%) does match the weak far field
of the fitted law.

**Transport delay and skew.** Every substep, each rotor's thrust, centre and axis go into a ring buffer
(`jet_max_delay` = 1 s; at 960 Hz that is 6 MB per field at N = 64). A point at downstream distance ζ sees the
jet that left at t − τ:

    τ = Φ(ζ) l / U_conv,  Φ(ζ) = ∫0^ζ dζ'/φ(ζ')

Here φ is the blended centreline speed divided by U_i, tabulated per module. U_conv comes from the source
thrust low-passed over `jet_speed_tau` = 0.1 s, floored at 1% of hover thrust, so that a motor cut does not
freeze the wake in mid-air.

The jet is centred on the source's pose at t − τ, drifted by the source's wind × τ (skew). `aero_effects: [-jet_delay]`
removes both.

Measured delays (10% thrust step, 50% arrival, `transport_delay`): **15.6 ms at 10 cm, 70.8 ms at 30 cm,
161.5 ms at 50 cm**. Kiran's merged law alone would give 20, 84 and 180 ms; the slipstream near the rotors is
faster. The test allows 84 ms ± 25% at 30 cm. Times scale as √k (tested at k = 4: 2.00×).

**Wake turbulence.** Inside a jet, each receiving point gets an Ornstein–Uhlenbeck velocity n(t) (unit
variance, independent per point):

    u' = σ_l n + (σ_a − σ_l)(n·â)â
    σ_a = 0.25 ŭ, σ_l = 0.20 ŭ   (ŭ = local mean jet speed × sqrt(profile))
    time scale T = r½/u_c

The intensities are round-jet values in the self-similar region (Hussein, Capp and George 1994; Pope 2000),
*unverified* for rotor wakes: Kiran 2025 and Bauersfeld 2024 report none. For rotor receivers, σ is divided by
sqrt(1 + (R/r½)²), because the disk filters eddies smaller than itself (derived). These are statistics of the
physics, not tuned noise. Kiran's lower/upper fluctuation ratio is a check, not a target (§8).

The wind and the turbulence have random streams of their own, so turning one off never changes the other's draws.

## 5. Frame and cage drag

- **Frame:** F = ½ρ C_D A(d̂) |V| V, with V = u_air − v at the CoM, which excludes the module's own jets (kf
  contains them). C_D = 1.18 (Jain 2019). A(d̂) = Σ A_i |d̂_i| in body axes, with A = (4e-4, 4e-4, 1.2e-3) m² × k²
  (derived from the CF 2.x body size, *unverified*).
- **Cage rods:** each rod is cut into `drag_rod_segments` pieces (default 2, chosen for cost, §7), and each
  piece is a cylinder with C_D = 1.2 (Re ≈ 10²–10³). Only the flow normal to the rod counts, using that
  segment's own relative air, including ω × r (so rotating cages get angular drag) and the module's own jets
  (cage blockage). Forces act at the segment midpoints, so partial overlap gives torque.
- **Cage blockage by the module's own jets:** box cage 0.81% of thrust, tetra 0.01% (its rods are outside the
  rotor jets). Sugihara 2025 reports about 6% for a full housing; thin rods block far less.

## 6. Ambient wind (`wind.py`)

- `ou` (default, indoor, valid in hover): a random field with Gaussian spatial correlation, length
  `wind_length` = 1 m, built from 32 random Fourier modes whose amplitudes drift (Ornstein–Uhlenbeck processes) (`wind_tau` = 1 s). Every
  component has std `wind_sigma` = 0.1 m/s. Engineering judgement, *unverified*; Bauersfeld 2024 measured
  0.06–0.12 m/s of ambient air motion in an arena. It is sampled at each module's CoM (L = 1 m ≫ module size)
  and anywhere by `velocity_at`.
- `dryden`: MIL-F-8785C low-altitude filters per module. W20 = 7.72 m/s (light turbulence), altitude clamped to
  10–1000 ft, airspeed floored at `wind_dryden_vmin` = 1 m/s because the filters degenerate in hover. Each
  module gets its own realisation.
- `none`: only `wind_mean`.

`velocity_at(points, t)` returns the mean jets from the stored history plus the wind field, without
turbulence. It feeds the smoke tracers.

## 7. Cost

[performance.md](../performance.md#where-a-step-spends-its-time) has the time of a whole step. Every point that can
feel a jet asks every rotor: a cheap test first, then the full evaluation only inside the jet's cone. So the cost grows
with points times modules, and decides from about 64 modules on. `drag_rod_segments` (2) sets how many points a rod
of a stiff cage has.

## 8. Compared with measurements

The [scorecard](README.md#scorecard) has the values and their ranges. Its entries fly a **bare module** (`air_only` in `evidence/benches.py` sets `cage: none`), as Kiran and Carter did. A box cage would add its weight and the drag of 12 rods in the jet.

The lower module of a stacked pair, and the same module moved sideways at Δz/l = 4 (13 cm), as a fraction of hover thrust. Mean of three seeds:

| Δz, cm | 6.5 | 10 | 13 | 16 | 20 | 26 | 33 | 40 | 50 | 62 | 80 | 100 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Thrust | 0.61 | 0.62 | 0.64 | 0.71 | 0.89 | 0.92 | 0.92 | 0.92 | 0.93 | 0.93 | 0.95 | 0.96 |

| Δx/l | 0 | 1 | 2 | 3 | 3.7 | 4.5 | 6 |
|---|---|---|---|---|---|---|---|
| Thrust | 0.64 | 0.78 | 0.80 | 0.92 | 0.97 | 0.98 | 0.99 |

### Known gaps

1. **The upper module of a stacked pair.** Kiran measured 90 % of hover thrust at 13 cm; the model gives 99 %. Nothing in it lets the lower module act on the upper one. The air that the lower rotors draw in from above is about 1.5 % of their induced velocity at that distance and is not modelled. A vortex model or a fitted term would be needed.
2. **The far stacked point.** The model gives 0.934 at 62 cm against 0.95 to 0.98. Kiran's merged law is extrapolated from measurements that reached z/l ≈ 12, about 40 cm. The drag of the merged jet on the frame (area *unverified*) adds about 0.7 percentage points, and the indoor wind moves the mean of such a short measurement by about one point between seeds. The value was not tuned.
3. **Fluctuations in the wake.** The entry compares how much the thrust of the lower and of the upper module fluctuates. The colour bars of Kiran's Figs. 5b and 6b give 2.1 % and 0.13 % of the weight, a ratio of 16; the text says "two orders of magnitude", which the figure does not support. The model gives about 4.9 % and 0.2 to 0.3 %, a ratio of 16 to 23. So both are too strong: the lower one because the intensities are those of a round jet, *unverified* for rotor wakes, and the upper one because of the indoor wind, which Kiran's room did not have. The ratio passes partly because the two errors cancel, and is no independent validation.
4. **The steep part between 16 and 20 cm.** The lower module goes from 0.71 to 0.89 of its thrust where the four jets merge (z/l from 4.2 to 6.5). No published data constrains the curve between 13 and 62 cm; Kiran gives only the end points. This is the distance at which many structures dock.
5. **Limits of the model.** Jets pass through the ground, and there is no jet along the wall or the floor. The sideways velocity of a jet, about a twentieth of the axial one, is left out. Jets of different modules add up linearly (Gielis 2023 found that this underestimates dense groups at a distance). Delay and skew assume that the wake keeps moving along the axis it left on. The model is quasi-steady: it does not know whether a module is approaching or leaving, although Kiran measured a difference.
