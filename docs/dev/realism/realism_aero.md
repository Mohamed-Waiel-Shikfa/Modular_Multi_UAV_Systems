# Realism layer: analytic aerodynamics (`aero: analytic`)

Code: `modular_uav/physics/aero.py` (thrust, drag, ground and ceiling, benches), `jet.py` (rotor jets, delay,
skew, wake turbulence), `wind.py` (ambient wind). Tests: `tests/test_realism_aero.py`. Bench scenarios:
`scenarios/realism/{stacked_pair,offset_pair,ground_sweep}.yaml`. Level: **L1** (quasi-steady closed form with
measured constants). `aero: none` keeps the Task 1 stub (thrust = kf ω², nothing else).

Frames: world z up; body as upstream (rotor plane z = 0, origin at the CoM). Units: SI, rotor speed in rad/s.
Output per substep (contract in `physics/realism.py`): thrust (N, 4) along each rotor axis, `F_rotor` (N, 4, 3)
world force at each rotor (H force), `F_body` (N, 3) world force at the CoM (frame and cage-rod loads),
`tau_body` (N, 3) world torque about the CoM (rod loads, flapping). The orchestrator adds the torque of the
rotor forces, so a jet that hits one side of a module produces a torque through its rotor thrusts and rod loads.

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
fixed-point iteration (contraction factor about 0.3) per rotor in a numba kernel. Thrust is floored at 0: the
windmill-brake state is outside the flight envelope. Edgewise flow gives translational lift (+1.8% at 1 m/s).

**b is identified, not measured.** b = 0.14 makes the lower module of Kiran's stacked pair keep 65% of hover
thrust at Δz = 13 cm (`aero_blade_slope`). A least-squares fit to both Kiran stacked points (13 cm → 0.65 and
62 cm → 0.965) gives the same value, because the far point barely depends on b. It is plausible for a
Crazyflie prop: σ ≈ 0.12–0.15 and a ≈ 4.5–5 /rad at Re ≈ 10⁴ give b ≈ 0.14–0.19 (derived, *unverified*).

Cross-check against RotorPy's induced-inflow term: RotorPy's `k_z = 7.553e-7` means dT/dV_c = k_z ω, which is
about 1.7%/(m/s) at hover. This model's slope at hover is about 6%/(m/s). RotorPy says its drag values are
"mostly made up". With RotorPy's sensitivity, no jet velocity a Crazyflie can produce (≤ 2 v_h ≈ 8 m/s) could
cost the 35% that Kiran measured at 13 cm.

## 2. Rotor drag and flapping (RotorPy, Folk 2023)

    H = −k_d ω V_e(vector),  k_d = 1.025e-6 kg/rad × k³   (aero_rotor_drag_kd)
    M_flap = −k_flap ω (a × V),  k_flap = 0 for the Crazyflie × k⁴   (aero_flap_k)

RotorPy's axial `k_z` term is replaced by §1, so the inflow effect is not counted twice. Check: a bare module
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

The ceiling formula is Carter's Eq. 3, the model of Hsiao and Chirarattananon 2018. *Unverified*: I read the
equation from a text extraction of the PDF. The gain is capped at `ceiling_max` = 1.6 (Carter measured up to +60%).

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
turbulent jets, *unverified* in this session). A linear sum would put about 6 m/s between the jets at 13 cm,
more than one jet's own centreline speed. Different modules' jets add linearly. Gielis 2023 found that linear
sums of downwash forces under-predict dense aggregates at distance: this is a validity limit.

**Disk average.** A receiving rotor sees r½_eff² = r½² + a R² with the amplitude multiplied by r½²/r½_eff². This
keeps the volume flux, and it is exact for jets much narrower or much wider than the disk (derived).

**Why Kiran's merged law is used only beyond the merge.** It was fitted to PIV of the merged jet. It carries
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
162.5 ms at 50 cm**. The spec's 20/84/180 ms come from Kiran's merged law alone; the near-field slipstream is
faster. The test band is 84 ms ± 25%. Times scale as √k (tested at k = 4: 2.00×).

**Wake turbulence.** Inside a jet, each receiving point gets an Ornstein–Uhlenbeck velocity n(t) (unit
variance, independent per point):

    u' = σ_l n + (σ_a − σ_l)(n·â)â
    σ_a = 0.25 ŭ, σ_l = 0.20 ŭ   (ŭ = local mean jet speed × sqrt(profile))
    time scale T = r½/u_c

The intensities are round-jet values in the self-similar region (Hussein, Capp and George 1994; Pope 2000),
*unverified* for rotor wakes: Kiran 2025 and Bauersfeld 2024 report none. For rotor receivers, σ is divided by
sqrt(1 + (R/r½)²), because the disk filters eddies smaller than itself (derived). These are statistics of the
physics, not tuned noise. Kiran's lower/upper fluctuation ratio is a check, not a target (§8).

Draws come from a child generator spawned from the "aero" stream (`rng.spawn(2)`: wind and turbulence). Turning
one off never changes the other's draws.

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
  `wind_length` = 1 m, built from 32 random Fourier modes with OU amplitudes (`wind_tau` = 1 s). Every
  component has std `wind_sigma` = 0.1 m/s. Engineering judgement, *unverified*; Bauersfeld 2024 measured
  0.06–0.12 m/s of ambient air motion in an arena. It is sampled at each module's CoM (L = 1 m ≫ module size)
  and anywhere by `velocity_at`.
- `dryden`: MIL-F-8785C low-altitude filters per module. W20 = 7.72 m/s (light turbulence), altitude clamped to
  10–1000 ft, airspeed floored at `wind_dryden_vmin` = 1 m/s because the filters degenerate in hover. Each
  module gets its own realisation.
- `none`: only `wind_mean`.

`velocity_at(points, t)` returns the mean jets from the stored history plus the wind field, without
turbulence. It feeds the smoke tracers.

## 7. Cost (i7-1360P, numba 0.68.1)

One `forces` call, box cages, modules stacked 15 cm apart (4×4×4 at N = 64; 8×8×4 at N = 256):

| N | points P | pairs P·N | 1 thread | 4 threads | 8 threads |
|---|---|---|---|---|---|
| 4 | 116 | 464 | 0.29 ms | 0.30 ms | 0.30 ms |
| 64 | 1856 | 118 784 | 3.4 ms | 2.6 ms | 1.9 ms |
| 256 | 7424 | 1 900 544 | 25 ms | 13 ms | 9.7 ms |

The jet kernel is O(P·N): a cheap cull, then the full evaluation only for points inside a source's jet cone.
It runs in parallel (prange over points, with no reductions, so results are deterministic) above
`aero_parallel_min` = 2000 pairs. That threshold is measured: at 464 pairs the serial and 8-thread versions are
equal; at 1856 pairs they take 63 µs and 39 µs. Both builds are cached on disk.

`drag_rod_segments` = 2 keeps N = 64 under the 5 ms budget on one thread; with 4 segments it takes 6.2 ms.

## 8. Scorecard results (default seed 0)

The benches fly a **bare module** (`_bench_cfg` sets `cage: none`), as Kiran and Carter did, whatever cage the calling scenario uses. Before this the scorecard's own default cage (box) added 3 g and 12 rods of drag in the jet: far pair 0.928, fluctuation ratio 12.6, stacked pair 0.603, offset 0.953.

| Bench | Model | Target (source) | Status |
|---|---|---|---|
| Lower at Δz = 13 cm (`bench_stacked_pair`) | 0.648 | 0.65 ± 0.07 (Kiran 2025) | pass (b identified here) |
| Lower at 62 / 80 / 100 cm (`bench_far_pair`) | 0.945 / 0.958 / 0.969 | 0.95–0.98 | **62 cm misses by 0.5 pt** (xfail; frame drag about 0.6 pt; wind realisation ±1 pt) |
| Upper at 13 cm | 0.9998 | 0.90 ± 0.05 | **fails: no mechanism** (xfail) |
| Lateral offset at Δx/l = 3.7 (`bench_offset_decay`) | 0.979 | > 0.95 | pass |
| Lower/upper force std at Δz/l = 4 (`bench_fluctuation_ratio`) | 27.5 (5.4% W vs 0.20% W) | 16 (Figs. 5b/6b colour bars), band 8–32 | pass; the lower std is 2.5× Kiran's 2.1% W |
| Ground effect at ẑ = 1 / ẑ = 8 | +21.4% / +0.93% | +20% ± 4% / < 1% (Carter 2021) | pass |
| Drag deceleration at 1 m/s (`bench_drag_decel`) | 4.6% error | < 5% (RotorPy) | pass |
| Transport delay, 30 cm | 70.8 ms | 84 ms ± 25% (derived) | pass |

Stacked sweep, lower module (fraction of hover): Δz = 6.5 cm 0.631, 10 cm 0.640, 13 cm 0.648, 16 cm 0.730,
20 cm 0.906, 26 cm 0.922, 33 cm 0.926, 40 cm 0.930, 50 cm 0.936, 62 cm 0.945, 80 cm 0.958, 1 m 0.969.
Offset sweep at Δz/l = 4: Δx/l = 0 0.648, 1 0.755, 2 0.822, 3 0.945, 3.7 0.979, 4.5 0.992, 6 0.998.

### Known gaps (expected failures, with evidence)

1. **Upper module of a stacked pair.** Kiran measured 90% at 13 cm; the model gives 99.98%. Nothing in the
   analytic model lets the lower module act on the upper one: the lower rotors' upstream induced velocity at
   5.6 R is about 1.5% of v_i and is not modelled. The vortex level (M3) or a fitted interaction term is needed.
2. **Far stacked point.** The model gives 0.945 at 62 cm against 0.95–0.98. Kiran's merged law is extrapolated
   from PIV that reached z/l ≈ 12, and the frame drag of the merged jet on the body (area *unverified*) adds
   about 0.7%.
3. **Fluctuation ratio.** The model gives 27.5; Kiran's colour bars give 16 (lower 2.1% W, upper 0.13% W), not 100 (the text's "two orders"). The model's lower std is 5.4% W, 2.5× too high (round-jet turbulence intensities, *unverified* for rotor wakes), and the upper's 0.20% W is its indoor wind (σ 0.1 m/s, judgement; Kiran's room was wind-free and the upper's floor 0.06% W is sensor and rotor noise). The ratio passes partly by two errors of the same sign; it is not an independent validation. With `wind: off` the ratio is infinite.
4. **Steep recovery between 16 and 20 cm.** The lower module goes from 0.73 to 0.91 across the merge window
   (z/l 4.2–6.5). No published data constrains the shape of the curve between 13 and 62 cm; Kiran gives only the
   end points.
5. **Validity limits.** Jets pass through the ground (no wall jet). The lateral jet velocity (about 1/20 of
   axial, Kiran) is omitted. Jets from different modules add linearly (Gielis 2023). Delay and skew assume the
   wake keeps moving along the axis it left on (frozen convection). The model is quasi-steady: there is no
   approach/retreat hysteresis (Kiran's CrazyRail results), which needs the vortex level.

## 9. Integration (realism: full, aero: analytic, default seed)

Run on 2026-11-28 with the other realism stubs (actuators, sensing, bushing) still at Task 1 behaviour:

| Scenario | mujoco | pybullet |
|---|---|---|
| `tetra/4/base` | PASS, hover error 0.3 cm, slot 0.00 cm | PASS, hover error 0.3 cm, slot 0.00 cm |
| `box/3x3/base` | PASS, hover error 3.9 cm, slot 0.02 cm | **FAIL**, hover error 5.2 cm (check < 5 cm), slot 0.00 cm |

The box/3x3 pybullet failure is the hover check, by 0.2 cm. The flat 3×3 assembly flies with every module in
ground effect at take-off and with the cage-rod drag and wind on. The controller gains were not retuned for the
inflow-dependent thrust (§1 adds vertical damping and translational lift). Per spec §12 this is the lead's
retune (Task 8). The physics was not changed to pass.
