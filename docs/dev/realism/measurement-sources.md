# Realism scorecard measurement sources

The Fall thesis runs were simulations. External bench and flight data informed individual model components and supplied comparison points. Agreement with a value used to tune a model is a calibration check. The Fall evidence contains no hardware docking or mixed-size assembly flights.

The comparison bands below are the values used by the [scorecard registry](../../../scenarios/realism/scorecard.yaml). A project acceptance range, an author-reported range and a statistical confidence interval are different things. The simulated column is the archived Fall MuJoCo scorecard (`scorecard.json`, kept with the thesis deliverables outside this repository), rounded for readability. Current reruns can differ.

| Scorecard check | External value and exact source location | Project target or band | Fall simulation |
|---|---|---|---|
| Motor time constant (`motor_step`) | **72 ms**, identified from the first Crazyflie flight. Eschmann, Albani & Loianno (2024), §IV-A, Fig. 2. The same section reads ≈73 ms from the Bitcraze step response, averaging both edges. These are first-order time constants. [Paper][eschmann] | 70–74 ms, project tolerance around the fitted value | 72.0 ms |
| Thrust curve (`pwm_curve`) | Crazyflie 2.0 whole-vehicle scale measurements and the RPM-to-thrust quadratic in Bitcraze’s *PWM to Thrust*, “Old measurements (2015)” → “Thrust measurement” and “Observations”. The project converts the vehicle thrust fit to per-motor thrust and fits a cubic in motor voltage. [Bench data][pwm] | ≤3% maximum fit error, project tolerance | 2.79% |
| Loaded voltage (`battery`) | **3.67 V at 2.11 A**, Bitcraze’s 56.25% PWM row (28.6 g scale reading). At 93.75% PWM the same table gives **3.30 V at 4.44 A**. These are supply readings from the thrust stand’s power box. [Bench data][pwm] | 3.62–3.72 V, project tolerance around the selected proxy for hover | 3.691 V |
| Static gyro noise (`imu_static`) | **0.014 °/s/√Hz**, about **2.44 × 10⁻⁴ rad/s/√Hz**, Bosch BMI088 product flyer, page 1, “Noise density (typ.)”, gyroscope row. This is a component specification. [Bosch flyer][bosch] | 2.16–2.64 × 10⁻⁴ rad/s/√Hz, project band around 2.4 × 10⁻⁴ | 2.41 × 10⁻⁴ rad/s/√Hz |
| Accelerometer in hover (`imu_hover`) | The registry cites AirSim and an unidentified hover dataset. The exact 3.0 m/s² target and 1.5–5.0 range could not be traced to a Crazyflie measurement or a specific AirSim figure. [AirSim paper][airsim] | 1.5–5.0 m/s², unverified proxy | 1.78 m/s² |
| Lighthouse estimate jitter (`estimate_jitter`) | **3.9 mm (Lighthouse 1)** and **0.7 mm (Lighthouse 2)** with the EKF in the stationary test, Taffanel et al. (2021), Table III. Eq. 15 defines jitter as RMS distance between successive estimates. These are two configurations. Jitter depends on sampling and differs from position accuracy. [Paper][taffanel] | 0.7–3.9 mm, project envelope across the two configurations | **0.139 mm**, below band (the scorecard's bias-estimating EKF; the stock 9-state filter of `hover_jitter.yaml` gives 2.11 mm, in band) |
| Stacked-pair thrust (`stacked_pair`) | **65% of nominal hover thrust** for the lower Crazyflie at vertical separation Δz/l = 4, or **13 cm**, using l = 32.5 mm (body centre to rotor axis). Kiran, Ayanian & Breuer (2025), §II-A for the force-stand setup and §III-A, Fig. 6(a) for the result. This point informed the project's inflow calibration. [Paper][kiran] | 58–72% of hover thrust, project tolerance | 60.35% |
| Far-pair thrust (`far_pair`) | **95–98%** of hover thrust beyond Δz/l = 19 (about **62 cm**), Kiran et al., §III-A and Fig. 6(a). The benchmark evaluates the approximate boundary at 0.62 m. [Paper][kiran] | 95–98%, taken from the authors’ reported range | **92.84%**, below band |
| Laterally offset pair (`offset_decay`) | Downwash’s effect on thrust nearly disappears beyond **Δx/l = 3.7** (about **12 cm**), Kiran et al., §III-A and lower-drone thrust map in Fig. 6(a). The benchmark uses Δz/l = 4 and samples at Δx/l = 3.7. [Paper][kiran] | 95–100%, a project interpretation of near-recovery, with a 97% target | 95.26% |
| Wake-force fluctuations (`fluctuation_ratio`) | Lower-drone thrust standard deviation is **roughly two orders of magnitude** above the upper drone’s under aligned conditions, Kiran et al., §III-A and Figs. 5(b), 6(b). [Paper][kiran] | 30–300×, project band around the 100× scale, sampled at Δz/l = 4 | **12.6×**, below band |
| Ground-effect gain (`ground_effect`) | Carter, Bouchard & Quinn (2021), pp. 1398–1405, measured thrust near surfaces. Project notes attribute the **~20%** near-floor reference to this study. The exact plot point and test height behind the 20% were not independently verified in the full text. [Paper DOI][carter] | 16–24% gain, project band | +21.4% |
| Horizontal drag (`drag_decel`) | Folk, Paulos & Kumar (2023), *RotorPy*, aerodynamic model and Crazyflie parameter file. The `k_d` entry is **10.2506 × 10⁻⁷ kg/rad**, rounded to 1.025 × 10⁻⁶ in the project. RotorPy flags the drag estimate as approximate. The comparison uses a model prediction at **1 m/s**. [Paper][rotorpy] · [Parameter file][rotorcode] | ≤5% relative difference against the reference model | 4.57% |
| Circular tracking (`tracking_rmse`) | *Crazyflow* (2026), trajectory-tracking results and Fig. 10, reports real single-drone tracking on its own trajectories and platforms. The exact **10–60 mm** envelope was not verified as a published band. The Fall circle uses the centroid of a docked four-module assembly. [Paper][crazyflow] | 10–60 mm, cross-platform proxy | 38.7 mm |
| Hover jitter (`hover_jitter`) | No external target in the registry. This is true-position RMS jitter about the mean, distinct from successive differences in the position estimate. | Reported only | 5.02 mm |

Ten of thirteen banded checks fell within their configured ranges. Three missed: Lighthouse jitter, far-pair thrust and wake-force fluctuations. The scorecard mixes calibration checks, comparisons to external measurements and engineering proxies. Physical validation of near-field docking remains open.

[eschmann]: https://arxiv.org/html/2404.07837
[pwm]: https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/pwm-to-thrust/
[bosch]: https://www.bosch-sensortec.com/media/boschsensortec/downloads/product_flyer/bst-bmi088-fl000.pdf
[airsim]: https://arxiv.org/abs/1705.05065
[taffanel]: https://arxiv.org/html/2104.11523
[kiran]: https://arxiv.org/html/2507.09463v1#S3.SS1
[carter]: https://doi.org/10.2514/1.J059787
[rotorpy]: https://arxiv.org/abs/2306.04485
[rotorcode]: https://github.com/spencerfolk/rotorpy/blob/main/rotorpy/vehicles/crazyflie_params.py
[crazyflow]: https://arxiv.org/html/2606.01478
