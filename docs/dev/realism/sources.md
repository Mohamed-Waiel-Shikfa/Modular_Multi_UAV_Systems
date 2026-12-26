# Where the targets of the scorecard come from

Every entry of the [scorecard](README.md#scorecard) compares the simulator with a published number. This table says exactly where that number stands and how the accepted range follows from it. The entries themselves are in the [registry](../../../scenarios/realism/scorecard.yaml).

Three kinds of range are mixed here: a range that the authors report, a tolerance that this project chose around one measured value, and a stand-in where no direct measurement exists. Agreement with a value that was used to set the model is a calibration, not a test. None of these measurements covers docking or structures of mixed sizes.

| Entry | Published value, and where it stands | Accepted range |
|---|---|---|
| Motor time constant (`motor_step`) | **72 ms**, identified from the first Crazyflie flight. Eschmann, Albani & Loianno (2024), §IV-A, Fig. 2. The same section reads about 73 ms from the Bitcraze step response, averaging both edges. These are first-order time constants. [Paper][eschmann] | 70–74 ms, chosen around the value. It also set the model |
| Thrust curve (`pwm_curve`) | A whole Crazyflie 2.0 weighed on a scale, and a quadratic from rotor speed to thrust. Bitcraze, *PWM to Thrust*, "Old measurements (2015)". The model fits a cubic in motor voltage to it. [Bench data][pwm] | At most 3 % error of the fit. It also set the model |
| Loaded voltage (`battery`) | **3.67 V at 2.11 A** in the row of 56.25 % throttle (28.6 g on the scale), and 3.30 V at 4.44 A at 93.75 %. These are readings of the stand's power box. [Bench data][pwm] | 3.62–3.72 V, chosen around the row next to hover. Two other rows of the same table set the resistance of the battery |
| Gyro at rest (`imu_static`) | **0.014 °/s/√Hz**, about 2.44 × 10⁻⁴ rad/s/√Hz. Bosch BMI088 product flyer, page 1, "Noise density (typ.)". [Bosch flyer][bosch] | 2.16–2.64 × 10⁻⁴, chosen around 2.4 × 10⁻⁴. It also set the model |
| Accelerometer in hover (`imu_hover`) | AirSim and one hover dataset. The value of 3.0 m/s² and its range could not be traced to a Crazyflie or to a figure of AirSim. [AirSim paper][airsim] | 1.5–5.0 m/s², a stand-in, *unverified* |
| Jitter of the position estimate (`estimate_jitter`) | **3.9 mm (Lighthouse 1)** and **0.7 mm (Lighthouse 2)** with the Kalman filter, standing still. Taffanel et al. (2021), Table III. Eq. 15 defines jitter as the root mean square of the distance between successive estimates, so it depends on the sampling and is not the accuracy. [Paper][taffanel] | 0.7–3.9 mm, the two configurations |
| Stacked pair (`stacked_pair`) | The lower Crazyflie keeps **65 % of its hover thrust** at Δz/l = 4, that is 13 cm with l = 32.5 mm. Kiran, Ayanian & Breuer (2025), §II-A for the force stand, §III-A and Fig. 6(a) for the result. [Paper][kiran] | 58–72 %, chosen around the value. It also set the blade slope of the model |
| Far pair (`far_pair`) | **95–98 %** beyond Δz/l = 19, about 62 cm. Kiran et al., §III-A and Fig. 6(a). [Paper][kiran] | 95–98 %, as reported |
| Pair with a sideways offset (`offset_decay`) | The effect nearly disappears beyond **Δx/l = 3.7**, about 12 cm. Kiran et al., §III-A and Fig. 6(a). [Paper][kiran] | 95–100 %, a reading of "nearly" |
| Fluctuation of the thrust (`fluctuation_ratio`) | The colour bars of Figs. 5(b) and 6(b) in Kiran et al. give, at Δz/l = 4, **2.1 × 10⁻²** of the weight for the lower drone and **1.3 × 10⁻³** for the upper one, a ratio of **about 16**. The text says "roughly two orders of magnitude", which the figure does not support. Bare Crazyflies in a room without wind, records of 30 s at 20 kHz. [Paper][kiran] | 8–32, a factor of 2 around 16 |
| Ground effect (`ground_effect`) | **About 20 %** more thrust near the floor. Carter, Bouchard & Quinn (2021), pp. 1398–1405. The exact point and height behind the 20 % were not checked in the full text. [Paper][carter] | 16–24 %, chosen around the value |
| Drag (`drag_decel`) | `k_d` = **10.2506 × 10⁻⁷ kg/rad** in RotorPy's Crazyflie file. Folk, Paulos & Kumar (2023), who call their drag values approximate. The entry compares the deceleration at 1 m/s with that model. [Paper][rotorpy] · [Parameter file][rotorcode] | At most 5 % off. The drag of the model comes from this file, so this checks the calculation |
| Circular tracking (`tracking_rmse`) | *Crazyflow* (2026) reports how well single real drones follow its own paths (Fig. 10). The range of 10–60 mm was not verified as a published one, and the simulated circle is flown by a structure of four modules. [Paper][crazyflow] | 10–60 mm, a stand-in, *unverified* |
| Hover jitter (`hover_jitter`) | No published value found. It is the jitter of the true position around its mean, unlike `estimate_jitter` | Only reported |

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
