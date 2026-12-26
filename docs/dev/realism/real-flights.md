# Compared with recorded flights

How far does the simulator drift from a real drone, when both get the same rotor speeds?

**After half a second, the simulated drone is 69 cm from the real one, which moved 68 cm in that time.** Over half a second without a controller, the full simulation predicts the position no better than assuming that the drone stands still. Nearly all of that error is in how the drone turns. The forces are right: with the recorded attitude given, the error is 9 cm, and the recording's own sensors do not agree better than 8 cm.

```bash
python simulate.py --scenario scenarios/realism/real_flights.yaml
```

This downloads about 50 MB once, takes about 6 minutes on three processor cores for MuJoCo and PyBullet, and writes `real_flights.md`, `.json` and `.png` to `results/real_flights-full/`. Nothing in it is random, so there are no seeds. Isaac Sim joins with `--cluster true`.

## The recordings

Busetto et al. 2025, *Nonlinear System Identification Nano-drone Benchmark* ([arXiv 2512.14450](https://arxiv.org/abs/2512.14450), [repository](https://github.com/idsia-robotics/nanodrone-sysid-benchmark)): 15 flights of a Crazyflie 2.1 Brushless with two decks, 45 g, indoors, 100 samples per second. Twelve are for fitting ("train"). Three, the Melon flights, are for testing: 65 s each, up to 3 m/s and 56° of tilt.

**The repository has no licence.** Its files may not be passed on, so neither the data nor any of its code is here. `evidence/recordings.py` fetches the data from fixed commits, checks them, and keeps them in `results/`, which git ignores.

## The measure

It is the paper's. A window starts at every sample of the test flights, 19,347 in all. The simulator gets the recorded position, velocity, attitude, turn rate and rotor speeds at the start, and then only the recorded rotor speeds, each held for 10 ms. After 1 to 50 samples (0.5 s) its state is compared with the recording. The error is the mean distance over all windows, and for the attitude the mean angle. No controller corrects anything, so small errors of the torque grow fast.

The authors' code joins the three flights before it shifts the truth, so a few windows at the end of a flight are compared with the start of the next one. This adds up to 2 % to their table. The table below does the same, to be comparable. All other numbers here leave it out.

## The drone

It is [`crazyflie_brushless.yaml`](../../../modular_uav/drones/crazyflie_brushless.yaml), which was written from data sheets and published measurements. Two settings differ. The mass is 45 g, as weighed by the authors. The largest thrust is the data sheet's, so that no recorded speed is cut off. Nothing was fitted to the test flights. Where a line below says *fitted*, the value was read from the twelve training flights.

## Frames, units and motor order

Everything maps one to one: world z up, body x forward and y left, quaternions x y z w from body to world, turn rate in the body frame, rotor speeds in rad/s for M1 to M4 (front right, back right, back left, front left). Four checks show it:

- **Frames.** The gyro agrees with the change of the attitude on every axis (correlation 0.96 to 1.00). The accelerometer turned by the attitude, less gravity, agrees with the change of the velocity (0.83 to 0.98).
- **Thrust.** The summed squares of the rotor speeds follow the accelerometer's upward axis (0.96 to 0.99).
- **Motor order and turning direction.** Of all 24 orders of the motors, the simulator's explains most of the fast changes of the turn rate: 73 %. The next best order explains 28 %. The report repeats this check. The benchmark's own code has the sign of the yaw torque the other way round from its paper; it has no effect there, because that torque is switched off. The flights agree with the paper and with the simulator.
- **Protocol.** The paper's naive model, computed here, gives the paper's 12 numbers to the last digit. Its physics model, computed the same way, agrees within 1 %.

## Next to the benchmark's models

Mean error after 0.5 s:

| Model | Position, m | Velocity, m/s | Attitude, rad | Turn rate, rad/s |
|---|---|---|---|---|
| Naive: nothing changes | 0.680 | 1.475 | 0.304 | 0.884 |
| Physics: thrust fitted, turn rate held | 0.127 | 0.578 | 0.254 | 0.884 |
| Residual: a neural network | 0.171 | 0.572 | 0.227 | 0.901 |
| Phys+Res: Physics corrected by a neural network | 0.112 | 0.556 | 0.231 | 0.598 |
| LSTM: a neural network with memory | 0.257 | 0.741 | 0.233 | 1.241 |
| **Simulator as it is**, MuJoCo | 0.690 | 3.653 | 1.642 | 15.140 |
| **Simulator as it is**, PyBullet | 0.706 | 3.830 | 1.672 | 15.882 |
| **Simulator as it is**, Isaac Sim | 0.695 | 3.618 | 1.645 | 15.796 |
| **Simulator, turn rate held**, MuJoCo | 0.120 | 0.513 | 0.252 | 0.884 |
| **Simulator, turn rate held**, PyBullet | 0.121 | 0.513 | 0.252 | 0.884 |
| **Simulator, turn rate held**, Isaac Sim | 0.121 | 0.513 | 0.252 | 0.884 |

The paper's physics model leaves the torques out. Its authors found that the torque computed from the rotor speeds made the prediction worse, because a slow part of the real torque is not in it. They suspected the simple rotor model. *Turn rate held* makes the same simplification with the simulator's forces, so it is the fair comparison: 6 % better in position and 11 % better in velocity, without a value fitted to these flights.

![Error against time ahead, for the simulator and the models of the paper](real-flights.png)

With turning predicted too, the simulator stays level with the paper's physics model for 0.1 s (1.2 against 1.3 cm). It is 4 cm off after 0.2 s and 15 cm after 0.3 s. After 1 s it is 1.6 m off, while the real drone moved 1.2 m; with the turn rate held it is 0.7 m, with the attitude given 0.3 m.

## One effect at a time

Mean error after 0.5 s, MuJoCo. The first two lines use every window, the others every tenth. PyBullet's positions are within 2.5 % of these, Isaac Sim's within 2 %.

| Case | Position, cm | Velocity, m/s | Attitude, rad |
|---|---|---|---|
| **as it is** | 68.9 | 3.65 | 1.64 |
| turn rate held | 11.7 | 0.50 | 0.25 |
| **attitude given**: only the forces count | 8.8 | 0.28 | |
| … without drag | 9.0 | 0.25 | |
| … without the effect of airspeed on thrust | 9.0 | 0.29 | |
| … thrust per squared speed fitted | 7.8 | 0.24 | |
| … rotor speeds from the motor commands, with the simulator's motor lag | 8.8 | 0.28 | |
| … the same with motors that follow at once | 9.7 | 0.32 | |
| no reaction to speeding up a rotor | 68.9 | 3.65 | 1.64 |
| larger inertia, published for the drone with propeller guards | 56.0 | 3.54 | 2.16 |
| inertia fitted | 51.6 | 3.40 | 2.26 |
| **tilting moment fitted** | 29.3 | 1.79 | 1.04 |
| tilting moment and inertia fitted | 20.2 | 1.24 | 0.70 |
| everything fitted | 19.3 | 1.19 | 0.65 |
| the recording itself: accelerometer and gyro, integrated | 7.7 | 0.24 | 0.02 |

**Turning: a moment is missing.** Air from the front lifts the nose of the real drone, and the simulator has no such moment for this drone. It grows with airspeed times rotor speed, about 1.1 mN m at 1.4 m/s. One number for it (`aero_flap_k` = 1.16e-7 kg m/rad), read from the training flights, accounts for 90 % of the slow torque in the test flights that the rotors' thrust does not explain. This is the slow torque that the paper's authors saw and left open. The term is in the simulator, and the drone file sets it to 0, as an assumption. What causes the moment is an open question.

**Inertia.** The training flights suggest 3.8, 4.1 and 5.7e-5 kg m² instead of the drone file's 1.8, 2.4 and 3.0e-5. The authors did not measure it either; they took theirs from another simulator.

- **The two decks explain 5 to 9 % of the difference.** The [Flow deck](https://www.bitcraze.io/products/flow-deck-v2/) weighs 1.6 g and the [AI-deck](https://www.bitcraze.io/products/ai-deck/) 4.4 g. Both sit about a centimetre from the drone's centre (*estimated*), so they add 0.19, 0.12 and 0.15e-5 kg m².
- **Propeller guards would explain it.** With guards, at 44 g, Gräfe 2026 found 3.3, 3.6 and 5.9e-5, within 15 % of these flights. Guards also fit the weight: the drone with both decks weighs 40 g, with guards 43, and the authors weighed 45. The paper does not say whether the drone had them, so this stays *unverified*, and the drone file stays as it is.

**Thrust.** The drone file gives 2.6 % more thrust than these flights show, half of the 5 % by which the file lets one unit differ from the next.

**Motor lag.** The logged motor commands are shares of the battery voltage. Through the drone file's thrust curve and its lag of 58 ms they give the measured rotor speeds within 397 RPM (root mean square, at about 16,700 RPM in hover). Without lag it is 1,271 RPM. Predicted rotor speeds are as good here as measured ones.

**Drag.** The accelerometer shows 2.75e-6 kg/rad in the training flights, 15 % less than the drone file. The recorded velocity still fits a little better without drag. It cannot settle the question: the drag it suggests moves by 0.3 to 0.5e-6 kg/rad when the attitude is shifted by a single sample of 10 ms, and the velocity reads 2 to 9 % more than the change of the recorded position.

## Limits

- One drone, one room, one kind of test flight. The default drone of the simulator, the brushed Crazyflie, was not compared. Its public recordings have no position or attitude, so this measure does not work on them.
- Single drones without cages. Docked modules, jets between drones and cages are not tested here.
- Half a second without a controller is a hard test of the torques. In a flight, the controller corrects such errors within a fraction of a second, but it does so with other rotor speeds than a real drone.
- With everything fitted, 19 cm are left, against 12 cm when turning is not predicted at all. So the torque is not fully understood: the attitude is still off by 0.65 rad.
- The recordings are filtered, and the authors shifted the motor signals in time to match the accelerometer. The position comes from the drone's own estimate, which uses motion capture.
