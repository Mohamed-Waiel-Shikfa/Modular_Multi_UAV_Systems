# Flight control under `realism: full`

Real motors are slow, no two units are alike, and the controller sees an estimate instead of the truth. This page says what the controller needs because of that, and which structures still fail. The controller itself is in [dock.md](../dock.md#controllers). Level: L1.

The settings below follow the model that they compensate for, not the preset, so any mix of models gets a controller that fits. Under `realism: ideal` all of them are off.

| Setting | Automatic value | Follows |
|---|---|---|
| `freq` | 480 Hz, else 240 Hz | any of analytic air, compliant welds, real motors, onboard sensing or wind |
| `motor_lag_comp`, `att_ki_ratio`, `pos_froude` | `motor_tau_rise`, 0.1, true | `actuators: crazyflie` |
| `assembly_rate` | `whole`, or `mean` with `positioning: uwb` or `none` | `structure: compliant` or `elastic` |
| `yaw_rolloff_hz` | 2 Hz, lower for large rotors | `structure: elastic`, or rotors whose inertia counts ([why](../physics.md#control)) |
| `hover_controller` | `geometric`, else `stock` | `actuators: crazyflie` or `sensing: onboard` |

## Slow motors need compensation

A rotor follows its command with a time constant τ of 72 ms. Behind an attitude loop with natural frequency ω and damping ζ, the closed loop is

    τ s³ + s² + 2ζω s + ω² = 0

which is stable only for ω < 2ζ / τ = 1.6 / 0.072 = 22 rad/s. The loop runs at 20 rad/s (`att_wn_rp`), right at that edge, and the estimator, the coarse motor command and the filters of the firmware push it over. Without compensation a single module tumbles. A slower loop would fly alone, but it is too soft for the jets of the neighbours as a formation closes: at 12 rad/s a grid of nine docks, and with two of three seeds it then swings until its cages bend too far.

So the controller knows the lag and works against it, as controllers that model their motors do (Faessler et al. 2017; Smeur et al. 2016; Tal and Karaman 2021). It uses the nominal time constant and not that of the unit, and the same value for slowing down, although a real rotor then only has drag to slow it. This mismatch is part of the test.

```bash
python simulate.py --scenario scenarios/showcase/box3x3-no-lag-comp.yaml               # what happens without it
python simulate.py --scenario scenarios/hover/tetra.yaml --hover_controller stock      # the stock controller falls
```

## The controller must not see the structure bend

A docked structure vibrates. A stack of ten dodecahedra does so twelve times a second, because its cages bend. The attitude loop still answers that fast, but the rotors come late, and what should damp the vibration makes it grow. So the loop must not take bending for turning. That depends on whose attitude and rate it flies by, `assembly_rate`. The stack without air, with a circle to fly (MuJoCo, seed 0):

| `assembly_rate` | Attitude and rate | What the stack does | Trembling |
|---|---|---|---|
| `first` | of module 0, as with a single flight controller on board | sinks to the ground within two seconds | |
| `mean` | the average of all modules | flies on, but shakes harder and harder, up to a limit | 0.7 % |
| `whole` | of the structure as a whole | flies calmly, at most 4 cm off its circle | 0.03 % |

Trembling is how far a corner of a cage moves faster than 3 Hz, seen from one side: root mean square, as a share of the cage's width.

```bash
python simulate.py --scenario scenarios/showcase/tetradeca-no-aero.yaml --circle true --assembly_rate mean
```

**Why the average is not enough.** When a free structure bends, its modules turn one way and move the other, and its angular momentum stays as it is. As a whole it does not turn, but the average of its modules does. So `whole` lays the plan over the modules as well as it goes, by their places and their attitudes, weighted by mass and inertia, and takes the turning of that.

**Why the best fit is not enough either.** A module can be wrong about its place by centimetres for seconds, for example after its latch has turned it, and then the best fit tilts by degrees. About its attitude it is not. So turns slower than 1 Hz come from the average, and only faster ones from the best fit. Radio beacons are too noisy even for that, which is why `mean` stays the default there.

**The real Dodecacopter** flies by one flight controller, and its builders tuned the gains by hand for every structure (Garanger et al. 2026). In [their film](https://www.youtube.com/watch?v=vsBl--5h5zk&t=180s) the structures of ten and sixteen modules bend by less than 0.1 % of a module's width, which is the least that can be measured there. The film seems to shake six times a second, but that is the film itself: it was cut from 30 to 24 pictures a second, so every fifth is missing. With `first` the stack here would need gentler gains too.

## What each setting is for

| Setting | Value | Why |
|---|---|---|
| `motor_lag_comp` | 72 ms, × √k | Each rotor is commanded through (τ s + 1) / (τ s / gain + 1), which undoes a first-order rotor |
| `motor_lag_comp_gain` | 4 | The most that this may amplify. Without a limit it amplifies the noise of the gyro and the vibration of the joints, and a pyramid of 4 sinks by 20 to 30 cm after docking. 2, 4 and 8 all fly |
| `att_ki_ratio` | 0.1 | Integral of the attitude error, 0.1 ω³. It trims constant torques: a centre of mass that is off by 1 mm, a tilted rotor, uneven thrust. The firmware has such integrals too. Without lag compensation it makes the loop unstable |
| `att_i_max_deg` | 10° | How far that integral may move the attitude. 1 mm needs about 2.7° |
| `module_rolloff_hz` | 0, or 10 Hz for larger drones | The same filter for a single module, which rocks in a cage that bends ([why](../physics.md#cages-around-larger-drones)) |
| `assembly_rolloff_hz` | 20 Hz | Smooths the structure's commands after the compensation. Without it, the commands of a pyramid of 20 chatter from limit to limit at the frequency of the joints (75 Hz), and it sinks by 16 cm. 10 and 20 Hz work, 30 Hz does not |
| `assembly_rate` | `whole` | The controller flies the structure by how it turns as a whole, and does not see it bend ([above](#the-controller-must-not-see-the-structure-bend)) |
| `pos_froude` | true | The position loop gets slower with the size of the drone, like its motors. A module of k = 4.57 swings by about 40° without it (`scenarios/showcase/octagons-no-froude.yaml`) |
| `hover_controller` | `geometric` | `task: hover` flies the project's controller. The stock PID that came with gym-pybullet-drones (`stock`) has no integral of the roll and pitch torque and no lag compensation. With real motors its module falls |

## Structures that fail with every seed

[reproduce.md](../../reproduce.md#results) has the counts. Two families never pass under `realism: full`, on any engine:

- the stacks of dodecahedra `dodeca/tetradeca` and `dodeca/tetrahexadeca`,
- the tilings `octagons`, `kagome`, `dodecagons` and `rhombitri`, whose small modules stand beside modules of twelve times their weight or more.

`world/paper` and `world/zoo` fail because they include some of them.

**They never dock because of the jets.** One module closes in inside the jet of another. The small one is pushed down with its rotors at their limit, and falls. With `--aero_effects -jets` all of them dock. Closing in more slowly helps `dodeca/tetraquad`, whose file sets `close_t: 8.0`, but none of these.

**Without jets all of them fly their mission,** and the stacks pass it (MuJoCo, seeds 0 to 2, with a circle):

| Structure | Without jets |
|---|---|
| `dodeca/tetradeca`, `dodeca/tetrahexadeca` | pass, 4 to 5 cm off the circle. They also pass with a failure, and both on PyBullet |
| `tiling/dodecagons`, `tiling/octagons` | pass, except that they are 12 to 15 cm off the circle, and 10 are allowed |
| `tiling/kagome`, `tiling/rhombitri` | hover and land, but one module stands 1 to 5 cm off its slot, and 0.5 are allowed |

The outer hexagons of the last two weigh 1.3 kg each and hang on triangles of 37 g like on hinges. A central controller steers the whole and does not see one of them tilt. With `--controller decentralised` each module also holds its own place: they then stand 0.1 to 0.8 cm off, but leave the circle by 15 to 17 cm.

**What this says about real drones is open.** The jet model was measured further below a drone than the distance at which these modules dock, so its strength there is *unverified* ([aero.md](aero.md)). If the jets are as strong as modelled, the remedy is a docking order: fill the lower layer first, then lower the top module in. That changes the mission and not a gain.

## Two tilings that must close in fast

The jets push the modules of `tiling/elongated` and `tiling/snub` apart while they close in, so a slower approach is worse. Their files set `close_t: 2.0` instead of 4, and with that they pass every flight. In 4 s one flight in three of `snub` never docks, and in 6 or 8 s none does. So the jets decide, as in the structures above.
