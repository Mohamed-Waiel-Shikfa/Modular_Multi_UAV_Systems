# The three physics engines

MuJoCo is the primary engine and the default of `sim`. PyBullet and Isaac Sim are the cross-checks ([experiments.md](../experiments.md#engines-and-seeds)).

All engines run the same scenarios through one interface (`modular_uav/sims/`). They integrate rigid bodies and handle contact and joints. Everything that pushes on a module is computed in shared code.

| | MuJoCo | PyBullet | Isaac Sim |
|---|---|---|---|
| Name in `sim` | `mujoco` | `pybullet` | `isaac` |
| Backend | `sims/mujoco_sim.py` | `sims/pybullet_sim.py` | `sims/isaac_sim.py`, and `isaac_server.py` in Isaac Sim's own process |
| Module model | one world in MuJoCo's own format (MJCF), built as text | one robot description (URDF) per module type, cached in the temp folder | one stage in the USD format, built in memory |
| Integrator | Runge–Kutta of 4th order, 64-bit | semi-implicit Euler, 64-bit | PhysX: semi-implicit Euler, 32-bit |
| Loads applied | `xfrc_applied` at the centre of mass | external force and torque on the base | force and torque at the centre of mass, for all modules at once |
| Rigid weld | `<weld>` declared per pair, switched on by `snap()` | fixed joint created by `snap()` | fixed joint declared per pair, switched on by `snap()` |
| Quaternion order | w, x, y, z | x, y, z, w | x, y, z, w |
| Angular velocity | body frame | world frame, converted in `read()` | world frame, converted in `read()` |
| Live window | yes | yes | no: watch the replay |

The interface always returns quaternions as x, y, z, w and body rates in the body frame.

## Every engine is optional

A run imports only the engine it chose. `sims.missing(engine)` says whether an engine can run on this computer and, if not, how to get it. Choosing a missing engine stops with that one line. The gate and the scorecard fly the engines that are present and report the others as "not run". Tests of a missing engine are skipped (`tests/conftest.py`), and `tests/test_engines.py` hides each engine in turn.

| Engine | How to get it |
|---|---|
| MuJoCo | Comes with the package: it is the default engine, about 75 MB installed, and has ready-made builds for every platform |
| PyBullet | `pip install pybullet`, or `pip install .[pybullet]`. `pip` may have to compile it, which takes minutes and a C++ compiler |
| Isaac Sim | A Python 3.11 environment of its own ([cluster.md](../cluster.md)). `UAV_ISAAC_PYTHON`, in the environment or in `local.env`, is the path of that Python |

## One set of constants

Every engine gets the same constants of the drone from `models/drone.py`, so what still differs between two runs comes from the integrators and from how each engine solves contacts and welds.

The largest distance between the same module on two engines, over whole flights with `realism: ideal`, in mm. The first number leaves out the 0.4 s around the snap, the second is the largest at any moment:

| Flight | MuJoCo, PyBullet | MuJoCo, Isaac Sim | PyBullet, Isaac Sim |
|---|---|---|---|
| `box/pair` | 2.4, 2.4 | 1.8, 1.8 | 1.0, 2.5 |
| `box/3x3` | 2.4, 2.5 | 1.8, 4.7 | 1.8, 7.2 |
| `box/3x3`, failure | 5.3, 5.3 | 6.4, 6.4 | 1.8, 7.2 |
| `tetra/4` | 3.2, 3.2 | 2.3, 14.3 | 1.2, 11.7 |
| `dodeca/quad`, circle | 2.9, 3.9 | 2.8, 20.6 | 0.9, 16.6 |
| `hover/tetra` | 3.3, 3.3 | 3.3, 3.3 | 0.0, 0.0 |

The tests fly `box/pair` and `box/3x3` and ask for 3 mm away from the snap and 8 mm at any moment. For the recorded flights of the others they ask for 7 and 25 mm.

The peak at the snap is a real difference between the engines. The modules are welded while they are still up to 3 cm from their slots. PhysX closes that gap completely in the next step (4 ms), MuJoCo and PyBullet pull it closed over some 40 ms. Afterwards the flights meet again. Under `realism: full` the welds are springs in shared code, and the engine's own welds are not used.

Under `realism: full`, `box/pair` and `box/3x3`, plain and with a failure, pass on all three engines with seeds 0, 1 and 2 (36 of 36 runs). The mean hover and final errors differ by at most 0.3 mm between the engines, and the largest tilt by 0.02°. The counts of all scenarios, on all three engines together, are in [reproduce.md](../reproduce.md#results).

The constants differ in places from those of gym-pybullet-drones, where most of them come from. These are the choices, and why:

| | Value | Why |
|---|---|---|
| Gravity | 9.81 m/s² | gym-pybullet-drones has 9.8 |
| Propeller radius | 23.1348 mm | The fitted ground effect and downwash were published with it. The drone's mesh gives 23.0 mm |
| Rotor position, x and y | arm / √2 = 32.5 mm | The arm is 46 mm: `ARM_LENGTH` in the firmware, 92 mm motor to motor in the data sheet, and the mesh. gym-pybullet-drones has 39.7 mm |
| Rotor order and spin | Firmware M1 to M4 | `power_distribution_quadrotor.c` in the Crazyflie firmware |
| Height of the collision cylinder | 29 mm | Crazyflie 2.1 data sheet |
| Fitted ground effect | Per rotor, along body z, with its torque | Ground effect adds to each rotor's thrust |
| Fitted downwash | Along body z | In the analytic model, 66 to 81 % of what a stacked module loses is rotor thrust |
| Fitted drag coefficients | Per body axis | They are measured across and along the rotor disk |
| Drag of the engine itself | Off | See below |

## Hidden drag

No engine is drag-free unless told so. A module at hover thrust that starts at 1 m/s sideways has, after 3 s:

| Setup | Speed (m/s) |
|---|---|
| PyBullet, default damping | 0.797 |
| PyBullet, damping off | 1.000 |
| MuJoCo, default fluid model | 0.849 |
| MuJoCo, density and viscosity 0 | 1.000 |

PyBullet damps every body by default, which is not physical. MuJoCo applies a drag based on each body's inertia box when air density is set. PhysX damps rotation (0.05 per second) by default. All of it is always off here: drag comes from the chosen `aero` model and nowhere else.

## Isaac Sim

Isaac Sim 5.1 needs Python 3.11 and numpy 1, while this package needs Python 3.12 and numpy 2. So it runs in a process of its own. `isaac_sim.py` starts `isaac_server.py` under Isaac Sim's Python, sends it the world once, and then exchanges one short message per physics step through a pipe: the force and torque on every module, and the state that follows.

**Versions that work:** Isaac Sim 5.1.0.0 (Kit 107.3, PhysX 107.3.26), Python 3.11 and numpy 1.26, on an NVIDIA H200.

**Launch settings.** The server does not start the whole application. It starts Kit, the framework below Isaac Sim, from `omni.app.empty.kit`, with only `omni.physx` and `omni.physx.tensors` enabled. There is no window, no renderer and no download of extensions. An H200 has no ray-tracing cores and cannot draw, so this is the way to use it. Kit still looks for a graphics device and logs errors that it found none; they are harmless. There are no simulated cameras or lidar.

**On the processor, not on the graphics card.** PhysX can step on the processor or on the graphics card. That mode is made for thousands of robots at once. For one flight the processor is faster, so the server always uses it. Measured inside whole flights, message included, on the same machine:

| Flight, ideal | Time per step, processor | Time per step, graphics card | Whole run, processor | Whole run, graphics card |
|---|---|---|---|---|
| `box/pair` | 0.34 ms | 2.1 ms | 7 s | 13 s |
| `box/3x3` | 0.53 ms | 2.2 ms | 9 s | 15 s |

About 4 s of each run is Isaac Sim starting. With the graphics card hidden from Isaac Sim the flights take the same time, so it may not need one at all; only this one machine was tested.

**PhysX settings that differ from its defaults,** all in `isaac_server.py`:

| Setting | Value | Default | Why |
|---|---|---|---|
| `angularDamping` | 0 | 0.05 /s | Hidden drag, see above |
| `sleepThreshold`, `stabilizationThreshold` | 0 | 5e-5, 1e-5 | PhysX would freeze or slow down a module that barely moves |
| `contactOffset` | 10 mm | computed from the shape | The cage rods are 2 mm thick. A module dropped on another fell 2 mm per step, so the rods overlapped before PhysX saw a contact, and it threw them apart |
| Position iterations | 16 | 16 | Stated because it sets how rigid the welds are. With 4 or 64 the flights move by less than 0.3 mm |

## Many welds in MuJoCo

MuJoCo needs every possible weld declared before the run. The simulator declares only the pairs the layout needs. If a planner should choose pairs in flight, this matters (36 free boxes, 240 Hz):

| Welds declared | Compile | Step, none active |
|---|---|---|
| 36 | 1 ms | 11 µs |
| 3,600 | 4 ms | 14 µs |
| 36,000 | 30 ms | 47 µs |
| 360,000 | 270 ms | 325 µs |

Above about 36,000 welds the model needs `<size memory="256M"/>`. The alternative is `MjSpec.recompile`, which costs about 1.5 ms per added weld and keeps positions and velocities.

## When a flight blows up

A force can grow without bound, for example in the `upstream` downwash below. Each engine handles that in its own way, and none of them stops:

| Engine | A force that is not a number | A huge force |
|---|---|---|
| MuJoCo | Puts the whole world back to its first state and goes on | The same, once a position, velocity or acceleration passes 10¹⁰ |
| PyBullet | Loses the pose: every number becomes 0 | Caps the speed at 100 m/s |
| Isaac Sim (PhysX) | Ignores it: the module coasts for that step | Moves the module as far as it says. Above 3.4 × 10³⁸ N, the largest 32-bit number, it ignores the force |

So the step loop in `sims/base.py` checks the forces before every physics step and the state after it, MuJoCo's reset is switched off (`mjDSBL_AUTORESET`), and forces too large for 32 bits are refused before PhysX sees them. In all of them the flight ends in that step as `crashed: a position or force is not a number`. A huge force that PyBullet or PhysX can still compute with throws the module out of the lab, which ends the flight a moment later.

## The `upstream` downwash is singular

The published fit grows without limit as two modules come to the same height, so flat structures blow apart. In MuJoCo `showcase/box3x3-upstream-downwash` ends 0.05 s after the start, still on the ground. `aero: upstream` keeps that behaviour for comparison, and its trajectories are not repeatable, because rounding error decides them. `aero: regularised` bounds the force: [dock.md](dock.md#the-regularised-downwash).

## Where the parameters come from

The Crazyflie parameters, the fitted air model and the stock PID come from [gym-pybullet-drones](https://github.com/learnsyslab/gym-pybullet-drones) (MIT licence). Up to version 1.1.1 this project ran on that simulator and on [MuJoCo-drones-gym](https://github.com/tau-intelligence/MuJoCo-drones-gym); the tag `v1.1.1` has notes on both.
