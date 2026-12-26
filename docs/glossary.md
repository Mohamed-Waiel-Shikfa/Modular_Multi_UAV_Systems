# Glossary

| Term | Meaning |
|---|---|
| Module | One caged drone: a Crazyflie inside a frame of thin rods |
| Structure, assembly | Several modules docked together and flown as one vehicle |
| Layout | The plan of a structure: which module goes where. Each has a file in `scenarios/` |
| Scenario | A YAML file of settings that says what flies, and how |
| Engine, simulator | The program that moves the rigid bodies: MuJoCo, PyBullet or Isaac Sim |
| Seed | The number that picks the random noise, the wind and the differences between modules. The same seed gives the same flight |
| Slot | A module's place in the structure |
| Snap | The moment the docked modules are joined. It happens when every pair is within `snap_gap`, 3 cm |
| Weld | The joint between two docked modules. Rigid under `ideal`. Under `full` it is a latch between flexible cages that can break. With `structure: compliant` it is a stiff spring between rigid cages, called a *bushing* in the settings |
| Strut, centre plate | What holds a drone in its cage: thin beams from the plate the drone sits on to vertices of the cage |
| CoM | Centre of mass |
| Downwash, jet | The air a rotor pushes down, which loads whatever is below it |
| Ground effect | Extra thrust near the ground |
| Wrench | A force and a moment together, six numbers |
| Allocation | Splitting the wrench a structure needs into thrust per rotor |
| Froude scale, k | The size of a drone relative to a Crazyflie. Mass grows with k³ and time with √k, so a scaled drone flies the same manoeuvre more slowly |
| Mass ratio | The heaviest module's mass over the lightest's, in a structure with mixed sizes |
| Stock PID | The standard Crazyflie controller (proportional, integral, derivative), used as a baseline |
| Geometric controller | The controller the modules and structures fly. It works on the rotation error directly, after Lee et al. 2010 |
| IMU, EKF | Inertial measurement unit, and the extended Kalman filter that turns its readings into a position estimate |
| Motion capture (`mocap`), Lighthouse, UWB | Positioning systems: cameras around the room, sweeping lasers, ultra-wideband radio |
| CFD | Computational fluid dynamics: computing how the air flows. Here, the optional Navier–Stokes solver (`aero: navier_stokes`) |
| Gate | A run of every scenario on every engine |
| Scorecard | The comparison of each model with a published measurement |
| Test bench | Gate and scorecard together, compared with the last accepted version |
| Ablation | A study that switches one effect off at a time to see how much it matters |
| `ideal`, `full` | The two presets of physical models ([realism.md](realism.md)). The pages call them "Ideal" and "Real" |
| PASS, held | A flight that did what was asked of it: it docked, kept its place and shape, and landed. The terminal and the documents say PASS and FAIL, the pages "Held" and "Failed" |
| L0, L1, L2 | How far a part of the pipeline has been developed ([research.md](research.md)). This is separate from the physics preset: docking logic is L0 even when it flies on measured models |
