# Docking (`task: dock`)

Video: [Docking](https://youtu.be/VaKRnoK9-A8) (2:17)

Caged modules take off, dock into a structure in the air, and fly it as one vehicle. The structure then hovers, may survive the failure of some modules and fly a circle or a path, and lands. This covers stages 6 (assemble) and 7 (fly) of the [pipeline](../research.md#the-pipeline).

Docking is idealised (level L0): once every module is close enough to its slot, all joints close at the same moment, as if by magic glue. Air, motors, sensors and joints follow the [model choices](architecture.md#model-choices).

Which scenarios exist, and the settings `failure`, `circle` and `waypoints`, are in [scenarios.md](../scenarios.md). `python simulate.py --help mission`, `--help assembly`, `--help controller` and `--help checks` explain every setting that is named here. The code is in `modular_uav/dock/`.

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --failure true --fail_modules 0,3,6
python simulate.py --scenario scenarios/tetra/recursive.yaml --size 5
python simulate.py --scenario scenarios/tetra/10.yaml --circle true --radius 1.5 --laps 3 --gui
python simulate.py --cage box --layout rows --rows 3,4,5,4,3              # any row pattern, without a file
```

In PyBullet's window, Ctrl and the left mouse button turn the camera, Ctrl and the middle button move it, and the wheel zooms.

## Layouts and module numbers

A layout is a **shape** (`layout`, grown by `size`) on the **lattice** of the cage. Four lattices cover every cage:

| Lattice | Cages | Neighbours | Pitch |
|---|---|---|---|
| box | box | In a row: full face. Across rows: full face if the two rows line up, half a face if one is shifted by half a cage | 120 mm |
| triangular | hex, dodeca (flat), triangle (`triangle_connect: edge`) | 6 around each module; each row sits half a slot off the next | hex 121 mm, dodeca 137 mm, triangle 230 mm |
| face | triangle (`triangle_connect: face`) | 3 around each module, sharing faces; modules point to +y and −y in turn | 133 mm |
| fcc (face-centred cubic, 3-D) | tetra, dodeca (`pyramid`) | 12 around each module; horizontal layers are triangular | tetra 310 mm, dodeca 137 mm |

Flat shapes are rows of modules, the top (+y) row first, each row centred. A row that would not fit its lattice moves half a slot to +x. The rows for size n:

| Shape | box, triangular | face-docked triangles |
|---|---|---|
| `rows` | the setting `rows` | the setting `rows` (triangles per row) |
| `square` | n × n | n rows of 2n |
| `triangle` | 1, 2, …, n | 1, 3, …, 2n − 1 |
| `rhombus` | 1, 2, …, n, …, 2, 1 | 1, 3, …, 2n − 1, 2n − 1, …, 1 |
| `hexagon` | n, …, 2n − 1, …, n | 2n + 1, …, 4n − 1, 4n − 1, …, 2n + 1 |

The 3-D shape `pyramid` is a tetrahedral stack of n layers with n(n+1)(n+2)/6 modules.

Two settings then work on any shape:

- **`fill`** picks which modules are kept: `solid` (all), `hollow` (the outline of a flat shape, the surface of a 3-D one) or `frame` (the outline, or the edges of a 3-D shape). `hexagon` 2 with `frame` is a ring of 6. In a tiling, both mean the outline: tiles that are docked on every face are left out, centre first, unless that would split the rest.
- **`fractal`** repeats the filled shape that many levels deep: each level puts a copy of the one before at every module of the base shape, scaled up by the smallest whole number at which no copies overlap. After L levels `triangle` 2 is a Sierpinski triangle (3^L modules), `pyramid` 2 a Sierpinski tetrahedron (4^L), and `square` 3 with `frame` a Sierpinski carpet (8^L).

The six configurations of the Dodecacopter (Garanger et al. 2026, Fig. 13) are shapes of this kind:

| File in `scenarios/dodeca/` | In the paper | Shape |
|---|---|---|
| `quad` | (a) quadrotor | `rhombus` 2 |
| `hexa` | (b) hexarotor | `hexagon` 2, `frame` |
| `hexa6dof` | (c) hexarotor that can push in every direction | the same with `tilt: alternate` |
| `tetraquad` | (d) tetrahedron of 3 + 1 | `pyramid` 2 |
| `tetradeca` | (e) tetrahedron of 6 + 3 + 1 | `pyramid` 3 |
| `tetrahexadeca` | (f) four of (d), 16 modules | `pyramid` 2, `fractal` 2 |

Every layout is checked: no two modules overlap, and every module can be reached through docked neighbours. One that fails stops with an error.

Modules are numbered layer by layer from the bottom, then row by row from the +y row, left to right (−x to +x). Every run prints the map, and lists the modules that are turned or tilted.

```
box/rows (3 2 2 3)     triangle/face6        dodeca/hexa          dodeca/tetradeca
   0     1     2       0  1  2   (1, 3, 5      0     1           layer 0       layer 1     layer 2
      3     4          3  4  5    turned)   2           3         0  1  2         6  7         9
      5     6                                  4     5              3  4           8
   7     8     9                                                     5
```

### The cages

- **Box:** 120 × 120 × 50 mm.
- **Tetra:** a regular tetrahedron with edges of 310 mm, apex up, one base vertex on +x. Neighbours share one vertex. It takes the 3-D shape only.
- **Triangle:** a prism 50 mm high over an equilateral triangle with edges of 230 mm, one vertex on +y. With `triangle_connect: edge` all modules point to +y and neighbours share a vertical edge. With `face` every second module is turned by 180° about z, and neighbours share a full face.
- **Hex:** a prism 50 mm high over a hexagon with edges of 70 mm. Neighbours share a full face.
- **Dodeca:** a dodecahedron with edges of 60 mm. The rotor axis runs through two opposite vertices, which belong to the cube inscribed in the dodecahedron. A neighbour sits at g + h for an edge {g, h} of that cube (the paper's restricted connection set, Fact II.4), so two modules share the vertices g and h. A dodecahedron rests on a vertex, so a single one or a pair tips over on landing; the scenarios use three or more that do not stand in a line.
- **Tiling:** an edge-to-edge tiling of regular polygons (`dock/tilings.py`), named by the polygons met around every vertex, such as `3.4.6.4`. Ten are built in: three with one polygon and seven that mix them. `layout: rings` takes the largest polygon nearest the origin and `size` rings of docked neighbours. Every tile is a prism with edges of `tile_edge` (230 mm), docked face to face with every tile it shares an edge with.

### Tilted rotors

With `tilt: alternate` (dodecahedra only) the modules of a ring tilt their rotors by 41.8°, in turn one way and the other around the ring. Each of the 60 rotations that map a dodecahedron onto itself keeps its cage in place, so a turned module still docks (Fact II.3 of the paper). Three of them tilt the rotor axis by 41.8° onto a neighbouring vertex; a module takes the one closest to the tangent of the ring, 37.8° off it. At equal thrust the side forces and yaw torques cancel, and the rotor axes span all six degrees of freedom (checked in `tests/test_models.py`).

A tilted Crazyflie cannot hover on its own. So the modules approach upright and are turned in place at the snap. Each tilted rotor spends cos 41.8° = 75 % of its thrust on lift. The controller flies this structure like any other: it still leans to move sideways, and does not use the sixth degree of freedom. Rotations by 70.5° also map the cage onto itself, but there a module cannot lift its own weight, so they are not offered.

### Mixed sizes

Video: [Mixed sizes](https://youtu.be/_bZN3j97oxk) (1:52)

A layout may mix module types (`models/module.py`): each is a cage plus the chosen drone, scaled by Froude similarity with scale k. Lengths grow with k, mass with k³, inertia with k⁵, thrust per squared rotor speed with k⁴, torque with k⁵ and drag with k³. The bare drone's thrust over its weight stays the same (2.25 for the Crazyflie), and every gram of cage takes from it. `drone_scale: fit` gives each type the largest k that clears its cage by `cage_clearance`; the prisms of a tiling grow to `prism_height` × k, so that a big drone fits. In `3.4.6.4` that makes triangles of k = 1.03 (37 g), squares of 1.97 (225 g) and hexagons of 3.54 (1.3 kg).

## Phases

World frame, z up; m, s, rad. The clocks are in [architecture.md](architecture.md#a-run-step-by-step).

| Phase | What happens | Controller |
|---|---|---|
| Approach | Each module climbs from the ground to its staging point in `rise_t`. Then the layout contracts to the slots in `close_t`. With a larger drone both take longer, by the square root of its length. Staging points are the layout scaled up until neighbouring cages are `stage_gap` clear of each other (at least `stage_spacing` between centres), and high enough that the lowest cage is 0.3 m up. A flat layout starts right below its staging points. A stacked one starts on a square grid on the ground, `start_spacing` apart, each module on the cell nearest its staging point (`scipy.optimize.linear_sum_assignment`) | One per module |
| Snap | Once every docked pair is within `snap_gap` (3 cm) of its slot offset, all pairs are joined in one step | |
| Hover | Stay at (0, 0, `meet_z`) until place and shape have held. A structure so tall that its lowest cage would hang less than `stage_clearance` above the ground docks and hovers higher, unless you set `meet_z` | The structure's |
| Climb (failure) | Climb or descend at `climb_rate` to `fail_z`, until the structure is there (3 cm) and still (5 cm/s) | The structure's |
| Failure | For `outage_t`, each failing module gives `outage` times the thrust that the controller asks of it. No module is told | The structure's |
| Recover | Full thrust returns. Hover at the x and y where the recovery starts, no lower than `meet_z`, until stable: 5 cm, 5 cm/s, 3° and 0.1 rad/s. The heading is free while the structure is tilted by more than `recover_tilt_deg`, and held from then on, because the twists of the rotors never cancel exactly and would keep turning it | The structure's |
| Final hover | Hover there until the place has held | The structure's |
| Circle | `laps` of a horizontal circle that starts and ends at the hover point, at rest. The speed follows 1 − cos, so its peak is twice the average. Velocity and acceleration are fed forward | The structure's |
| Path | Fly through the points of `waypoints`, on the way that is planned before the start ([below](#the-path)) | The structure's |
| Land | Descend at `land_speed` (1 m/s), and at `land_speed_low` (0.3 m/s) below 1 m, until the lowest cages touch. The motors stop on touchdown | The structure's |
| Home | Only after giving up: back to the start, and down ([below](#the-way-home-phase-home)) | The structure's, or each module's own |

Several scenarios flown in turn add two phases: `READY` on the ground until its turn has come, and `WAIT` in the air until all are there.

### The path

`plan` in `dock/path.py` works out the whole way before the start. The result is a table with place, velocity, acceleration and heading at every control step, and the phase `PATH` only looks its target up in it. The single flight and the batch use the same table, so another kind of way needs another table and nothing else.

- **The way.** With `path_pause: 0` it is a cubic spline through the points, so velocity and acceleration do not jump. Between points that lie far apart it swings out: around a square with sides of 1 m by 20 cm. With a pause, each piece is a straight line from rest to rest.
- **The pace.** The speed rises and falls over 1.5 s, or half the time of a shorter way, and `path_speed` is the average over all of it. A piece of the way gets more time as long as it asks for more than half of `max_tilt_deg` or for more than 2 m/s. Its neighbours keep theirs.
- **The heading.** With `path_heading: along` it is the direction of the way. Where that jumps, at a stop or at the start, the turn begins half its time earlier and ends as much later. Only the reaction torque of the rotors turns a structure, and its inertia grows with the square of its width. So the plan takes 15 % of the torque that the rotors have in hover, and 90°/s at most: a quarter turn takes 2.4 s for `box/3x3` and 6.4 s for a square of 64. Along a spline the heading lags the way in sharp corners.
- **After a failure** the structure hovers somewhere else, with another heading. It then flies to the beginning of the path first, at `land_speed` at most.
- **Close to the ground.** The lowest cages have to stay `check_path_cm` above the ground all along the way. If not, the run ends with an error before it starts.

`log["path"]["err_cm"]` is the largest distance between the centre of mass and its target, as on the circle. Here it is for a square with sides of 1 m and a climb of 0.5 m (`--waypoints 1,0,1 1,1,1.5 0,1,1.5 0,0,1`), with real physics on MuJoCo and PyBullet (version 2.0.0). Both engines agree to 0.1 cm, because cages that bend are moved by the simulator's own kernels:

| Structure | Seeds | Flies through, worst | Stops 1 s at each point, worst |
|---|---|---|---|
| `box/3x3` | 0, 1, 2 | 5.8 cm | 4.4 cm |
| `tetra/4` | 0, 1, 2 | 2.4 cm | 4.3 cm |
| `hex/7` | 0, 1, 3 | 3.9 cm | 3.8 cm |

With seed 2, `hex/7` does not dock, with a path or without. With `path_heading: along` (seed 0, MuJoCo), box squares of 9 and 36, `tetra/10` and `hex/7` stay within 6 cm. The ring `dodeca/hexa6dof`, whose rotors have the least thrust to spare, stays within 6.4 cm, flying through or with stops.

### When a phase is over

No phase lasts a time that somebody chose. `Judge` in `dock/mission.py` decides from how far the phase is from done: the worst gap between neighbours over `snap_gap`, the place and the shape in the hover over their checks, the height above the floor, and so on. 1 is just good enough. The judge smooths this over a sixteenth of the settling time, so a cage that rings or a noisy sensor is not a change, and it is as patient as one settling time.

- **It has held:** it was good enough for one settling time without a break. The mission goes on.
- **It gets no better:** it is not good enough, and as bad as the worst of the last settling time, within 5 %. More time would not help. A docking, a recovery or a landing is then given up; a hover ends, and its check fails.
- **Neither:** it still gets better, however slowly, and the phase goes on.

The settling time is the time in which the position loop of this very structure works off a push, until a tenth is left. It follows from the gains (`settling_time` in `control/geometric.py`), so it needs no setting: 2.6 s for a structure of Crazyflies, 1.7 s for a module on its own, twice as long for modules of four times the size, and longer for a slower controller. The way in, the circle and the failure itself keep the pace that the mission asks for (`rise_t`, `close_t`, `lap_t`, `path_speed`, `outage_t`).

**How well it judges.** 480 flights of 30 structures and showcases, 16 seeds each, flew with phases of 14 s, and the judge was asked afterwards. It is compared with fixed times, set by hand:

| | Fixed times | Judge |
|---|---|---|
| Docking: given up although it docks later, of 340 | 0 | 0 |
| Docking: time until a hopeless one is given up | 8 s | 3.4 s |
| Hover: verdict differs from the last 4 s of 14, of 323 | 1 | 0 |
| Hover: time | 3 s, and 5 or 6 s for some structures | 3.8 s |

Half a settling time would be too short: a stack whose vibration grows (`showcase/tetradeca-no-aero` with `--assembly_rate mean`) looks calm for seconds.

The replay says why each phase ended, and so do `missions[i].log.hover.held` and `final.held` in `summary.json`.

### When a flight is given up

A flight that has clearly failed is given up, in any phase, with one line: `GAVE UP: <reason>`. Then it flies home (next section).

| Reason | When | Why this limit |
|---|---|---|
| `stuck: did not dock, and no better for 1.7 s`, and the same for the failure height, the recovery and the landing | The judge says so (above). While the target still moves, it waits | Above |
| `crashed: upside down`, `crashed: tipped over` | Docked, for one settling time tilted by more than 60°, or by more than 30° without moving. Past 120° it is upside down | At 60° a structure needs twice its weight in thrust to hold its height, which it does not have. Flights that recovered from such a tilt were past it for 0.9 s at most. Below 60° it could be in a tight turn, but not standing still |
| `crashed: lying on the floor` | Docked, within 5 cm of its resting height for one settling time while its target is higher | A pair that fell to the floor and took off again was down for 0.6 s after the failure began |
| `crashed: module 4 left the lab` | Any time, more than 50 m from both its start and its target | The largest error in a flight that came back up was 12 m, after a failure at 15 m |
| `model limit: a cage bent by ...` | Any time, a cage bends further than its model is valid for (`elastic_strain_limit`) | [physics.md](physics.md#cage-mechanics) |

Two things end the run at once, in any phase and in the physics step where they happen, because no motion can follow them: `crashed: a position or force is not a number`, and a flow solver that exceeds its budget. The replay ends with the last good state. What each engine does with such a number is in [engines.md](engines.md#when-a-flight-blows-up).

The limits on docked flight do not count during the failure itself: it may throw the structure on the floor, and what matters is whether it gets up afterwards. Everything is judged on the true state and only read, so a flight that is not given up is identical, bit for bit.

### The way home (phase `HOME`)

- **Not docked:** every module flies back the way it came, on its own controller, and lands where it started. The way in keeps the modules clear of each other, so the way out does too.
- **Docked:** the structure flies back over its start as one, at 1 m/s at most, and lands. If the latches broke, its parts still follow the one controller, and usually crash.

A module that is thrown away, or lies down for one settling time, stops its motors. The run ends 1 s after the last module has landed. If something did not get home, it goes on for at least 3 s, so that you can see it, and ends with `STOPPED: <reason>`. "Home" means landed within 0.3 m of the start and not tipped over. A dodecahedron on its own may rest on a face, at 37°, because it cannot stand on the vertex below its rotors.

A cage that reached its limit is held there: its bending is scaled back to the limit and its bending speed is set to zero, in every step in which it would go further. That keeps a crash stable, but it is not how a cage bends or breaks. The run says from when on its motion is not a prediction.

| Where | What it holds |
|---|---|
| Replay, phases | `HOME` |
| Replay, events | `NO SNAP` (docking given up) or `GAVE UP` (anything else); `STOPPED` at the end, only if not everything got home |
| `summary.json`, `missions[i].log.stopped` | `t`, `phase` and `reason` of giving up |
| `summary.json`, `missions[i].log.home` | `t` of the end, how many modules `landed` `of` how many, and the `reason` if some did not |
| `summary.json`, `checks` | `flew to the end without being stopped` is false |

A flight that is not given up has none of these. In a world, the other missions fly on. In `task: ros2` only the outside program knows the way home, so the flight ends when it is given up. There a bent cage alone does not end it, and is marked `MODEL LIMIT`.

## Joints

There is one joint per docked neighbour pair, where the connectors would be. What a joint is follows from `structure`:

| `structure` | Joint | Breaks? |
|---|---|---|
| `rigid` | A weld of the engine: a fixed constraint in PyBullet and Isaac Sim, a `<weld>` with `solref` 0.01 s in MuJoCo. It closes the last centimetres by itself | Never |
| `compliant` | A stiff spring between rigid cages, computed by the simulator ([actuators.md](realism/actuators.md#5-compliant-breakable-welds-structure-compliant)) | Above a set force or moment |
| `elastic` | A latch between cages that bend. It takes over the offset and the speed that the modules have at the snap, and draws them together over `elastic_capture_t` ([physics.md](physics.md#cage-mechanics)) | Above the same force or moment |

Joining every module to one of them instead does not work: in a pyramid of 10 the far modules then sag by 0.6 cm on their long lever arms.

**Contacts.** With `module_collisions: undocked`, the default, every pair of modules can collide except those whose cages touch in the docked structure (any two rods closer than both radii plus 2 mm). Contact between those would work against their joint. `all` lets every pair collide and `off` none. Modules of different scenarios in one world always collide, except with `off`. Under `ideal`, contacts are checked once per step of 1/240 s, and the rods are 2 mm thick, so a fast enough crossing can go through unnoticed.

## Controllers

`control/geometric.py` works out the gains, and `batch/control.py` holds the control law. It is a geometric controller (Lee et al. 2010) for one module, or for the whole structure around its centre of mass.

- **Position loop:** a PID controller (proportional, integral, derivative) with a natural frequency of `pos_wn` = 2.5 rad/s and damping of 0.9. Its integral, KI = `ki_ratio` ωₙ³ = 4 s⁻³, removes the steady sag under a downwash, and is limited to one g. The commanded tilt is at most 35°.
- **On the way in** each module has a stiffer loop of its own, `module_wn` = 4 rad/s. A module that docks below another feels more downwash the closer it gets, about 0.7 times its weight per metre in `tetra/recursive`. A loop at 2.5 rad/s gives way to that by more than the last centimetres, and the module never snaps. At the snap the integral of the structure starts at the mean of the modules' integrals, so it keeps what they have learnt.
- **Attitude loop:** 20 rad/s for roll and pitch and 8 rad/s for yaw, damping 0.8, scaled by the inertia of the whole structure. The error is the rotation vector, which stays large near 180°.
- **Sharing the thrust:** with equal upright rotors around the centre of mass, roll and pitch torque is served first, then the lift, then yaw with what is left. A demand beyond reach runs the rotors on one side at full thrust and switches the others off. Mixed sizes and tilted rotors take the least-norm solution, weighted by what each rotor can give (`allocation: capacity`), so every rotor works at the same share of its limit.

Mass, centre of mass and inertia are given to the controller, not estimated. What `realism: full` adds to it is in [control.md](realism/control.md). Control without a central controller (`controller: decentralised` and `distributed`) is in [performance.md](performance.md#the-three-controllers). `task: hover` can also fly the Crazyflie's stock PID (`hover_controller: stock`).

## Several scenarios in one simulation (`include`)

A scenario file with `include: [a.yaml, b.yaml, ...]` flies each of them in one simulation (`dock/world.py`). Each keeps its own layout, cages, phases, controllers and checks; they share the space and the clock. They stand on a grid, `include_gap` (0.5 m) clear of each other, so that they neither touch nor feel each other's downwash. Settings given in the world file or on the command line override those of every included scenario: `circle: true` makes them all fly the circle. The run exits with 0 only if every scenario passes. With `include_order: in_turn` they take off one after the other and land together.

## The regularised downwash

`aero: upstream` is the downwash model of S. Zhou, as published with gym-pybullet-drones. For module i below module j:

    force = −α · exp(−½ (Δxy / β)²),   α = C₁ (R / 4Δz)²,   β = C₂ Δz + C₃,   for Δz > 0

with C₁ = 2267.18, C₂ = 0.16, C₃ = −0.11 m and the propeller radius R = 23.1 mm for the Crazyflie. It was fitted to drones flying far above each other, and has four faults near by:

- **It has no limit.** The force is 0.076 N / Δz² (Δz in m). Modules that fly side by side are at the same height but for rounding errors. In `box/3x3` differences of a few nanometres gave 10¹² times the weight, and the modules were thrown away.
- **The jet narrows on its way down.** β is negative above 0.69 m and zero there, and a real wake spreads.
- **It does not depend on the upper module's thrust.** A module with its motors off still pushes down.
- **The upper module feels nothing.**

`aero: regularised`, the air of `realism: ideal`, bounds it (`downwash` in `batch/stiff.py`):

    force = −min(α, T_j) · exp(−½ (Δxy / β)²) · min(Δz / dw_dz_ramp, 1),   β = max(C₂ Δz + C₃, dw_min_width)

- **No jet pushes harder than its rotors** (`dw_thrust_cap`). The whole momentum of the jet equals the thrust T_j of the upper module. The limit is on the peak α and not on the product, or modules three jet widths beside each other would still feel half their weight at 6 cm, and drag each other down.
- **The force fades out beside the rotors** over `dw_dz_ramp` = 5 cm. A module that close to the rotor plane is beside the wake and not in it.
- **A jet is at least as wide as the rotors that make it** (`dw_min_width`, 40 mm for a Crazyflie). With the published width of 11 cm at the rotor plane, the centre of a 3 × 3 grid would feel its eight neighbours at more than its full thrust, and sink.
- **Mixed sizes.** The ramp is a length and grows with the upper drone. A lower module that is smaller catches only a part of the jet, F × min(1, (k_lower / k_upper)²), the ratio of their rotor areas. Both are 1 between equal modules.

The ramp, the limit and the least width are choices and not fits. Welded modules still blow on each other, which is a real loss of lift in a stacked structure. In a stack of dodecahedra the upper module is only 11 cm above the lower ones and 8 cm beside them, so the structure flies in its own downwash.

One limit remains. In the tiling `3.12.12` with `drone_scale: fit`, triangles of 37 g stand beside 12-gons of 11 kg. The share of the jet that they catch is several times their weight, and they are blown away. Without air the tiling docks.

## Isolines of the fitted air (`plume`)

`--plume dw`, `gnd`, `drag` or `all` draw lines of equal force in the simulator's own window, for the fitted air models (`aero: upstream` or `regularised`) and with `--gui`. The other choices of `plume` are in [viewer.md](viewer.md#live-overlay-plume).

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --realism ideal --gui --plume all
```

One line stands for each level in `plume_levels`, as a multiple of the module's weight W: 0.02 W in dark purple, 0.1 W in teal and 0.5 W in bright yellow.

- **`dw`, downwash:** below each module, the surface where another module of the same kind would feel that force at hover thrust, as a vertical oval and a ring at its widest point. Each oval is one module's wake; the simulator adds overlapping wakes, the drawing does not.
- **`gnd`, ground effect:** an outline around the modules at the height where the ground effect reaches the level: 0.02 W at 13.8 cm and 0.1 W at 6.2 cm. 0.5 W never occurs.
- **`drag`:** an arrow from each module along its drag force, 5 cm for every factor of 10 above 0.02 W.

The code is `viz/plume.py`. It redraws `plume_rate` times per simulated second, and takes the forces from the simulator's own formulas. Rotor heights are taken as the height of the centre of mass, and the forces along the world axes.

## Plots

- **`live_plot: true`** opens a window that follows the run as it flies: height, horizontal error and tilt of each structure, with the target dashed.
- **Several engines** (`sim: [mujoco, pybullet]`) fly the run one after the other. `diff_<scenario>.png` then shows how far each is from the first over time: centre of mass, attitude, and the worst module.

A failure that shakes a structure hard is where the engines part. `tiling/kagome` with `--failure true` and ideal physics recovers on MuJoCo and PyBullet alike, but the two structures are up to 91 cm apart on the way. So trust the outcome of a large upset only when all engines and seeds agree on it.

## Limits

- No module knows about a failure. Detecting one is not modelled.
- All modules snap at once when the last pair closes. There is no docking order yet (π in the [formulation](../research.md#formulation)).
- The limits of the self-checks (`check_*`) were chosen on these flights. They are not requirements of a payload.
