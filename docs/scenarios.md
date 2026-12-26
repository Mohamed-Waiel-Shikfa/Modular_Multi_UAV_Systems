# Scenarios

A scenario is a YAML file of settings. You run one with `--scenario FILE`. Every scenario file starts with a comment that says what it runs and how.

## The families

Docking scenarios follow one pattern: one file per layout, `scenarios/<cage>/<layout>.yaml`, for example `scenarios/box/3x3.yaml`. The first line of each file says what makes that layout different from the others.

| Cage | Layouts |
|---|---|
| `box` | `pair`, `3x3`, `diamond`, `rows`, `brushless` (a pair of another drone), `path` (a square of four on [a path](#fly-a-path)) |
| `tetra` | `4`, `10`, `recursive` |
| `triangle` | `edge3`, `edge6`, `face4`, `face6` |
| `hex` | `pair`, `7` |
| `dodeca` | `quad`, `hexa`, `hexa6dof`, `tetraquad`, `tetradeca`, `tetrahexadeca` (the six Dodecacopter configurations of Garanger et al. 2026) |
| `tiling` | `rhombitri`, `kagome`, `snub`, `elongated`, `octagons`, `dodecagons` (mixed polygon cages, drones sized to fit each tile) |

Every layout file flies the plain mission (dock, hover, land). Two switches add a segment, and the file already holds sensible values for them:

- `--failure true`: after the hover, some modules drop to half thrust for 0.5 s; the structure recovers and lands. `fail_modules` in the file says which.
- `--circle true`: after the hover, the structure flies two laps of a circle with a radius of 1 m, then lands. `radius`, `laps` and `lap_t` set the circle.

The two switches are independent, so `--circle true --failure true` does both. A third one, `waypoints`, adds [a path of your own](#fly-a-path).

Other folders:

| Folder | What it holds |
|---|---|
| `hover/` | One module hovering on its own: `box.yaml`, `tetra.yaml`, and `none.yaml` (a bare drone) |
| `world/` | Several scenarios in one simulation: `paper.yaml` (the six Dodecacopter configurations, 46 modules), `zoo.yaml` (one assembly of every cage, 51 modules) |
| `realism/` | Realism checks: gate, scorecard, ablation and the single-effect experiments ([experiments.md](experiments.md)) |
| `physics/` | Simulated airflow (experimental, slow), and one module in a flexible cage |
| `experiments/` | What an [experiment](#experiments) changes, for any drone and any structure |
| `showcase/` | Failure cases, one cause each, with a few passing controls (no positioning, controller choices, flexible cages, no air, the published downwash). Some of them are told in the story. The gate leaves them out. Fly one with `python simulate.py --scenario scenarios/showcase/<name>.yaml` |

## Which one to pick

- To check that things work: `box/pair.yaml` (2 modules, a few seconds).
- To see a real assembly: `box/3x3.yaml` or `tetra/4.yaml`.
- To see failure recovery: any layout file with `--failure true`.
- To see everything at once: `world/zoo.yaml --gui`. With 51 modules it is slow.

## Change a setting

Video: [Settings](https://youtu.be/4iN0BYLAhqs) (1:27)

Every setting is a field. A field has the same name in a YAML file and as a flag: `size: 4` in a file is `--size 4` on the command line. A flag beats the file, and the file beats the default. An [experiment](#experiments) stands between the file and the flags. `drone` names a second file, with the numbers of the drone itself; it stands between the default and the scenario ([drones.md](drones.md)).

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --size 4         # 4 × 4 instead of 3 × 3
python simulate.py --scenario scenarios/box/3x3.yaml --sim pybullet   # PyBullet instead of MuJoCo
python simulate.py --scenario scenarios/box/3x3.yaml --circle         # add the circle after the hover
python simulate.py --scenario scenarios/tetra/10.yaml --circle true --radius 1.5  # m, circle radius
python simulate.py --scenario scenarios/box/3x3.yaml --sim isaac --cluster true   # Isaac Sim, on a cluster
python simulate.py --scenario scenarios/box/3x3.yaml --sim mujoco pybullet   # fly in both, and compare
```

Lists take commas: `--rows 2,1,2`.

## Fly a path

After the hover, a docked structure can fly to points that you choose. Each point is x, y and height in metres. x and y count from the place where the structure docked, and it lands below the last point.

```bash
python simulate.py --scenario scenarios/box/path.yaml                                              # the example: five points
python simulate.py --scenario scenarios/tetra/4.yaml --waypoints 1,0,1.5 1,1,1.5 0,0,1             # any structure
python simulate.py --scenario scenarios/tetra/4.yaml --waypoints 1,0,1.5 1,1,1.5 0,0,1 --path_pause 1   # stop at each
```

In a file, the points are a list:

```yaml
waypoints: [[1, 0, 1.5], [1, 1, 1.5], [0, 0, 1]]
```

| Setting | What it does | Default |
|---|---|---|
| `path_speed` | Average speed. A corner that is too sharp for it is flown slower | 0.5 m/s |
| `path_pause` | How long it waits at each point. With 0 it flies through the points on a smooth curve, with more it flies straight and stops at each | 0 s |
| `path_heading` | `keep`: it keeps the heading it docked with. `along`: its front follows the way. Large structures turn slowly | `keep` |
| `check_path_cm` | The run passes if the structure stays this close to the plan | 10 cm |

With a failure or a circle in the same run, the path comes last. A path that would bring a cage near the ground is refused before the flight. [dev/dock.md](dev/dock.md#the-path) says how the way is planned.

## Experiments

An experiment asks one question of any structure and any drone. It is a small file that changes the mission or a part of the physics, and says nothing about cage, layout, size or drone. You choose those with `--scenario`, `--drone` and the flags, and add the experiment:

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --experiment without-air
python simulate.py --scenario scenarios/hex/7.yaml --experiment path --drone crazyflie_brushless
```

| `--experiment` | What it asks |
|---|---|
| **Fly it** | |
| `dock-and-land` | Does it dock, hover and land? Nothing is changed |
| `circle` | How closely does it follow a circle? |
| `path` | How closely does it follow a square with a climb? |
| `lose-motors` | Does it catch itself when the modules on one side lose half of their thrust? |
| **Change one thing** | |
| `without-air` | What still fails without jets and drag? |
| `on-its-own` | Can the modules fly a circle together without messages? |
| `neighbours-talk` | Is it better when neighbours tell each other how far off they are? |
| `slow-motors` | Does it still catch a failure when the controller does not allow for slow motors? |
| `no-position` | Do modules find each other with their motion sensors alone? |
| `stiff-cages` | How much of the shaking comes from cages and joints that bend? |
| `published-air` | Where does the downwash formula break down as it was first published? |
| `large-modules` | Does a tiling shake when its large modules correct their place as fast as small ones? Only for tilings |
| **Something else** | |
| `one-module` | Does one module hover alone? |
| `published-controller` | Does the usual controller of the Crazyflie cope with real motors? One module, and no other drone |
| `several-structures` | One structure of every cage in the same room. It brings its own structures and leaves yours out |
| `air-on-a-grid` | Does air that is computed cell by cell agree with the quick formulas? One module, slow |

The files are in `scenarios/experiments/`. A flag still beats an experiment, so `--experiment circle --laps 1` flies one lap.

**Your own.** Put a file into `my_experiments/` at the top of the repository, and fly it by its name: `--experiment NAME`. Git ignores that folder, and a [cluster run](cluster.md) takes it along. The file starts with its title and its question, and then sets what it changes:

```yaml
# Half the jet: Is half of the downwash still too much?
# Group: Change one thing
jet_gain: 0.5
```

`# Only for: tiling, hex` limits it to some cages. An experiment that sets the drone or the structure is refused. The one exception is `include`, which brings whole structures of its own.

The folder of a run carries the experiment's name, such as `results/runs/tetra-4/mujoco-full-without-air/`. The same settings given by hand are the same question, so changing an experiment's file makes the runs made with it stale.

## Set up your own scenario

There are 340 settings, and you need very few of them. They come in three levels. The 18 essential ones say what flies and which mission it flies. The advanced ones tune an experiment. The expert ones are constants of the physical models and of the numerics.

As an example, take this question: can four box modules still fly a circle on a half-empty battery?

**1. Choose the closest scenario.** `scenarios/box/3x3.yaml` flies box cages in a square.

**2. Change the essential settings.** `python simulate.py -h` lists them on one screen. Here two are enough: `size: 2` for four modules, and `circle: true`.

**3. Find one more setting by word.**

```bash
python simulate.py --help battery
```

The answer includes `battery_soc0`, the battery charge at take-off, from 0 (empty) to 1 (full).

**4. Try it.** `--print_config` prints the settings the run would use and does not fly. Check them, then drop that flag.

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --size 2 --circle true --battery_soc0 0.5 --print_config
```

**5. Save it under a name.** Write only what matters to a new file, for example `mine/low-battery.yaml`. Start it with a comment that says what it flies.

```yaml
# mine/low-battery: four box modules fly a circle on a half-empty battery.
task: dock
cage: box
layout: square
size: 2
circle: true
battery_soc0: 0.5
```

**6. Run it.**

```bash
python simulate.py --scenario mine/low-battery.yaml
```

The run ends with its self-checks and names its folder, `results/runs/mine-low-battery/mujoco-full-circle/`. The structure passes and stays within about 5 cm of the circle.

The same works in the browser, on the [Fly page](results.md#fly). In step 2 choose the 3 × 3 square and set Size to 2. In step 4 add a Circle. In step 6 type `battery` in the search box, and set Charge at take-off to 0.5. Name the flight and press Fly. "Save as a file" keeps the scenario.

## Find a setting

| You want | Use |
|---|---|
| The essential settings and the groups | `python simulate.py -h` |
| One group of settings | `python simulate.py --help GROUP`, for example `--help mission` |
| Settings about one topic | `python simulate.py --help WORD`, for example `--help battery` |
| Every setting, explained | `python simulate.py --help all` |
| The settings a run would use, without running it | `python simulate.py --scenario FILE --print_config` |
| A page to search, with the source of each value | `python simulate.py --task replay`, then the page **Settings** |
| Every setting at its default, as YAML | `scenarios/master.yaml` (one shorter file per cage: `scenarios/<cage>/master.yaml`) |

The help says when a setting has an effect, for example "Used only with aero: navier_stokes". With any other choice, it is ignored. The Fly page hides such settings.

## Select failing modules

Enable the failure segment with `failure: true`. For example, in a 3 × 3 box, `fail_modules: [0, 3, 6]` selects the left column. IDs start at zero and follow the printed layout map. `edge` selects the −x edge of the bottom layer, and `[]` selects none. On the Fly page, choose **Pick in the plan** and click the docked modules, or type their numbers. For a world made of included scenarios, set the numbers in each included file.

Next: [realism.md](realism.md).
