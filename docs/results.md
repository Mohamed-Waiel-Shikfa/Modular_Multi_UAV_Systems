# Results and pages

## Where a run goes

A run answers a question: this scenario, on this engine, with these settings. Each question has one folder, and a new answer replaces the old one.

```
results/
  runs/
    box-3x3/
      mujoco-full/              scenarios/box/3x3.yaml --sim mujoco
      mujoco-full-failure/      the same with --failure true
      pybullet-ideal-seed3/     another engine, preset and seed
      mujoco-full-size-8/       any other setting on the command line, in words; a long list becomes a short code
  gate-full/                    the report of a gate, scorecard or ablation
  simulate/                     runs started from the browser
```

Use `--output_folder NAME` to put a run somewhere else.

In the folder of a flight:

| File | What it holds |
|---|---|
| `summary.json` | Checks, phase times, why a failed flight was given up, and what produced the run |
| `replay.json`, `replay.bin` | The recording for the pages, about 30 MB for two modules over 13 s |
| `scenario.yaml` | The settings, ready to run again |

| You want | Add |
|---|---|
| No recording | `--layers none` |
| Only some layers | `--layers rotors,flow`, or all but some: `--layers -smoke,-flow` |
| The flight log as `.npy` | `--save_log` |
| A video from the engine's own window | `--record --gui` |

`--sim mujoco pybullet` flies in both engines, one after the other. Each run gets a folder of its own, and `diff_<scenario>.png` shows how far the flights drift apart.

## Does a saved result still hold?

The simulator keeps changing, so an old result may no longer be what today's code would give. Every run records the settings, the source files and the package versions it used. From that, each saved run is one of three things:

| State | Meaning |
|---|---|
| current | The same command would run the same code with the same settings |
| stale | A setting, a source file it uses, or a package has changed since |
| unknown | It carries no record of its origin |

Every flight runs through the same physics program, so a change of any of its models makes every saved flight stale, `ideal` ones too. The engines count one by one: a change for PyBullet leaves MuJoCo runs current. Comments and formatting do not count. A change that rearranges code without changing behaviour does count, because the simulator cannot tell the difference.

```bash
python simulate.py --task results                           # list the saved runs, their state and why
python simulate.py --task results --results_prune stale     # delete the ones that no longer hold
```

The gate, the scorecard's flights and the ablation reuse every current run and fly only the others. `--ensemble_reuse false` flies them all. The pages in the browser mark runs that are not current and say what has changed, and the Fly page does not offer them as already flown.

## What to keep

Anything in `results/` can be deleted, because a command brings it back. Three things are kept elsewhere:

- **Numbers in a document.** Copy them into the document with the version that produced them, as [reproduce.md](reproduce.md) does. To get the run back, check out that version's tag.
- **Data behind a figure in a paper or report.** Extract the small table the figure needs and keep it next to the figure.
- **Reference flights for the tests.** They are in `tests/data/`.

## The pages

Video: [Looking at flights](https://youtu.be/Z5_hCkGId7g) (1:34)

```bash
python simulate.py --task replay
```

It shows the flights that come with the simulator and every run in `results/`; `--replay_dir` names another folder, or single runs. Open `http://127.0.0.1:8765/` (change the port with `--replay_port`). Ctrl-C stops the server. The tabs are The story, Videos, Gallery, Fly, Settings, Writing and References. They stay in sight, and a flight opens on a page of its own. Everything works offline, except the videos, which play from YouTube, and the published works, which lie with their publishers.

A flight looks the same everywhere: one long exposure. The structure is drawn at equal steps in time, from take-off on the left to landing on the right. Point at it to light one moment, and click to watch from there. Red always means failure. The other colours belong to a measurement or to a part of the mission.

The pages have sound: short effects for what you press, and the hum of the rotors while a flight plays. The hum follows the recorded rotor speeds, so you hear the docking, the failure and the landing. Point at the speaker at the top right for the volume; a click on it, or `M`, turns the sound off. The Show panel of a flight switches the rotors, the air, the events and the buttons separately. This browser remembers your choice.

### The story

The research in order, told in flights: where the work started, what was built, how it became real, and what the design cannot do. Underlined words open the flight at that moment. Every flight opens with the views and measurements that show what its text is about, and the small numbers lead to the sources at the end of the page. Its flights come with the simulator, so what else you fly never changes it.

### Videos

Eleven short videos, 22 minutes in all: six on using the simulator, five on how it works. The chosen one stands on top with its chapters, the list of all of them below. **Watch** plays it on the screen beside them, and a chapter jumps to its moment. Nothing is loaded from YouTube before you press. There the videos are [a playlist](https://www.youtube.com/playlist?list=PLcHBy053XOzo).

### Gallery

Every flight, newest first and by the day on which it was flown, named by what flew and not by its scenario file: `box/3x3` with `--size 8` is an "8 × 8 square". Two dozen of them come with the simulator, in `modular_uav/viz/replay/gallery/`: all that the story tells of, and some that it leaves out. They open at once, without flying anything, and what you fly yourself joins them.

- **Find a flight.** Search (`/`) takes structures, missions, simulators, settings and results: `pyramid failure`, `pybullet`, `size 8`. **Held**, **Failed** and **Many flights** keep only those.
- **Compare** two: press it on both, then "Compare them". They play side by side on one clock.
- **Repeat** shows the command and the settings. See [Repeat a run](#repeat-a-run).
- **Delete** is there for what you flew yourself. It moves the run to `.trash/` inside the results folder. Move it back to restore it, or delete `.trash` to free the space.

Many flights of one scenario (`task: batch`) are one row, with the picture of a typical one in ink and some others in their colours. See [Many flights in one picture](#many-flights-in-one-picture).

Two runs that ask the same question write into the same folder, so the newer one replaces the older one. After a change of the physics, `--task results --results_prune stale` deletes the ones that no longer hold ([above](#does-a-saved-result-still-hold)).

The flights that come with the simulator are packed to a twentieth of their size: every number is rounded to a step that no page can show, and the air is kept at every second picture. Their results in `summary.json` are untouched, and **Repeat** has the command that flies each one again. How to change the list: [viewer.md](dev/viewer.md#the-story-and-the-gallery).

### A flight

Open it from the story or from the gallery, or directly:

```bash
python simulate.py --task replay --replay_dir results/runs/box-3x3/mujoco-full
python simulate.py --task replay --replay_dir results/runs/tetra-4/mujoco-ideal results/runs/tetra-4/mujoco-full
```

- **Show**, on the left, picks what is drawn: the modules and where they are sent, the thrust and speed of the rotors, the air as a slice, smoke or arrows, the forces, and the strain in the joints. It also has the kinds of sound. The panel is the same for every run: what this one does not have is struck through, and says so when you point at it.
- **The picture** follows the structure. Drag to turn it, scroll to come closer. To move it sideways, drag with the right button or with Shift, or switch on the button with the four arrows; Follow brings the structure back to the middle. Click a module to measure that one alone.
- **This flight**, on the right, says how it ended, which checks it met, what was changed, and what flew. With two runs it lists the settings that differ.
- **The time axis** holds the parts of the mission, the exposure and the measurements, one below the other. Press or drag anywhere on it to move in time. Point at it to read every measurement at that moment.
- **Measure** adds and removes measurements. See [What is measured](#what-is-measured).

| Key | Does |
|---|---|
| Space | Play or pause |
| ← →, with Shift | One frame, one second |
| 1 2 3 4, + − | Camera: follow, orbit, side, top; closer, farther |
| 5 | Tour: each structure in turn, when several fly |
| L, I, P | Show, This flight, the choice of measurements |
| H | Move the view: drag, or the arrow keys |
| F | Only the flight, without panels |
| M | Sound on or off |
| Page up, Page down | One second |
| Home, End | Start, end |
| Esc | Close the choice, else leave "only the flight", else measure all modules again |

### Many flights in one picture

```bash
python simulate.py --scenario scenarios/hex/7.yaml --size 3 --task batch --batch_flights 256     # --cluster true for a large structure
```

The Fly page does the same with its ghosts. One flight says what can happen. Many flights of the same scenario, each with its own noise, wind and small differences between the modules, say how often. The page lays them over each other as ghosts, one colour each, and plays them at the same time. Where they agree you see one structure, and a flight that leaves shows its colour.

- **Flights**, on the left, chooses which are drawn: all, those that held, those that failed, or those that ended in one way. **Shown** says how many, with the slider or as a number. The buttons below say which ones come first: spread over all seeds, at random, the most typical, the most unusual, the best or the worst.
- **The sheet** has one square per flight. Click a square, or a flight in the picture, to bring that one to the front; Shift and a click picks a second one. Drag over squares to show or hide them.
- **Colour** gives each flight its own, or says how it ended, or how large its worst error, its tilt or its length was.
- **A setting that changes** from flight to flight ([how](experiments.md#how-much-can-it-take)) gives the flights their names and their colours, from its first value to its last. On the right stands how far it holds, and below it every flight as a dot: across, the setting; up, how far it was off its place, against the most that is allowed. A hollow dot failed.
- **Ghosts** makes them stronger or fainter. Cages are drawn at first; drones and paths can be added.
- **The sound** is that of the picked flight, or of the most typical one.
- **Open it alone** flies the picked seed again and records everything. This takes as long as one flight. It is kept with its batch, so the second time it opens at once.

The first 64 flights are recorded (`--batch_record`, from 4 to 1,024), and from the Fly page the first 256.

### Repeat a run

**Repeat**, on both pages, shows for that run:

- the checks it met and missed;
- whether it still holds. If not, it lists what has changed and names the version to go back to;
- the command that asks exactly the same question again. It names the scenario in the library. When that file has changed since, or the run has none, the command runs the saved settings instead, and the sheet offers them as a file;
- the settings, to copy or save;
- from the flight page, a link to exactly this view (moment, camera, layers, module) and a picture of it.

**Fly it differently** opens the same settings on the Fly page.

### Fly

Compose a flight and watch it happen, in six steps. In every step the left panel is where you pick, and the right one fine-tunes exactly what you picked. Go through them in order, or press any step at the top; under its name stands what is chosen now.

1. **Drone.** Pick one, or make your own: from parts, from the numbers of a data sheet, or from a drone file. Its sheet shows what it can do, how sure its numbers are and where each is from. **Test it** flies it and says which estimates are worth a measurement. A number that you change counts for this run; **Save** makes a drone of your own of it, in `my_drones/` ([drones.md](drones.md)).
2. **Structure.** The library, seen from above. Another structure keeps the drone, the experiment and what you changed. The cage follows the size of the drone.
3. **Experiment.** What to fly with this drone and this structure, and what question it answers ([scenarios.md](scenarios.md#experiments)). Another one takes the settings of the last one back and leaves yours. **New experiment** makes one from the changes of this run, in `my_experiments/`.
4. **Mission.** Its blocks in order: rise, dock, hover, and what you add: a failure, a circle, a path. The points of a path can be typed, dragged in the list, or moved in the plan.
5. **Physics.** Real or ideal, then the air, the wind, the cages, the motors, the sensors, the control and the engine, each with what is chosen now.
6. **All settings.** The same groups as in `--help`, with a search (`/`), what you changed, the equations and the settings file itself. A setting that has no effect under the present choices is hidden. The `i` button explains a setting.

Around the steps:

- **The plan** in the middle is the flight as it is meant to go, without any physics. Modules that will fail are red. Press a block on the time axis, and the plan plays only that part.
- **This run** opens and saves the settings as a file, or starts over with the first step. The browser keeps a run that you have not saved.
- **Fly** (`Ctrl+Enter`) runs it on this computer into `results/simulate/<name>/`. The same time axis fills as it goes, and the picture of the plan gives way to the real flight. If exactly this flight is recorded already and still holds, the page offers to watch it instead. A plan that cannot be built says why, and marks the step and the settings to change. An engine that is not installed cannot be chosen, and the page says how to get it. Runs still going when you stop the server are stopped too.
- **Ghosts** are the same run many times at once, up to 1,000, counted and [laid over each other](#many-flights-in-one-picture). Beside Fly stands how many. The Experiment step says what makes them differ. **Chance** gives each other noise, other gusts and slightly other modules, and shows how often the run holds. **One setting** goes from one value to another, or through a few choices, and shows how much it can take. Start from a ready question, such as "How strong may the drafts be?", or take any setting. On a laptop 16 flights of nine modules take 20 seconds and 64 about a minute.

### Settings

Every field of a scenario, by group: what it does, its default and unit, the words it can be, when it has an effect, where its value comes from, and the equations it enters. A published work that a value comes from leads to its place on [References](#references).

- **Search** (`/`) takes every word of a setting, its details included. **Essential**, **Advanced** and **For experts** keep one level.
- **Numbers of** shows the numbers of another drone, and the sizes that follow from it, each with where it is from.
- **The name** of a setting is its address: `settings.html#wind_sigma`.
- The same list is in the terminal: `--help GROUP`, `--help WORD`, `--help all`.

### Writing

The reports, posters and talks about this project, newest first, each with some of its pages. A click on a page opens the document there.

To add one, put the PDF into `modular_uav/viz/replay/writing/`, describe it in `writing.json`, and make a picture of each page to show:

```bash
pdftoppm -r 160 -f 5 -l 5 -singlefile -png report.pdf page && cwebp -q 82 -resize 640 0 page.png -o report-5.webp
```

### References

Every work this project cites, by topic, newest first, with its DOI and a link to where it was published. **Used here** says what the simulator takes from a work, and names the settings that do. Search (`/`) takes names, years, words of a title and DOIs. The page is made from [references.md](references.md): add a new work there, one line each.

## Export a video

```bash
python simulate.py --task replay --replay_dir results/runs/tetra-4/mujoco-ideal results/runs/tetra-4/mujoco-full --replay_video results/ideal_vs_full.mp4
```

This renders 1920 × 1080 at 30 fps and needs headless Chromium and `ffmpeg`. `--replay_show` picks what is drawn, for example `--replay_show bodies,slice,arrows,thrust`.

## What is measured

Video: [Plots](https://youtu.be/_Vt3pBC1Tow) (2:19)

The measurements of a flight share its time axis. Dashed lines across them are events: the docking, a failure, a joint that breaks. The value in front of a curve is the one at the playhead, or under the pointer. The `?` button says what a measurement shows, `log` switches between a logarithmic and a linear axis, and `×` removes it.

The two choices under **Measure** say which modules count and how they are summed up. On the left: all of them, those that fail, one structure of several, or any that you mark with a click in the picture (Shift adds more). On the right: automatic, which is the usual summary of each measurement, or the mean, the median, the largest, the smallest, the middle half, the full range, the spread and others, several at a time, or one line for each module.

| Measurement | Shows |
|---|---|
| Height, m | Centre of the structure against where it is sent |
| Speed, m/s | How fast the centre moves |
| Tilt, ° | How far a module leans from level: largest and mean |
| Off target, cm (log) | Centre to where it is sent; dashed: the vertical part |
| Estimate error, cm (log) | Onboard estimate to truth, worst module; dashed: speed × positioning latency for that module |
| Rotor speed, krpm | Mean, band from slowest to fastest, mean command (dashed), rotor limit |
| Thrust, % of weight | What a module's four rotors push: mean, and band from least to most |
| Battery, V; battery current, A | Lowest and mean voltage; largest and mean current |
| Push of the air, % of weight | Largest and mean force of the air on a module |
| Joint strain, mm | Largest and mean joint |
| Turning rate, rad/s; acceleration, m/s² | What the motion sensors report: largest and mean module |

A measurement is offered only when the run recorded its data. How each is computed: [viewer.md](dev/viewer.md#measurements).

### Why the estimate error goes down

The estimate error is not drift. Every position fix (motion capture by default, 100 times a second) pulls the estimate back to the truth, so the error cannot build up. But each fix arrives 17 ms late and is used as if it were current, as on the real drone, so a moving module's estimate trails it by about speed × latency. The error rises while modules fly fast and falls when they slow down; the dashed line in the panel is that prediction. With `--mocap_latency 0` it stays near 0.1 cm; with `--positioning none` (the motion sensor alone) it grows without bound and the run fails. How the estimator works: [sensing.md](dev/realism/sensing.md#estimator).

Plots outside the browser:

- `--plot`: after the run, a window with each module's position, velocity, attitude, body rates and rotor speeds over time.
- `--live_plot`: a window during the run with height, horizontal error and tilt of each assembly against their targets.

Next: [experiments.md](experiments.md).
