# Results

## Where outputs go

Every run writes into `output_folder`, which is `results/` by default. A normal run writes a replay there: `replay.json` and `replay.bin` (about 30 MB for a 2-module, 13 s run).

The next run into the same folder overwrites it. Give each run you want to keep its own folder:

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --failure true --output_folder results/box3x3-fail
```

| You want | Add |
|---|---|
| No replay (saves disk and a little time) | `--layers none` |
| Only some recorded layers | `--layers rotors,flow`, or all but some: `--layers -smoke,-flow` |
| The flight log as `.npy` | `--save_log` |
| A JSON summary of checks and phase times | `--summary_json results/box3x3-fail/summary.json` |
| A video from the simulator itself | `--record --gui` (PyBullet writes an MP4; MuJoCo writes PNG frames) |

With `--sim both`, each simulator writes its replay into `output_folder/pybullet/` and `output_folder/mujoco/`, plus `diff_<scenario>.png`: how far apart the two runs drift over time (centre of mass in cm, attitude in degrees, worst module in cm).

## The replay viewer

```bash
python simulate.py --task replay --replay_dir results/box3x3-fail
```

Open `http://127.0.0.1:8765/` (change the port with `--replay_port`). Ctrl-C stops the server. It works offline.

The viewer plays the run in 3-D with a timeline. A panel toggles each recorded layer: rotor thrust, the air's force on each module, smoke tracers that show where the air goes, air-speed slices, weld strain, the onboard estimate against the truth, sensors and battery. The panel button in the header, left of the theme button (or the C key), hides the plot column so the 3-D view takes the whole width, and shows it again. The page remembers the choice.

Two runs side by side, on one clock:

```bash
python simulate.py --task replay --replay_dir results/ideal results/full
```

## The gallery

Point `--replay_dir` at a folder that holds several runs, at any depth, and you get the gallery instead:

```bash
python simulate.py --task replay --replay_dir results
```

The gallery shows one card per layout, not one row per run. A card has a top view of the layout, a plain title ("3 × 3 square", "Kagome tiling (3.6.3.6)"), one sentence on what makes it different (the first line of its scenario file), the module count and a small result grid: one row per variant (Hover, Circle, Failure), one column per simulator (PyBullet, MuJoCo). Each cell links to that replay, marks it passed (●) or failed (✕), shows the flight time, and says in its tooltip which checks failed and how long it took to compute. The card's footer gives the total compute time and replay size.

The page tells the project's story, top to bottom, in four chapters:

1. **Where we started:** what the upstream simulators gave us, one bare Crazyflie on the stock PID and the upstream downwash model, which blows a flat assembly apart.
2. **What we built:** every cage and layout, and the missions (hover, dock, circle, failure), on ideal physics, where all of them pass (the kagome file stages its modules 0.1 m apart so its triangles can lift off).
3. **Made it realistic:** the same library under full physics.
4. **Breaking it:** the failure studies, one cause per section (3-D structures, mixed module sizes, no positioning, controller choice, cage physics); each card says why it fails in a "Why:" line.

Your runs (started from the Simulate page, newest first) come after the story, and every run no section shows (older studies, realism benches, estimate demos) is under "Other recorded runs", collapsed at the bottom. Each section shows one preset, so there is no physics switch: the same layout appears once under ideal physics (chapter 2) and once under full physics (chapter 3). The strip under the search box jumps to a section, numbered by chapter; search filters the cards of every section. Runs of scenarios that were removed from the library are not drawn.

- **Full physics | Ideal** picks which runs fill the grids (the control is hidden when only one exists). Your own Simulate runs show under either.
- **Search** (`/`) filters cards by title, description or cage; **Failed only** keeps the layouts that have a failed run.
- **Compare** turns the result cells into pickers (or shift-click a cell): pick two and open them side by side.
- If a layout has several recorded runs of the same variant and simulator, the cell shows the one in a `runs/` folder, else the newest.

## Compose and run a scenario: the Simulate page

The same server has a Simulate page at `/simulate.html` (it works with one run too):

```bash
python simulate.py --task replay --replay_dir results     # then open http://127.0.0.1:8765/simulate.html
```

- **Run name.** The box at the top of the form names the run. The name is its title in the gallery, the jobs panel and the viewer, and its folder under `simulate_dir` is the name in lower case with dashes (`-2`, `-3`, ... when taken; `run.json` keeps the name as typed). Left empty, a name is made from the scenario (e.g. "box 3x3 circle").
- **Already simulated.** After each preview the page asks the server whether a finished run of the same scenario exists: same resolved settings, ignoring only where output goes and what is recorded or drawn (`output_folder`, `layers`, `gui`, `plume`, `replay_*`, ...); `sim`, `seed`, `freq` and every model choice count. If one does, Run becomes "Open run" (it opens that replay) and "Run again" starts a new simulation anyway. A match on a run recorded before `scenario.yaml` existed is marked approximate. The server applies the same check to every run request (`POST /api/run` returns the existing run unless the request says `force`).
- **Fields reference.** The header button opens a side panel with the field reference (`docs/fields.html`, also served at `/fields.html`): every field under the same sections as the form, with its default, choices, full help, symbol, the equations it enters and when it is active. "More" in a field's info panel opens the panel at that field. Esc or × closes it.
- **Delete a run.** "Delete run" in the viewer's header (one run open), or Delete on a card under Your runs, after a confirmation moves the run's folder to `.trash/` in the results folder it came from (for example `results/.trash/20261208-093941-simulate__my-run`). The gallery never lists dot folders, so the run disappears; move the folder back to restore it, or delete `.trash` to free the space. A run that is still simulating cannot be deleted (cancel it first).
- **Open in Simulate.** A run open in the viewer (one run, from the gallery) has an "Open in Simulate" link in its header. It opens this page on the scenario that run was recorded from. Every dock or hover run that records a replay now writes the fields its scenario file and command line set to `scenario.yaml` in its folder (automatic settings stay automatic), so that is exact; runs recorded earlier are rebuilt from their library scenario plus the fields their `replay.json` kept, and the page says "approximate". Your saved draft stays untouched until you edit.
- **Fields on the left**, grouped so you see only what matters: the scenario first (task, cage, layout, failure
  and circle, simulator, realism, seed, include), then collapsed sections for the mission details, the realism
  effects (each model's details only while that model is chosen, each effect's details only while it is on), the engine and the recording.
  Every section starts collapsed except the scenario and model essentials; a collapsed section that holds a changed
  value shows a "changed" badge. The model, controller and sensing sections open with an **Equations** block: the
  governing equations their settings enter (thrust map, motor lag, drag, ground effect, wind, weld spring-damper,
  sensor noise, the PID gains), each with a one-line caption. Fields that appear in an equation show their symbol
  next to the label, name the equation in their help, and highlight it while hovered or focused.
  Each field shows its YAML key, its default, its unit and its help on demand. Search them with `/`; "Changed only"
  lists what differs from the defaults.
- **The YAML box** at the bottom is the scenario file: only the fields you changed, under an explainer comment.
  Edit it directly and the form follows (it is checked by the same loader as the command line). Import a library
  scenario (`L`) or a file; Export downloads the YAML.
- **The preview on the right** (above the fields on narrow screens) shows the planned mission as keyframes (on the ground, staging, docking, hover,
  failure, circle, landing) with their planned times. It builds the real layout without any physics, so it is
  instant; it assumes every phase succeeds.
- **Run** (`Ctrl+Enter`) launches `simulate.py` on that YAML, headless, into its own folder under `simulate_dir`
  (default `results/simulate/<date>-<time>-<name>/`: `scenario.yaml`, the replay, `summary.json`, `stdout.log`).
  Its progress, log and result show on the page; when it ends, "Open replay" opens it in the viewer.
  Runs still going when you stop the server are stopped too.

## Export a video

```bash
python simulate.py --task replay --replay_dir results/ideal results/full --replay_video results/ideal_vs_full.mp4
```

This renders 1920 x 1080 at 30 fps and needs headless Chromium and `ffmpeg`. `--replay_show` picks what is drawn, for example `--replay_show bodies,slice,arrows,thrust`.

## The plots

In the viewer, plot panels share the timeline. Shaded bands are phases (named above each plot); dashed lines are events (snap, failure, weld break). Hover a plot to read every panel at that instant (the legends show the values, "at 3.42 s"); click or drag to seek. The `i` button on a panel explains what it shows; `log` switches an error panel between a logarithmic and a linear axis. Click a module in the 3-D view to focus the plots on it.

| Panel | Shows |
|---|---|
| Height, m | Assembly centre against its setpoint |
| Tracking error, cm (log) | Centre to setpoint, worst mission; dashed: the vertical part |
| Estimate error, cm (log) | Onboard estimate to truth, worst module; dashed: speed × positioning latency for that module |
| Rotor speed, krpm | Mean, slowest-to-fastest band, mean command (dashed), rotor limit |
| Air's force, % of weight | Largest and mean force of the air on a module |
| Weld strain, mm | Largest and mean weld |
| Battery, V | Lowest and mean module |
| Gyro, rad/s; accelerometer, m/s² | Largest and mean module |

Panels appear only when the run recorded their data.

### Why the estimate error goes down

The estimate error is not drift. Every position fix (motion capture by default, 100 times a second) pulls the estimate back to the truth, so the error cannot build up. But each fix arrives 17 ms late and is used as if it were current, as on the real drone, so a moving module's estimate trails it by about speed × latency. The error rises while modules fly fast and falls when they slow down; the dashed line in the panel is that prediction. With `--mocap_latency 0` it stays near 0.1 cm; with `--positioning none` (IMU only) it grows without bound and the run fails. Details and measurements: [realism_viz.md](dev/realism/realism_viz.md#plots).

Plots outside the viewer:

- `--plot`: after the run, a window with each module's position, velocity, attitude, body rates and rotor speeds over time.
- `--live_plot`: a window during the run with height, horizontal error and tilt of each assembly against their targets.

Next: [experiments.md](experiments.md).
