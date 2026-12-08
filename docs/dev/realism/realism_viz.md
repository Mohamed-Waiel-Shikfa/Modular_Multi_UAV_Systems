# Visualising the air and the forces

Two views of the same quantities:

- **Live**, in the simulator's own window while a run flies (`plume`, needs `gui`).
- **Replay**, in the browser after the run (every run records one, see `layers`; then `task: replay`). It combines the recorded layers in real time with toggles, has synced plots, two runs side by side, a gallery of many runs and an MP4 export for slides.

Everything here is visual only. Nothing feeds back into the physics: a run's flight is bit-identical with any `layers` (the smoke has its own random stream, `Aero.velocity_at` only reads), and with `layers: none` and `plume: off` nothing of this code runs at all.

## Record and view a replay

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --sim mujoco --output_folder results/full     # every layer
python simulate.py --scenario scenarios/tetra/4.yaml --sim mujoco --realism ideal --output_folder results/ideal
python simulate.py --scenario scenarios/tetra/4.yaml --sim mujoco --layers rotors,flow             # core + those
python simulate.py --scenario scenarios/tetra/4.yaml --sim mujoco --layers -smoke,-flow            # all but those
python simulate.py --scenario scenarios/tetra/4.yaml --sim mujoco --layers none                    # no replay
python simulate.py --task replay --replay_dir results/full                     # one run
python simulate.py --task replay --replay_dir results/ideal results/full       # side by side, one clock
python simulate.py --task replay --replay_dir results                          # a folder of runs: the gallery
python simulate.py --task replay --replay_dir results/ideal results/full --replay_video results/ideal_vs_full.mp4
python simulate.py --task replay --replay_dir results/full --replay_video results/full.mp4 --replay_show bodies,slice,arrows,thrust
python simulate.py --task replay --replay_dir results/full --replay_video results/full_4k.mp4 --replay_video_scale 2 --replay_video_panel false
```

- **Serving.** `task: replay` serves on `http://127.0.0.1:replay_port/` (default 8765) until Ctrl-C.
- **Viewer or gallery.** When every `replay_dir` is a run (a folder with `replay.json` and `replay.bin`) with no other run below it, the page is the viewer on those runs, as before. Otherwise the `replay_dir`s are searched for runs at any depth and the page is the gallery (below); so a stray replay at the top of `results/` no longer hides the runs under it.
- **Offline.** The viewer and the gallery are self-contained: three.js 0.170.0, uPlot 1.6.31 and the Barlow fonts are vendored in `modular_uav/viz/replay/vendor/` (see its README), so they work without the internet.
- **Two runs.** Each half is named by the fields that differ between the runs, for example "realism ideal" and "realism full".
- **`sim: both`.** When the run records layers, each backend writes into `output_folder/<sim>/`, and the two folders open side by side the same way.
- **What is recorded (`layers`).** `all` by default; `none` writes nothing; a list records `core` plus those layers; a list of `-name` records all but those. In YAML: `layers: [rotors, flow]`, `layers: [-smoke, -flow]`. Unknown names are a config error that lists the valid ones.
- **Runs that record nothing by default.** `benchmark`, `scalability` and `physics_benchmark` (recording would distort their timings; `physics_benchmark` has no recording path at all), and every run of a `scorecard`, `ablation` or `gate` ensemble (they get `--layers none`). Setting `layers` explicitly on the calling task turns recording back on and is forwarded to the runs.
- **What is shown (`replay_show`).** The viewer's `layers=` list (below) for the printed URL and for `replay_video`. Empty: the viewer's defaults.

## The viewer

### Layer panel

Bottom left of the 3-D view; L shows and hides it. It is built from the replay's manifest: one row per layer the run recorded (`manifest.layers`), in one fixed order, then the layers that were requested but skipped, greyed out with the reason as their tooltip (for example "no air model under realism: ideal"). Side by side, a layer recorded in only one run says so in its tooltip. Each row shows the layer's units (from the manifest) and, when it is on, its views as chips and the key of each view that is on: glyph, scale and colour ramp. A click on the row turns the whole layer on (its default views) or off; a chip turns one view.

| Layer | Views (`layers=` names) | On at start |
|---|---|---|
| `core` | `bodies` (cages, airframe, rotor discs, shadows), `target` (setpoints) | `bodies` |
| `estimate` | `est` | |
| `rotors` | `thrust`, `speed` (disc tint by rotor speed), `rforce` (each rotor's whole force) | `thrust` |
| `forces` | `air`, `total`, `weld` | |
| `smoke` | `smoke` | |
| `flow` | `slice` (vertical), `ground`, `arrows` (in-plane, on the vertical slice) | `slice` |
| `welds` | `strain` | `strain` |
| `sensors` | `sensors`: the gyro and accelerometer plot panels | |
| `power` | `power`: the battery-voltage plot panel | |

The panel starts open for one run and closed side by side (it would cover the left run) or below 700 px; `panel=1` or `panel=0` overrides. In a video (`?video=1`) it is a legend: only the layers that are on, without toggles.

### URL parameters

The view is in the URL, so a link reproduces it. Layer and plot changes rewrite the URL in place.

| Parameter | Effect |
|---|---|
| `layers=bodies,slice,thrust` | Views on. A layer name turns on all its views (`layers=flow`), `-name` turns one off, `default` is the start set, `all` everything recorded (`layers=all,-smoke`). Without it: the start set |
| `plots=height,error,rotor` | Plot panels, in this order (names in the plot table; the old `rpm` means `rotor`). Without it: `height,error,esterr,rotor,air`, those the runs have data for |
| `focus=3` | Plots focused on module 3 (its id in the run) |
| `t=6.5` | Start at that time |
| `cam=follow\|orbit\|side\|top` | Start with that camera |
| `theme=dark\|light` | Start in that theme |
| `panel=0\|1` | Layer panel closed or open at start |
| `charts=0` | Hide the plot column; the 3-D view takes the whole width (used by `replay_video_panel: false`) |
| `r=<id>` (repeat for two) | Gallery mode: the runs to open, by gallery id |
| `run=1` | Show only one of the served runs |
| `play=1`, `speed=2` | Start playing, at that speed |
| `smoke=0`, `forces=0`, `ghost=1`, `stress=1` | Older links: `smoke`, `thrust` + `air`, `est`, `strain` off or on |

### Keyboard

| Key | Action |
|---|---|
| Space | Play, pause |
| ← →, Shift+← → | One frame, one second |
| Home, End | Start, end |
| 1 2 3 4 | Camera follow, orbit, side, top |
| L | Show or hide the layer panel |
| P | Open or close the plot chooser |
| C | Hide or show the plot column (also the panel button in the header; remembered in localStorage `replay-charts`, overridden by `charts=0`) |
| Esc | Close the plot chooser, else show all modules again |

A click on a module in the 3-D view focuses the plots on it (its cage turns the focus colour, the plots header says "Module i"); a click on empty space, Esc or × goes back to all modules.

### What each element means

| Element (view) | Meaning | Units and scale |
|---|---|---|
| Cage rods, Crazyflie body, rotor discs (`bodies`) | True pose of every module (body origin, quaternion), interpolated between frames | m |
| Small wire diamond (`target`) | Each module's current position setpoint (`target` block) | m |
| Dashed cage (`est`) | The module's onboard estimate (`Sim.state`, the EKF under `realism: full`) | Offset from the truth drawn ×10 (real offsets are mm) |
| Thin neutral arrow on each rotor (`thrust`) | Rotor thrust along the rotor axis. The cross-tick marks hover thrust (a quarter of the module's weight). Under ideal: KF rpm² of the command | `arrow_length` (6 cm) at hover, × Froude scale k |
| Rotor disc tint (`speed`) | Actual rotor speed (`omega`) over the module's hover speed. Hover speed: median over the run of ω √(T_hover / T) for frames with T > 0.3 T_hover | Diverging ramp, teal −20 % through grey (hover) to rose +20 %, clipped beyond |
| Gold arrow at each rotor (`rforce`) | The rotor's whole force on the body (`rotor_force`): thrust plus H-force, drag and other in-plane loads. Its part across the rotor axis is drawn ×10, or it would hide under the thrust arrow | Same N-per-cm as thrust; in-plane ×10 |
| Orange arrow from a module's centre (`air`) | The air's force on the module, beyond what its rotors would give in still air. Under `realism: full` it is `aero_force` plus Σ over rotors of (thrust − kf ω²) along the axis plus Σ `rotor_force`, from `sim.realism.viz`. Under `ideal` it is the simulator's own downwash model (`physics/downwash.py`), straight down | `aero_arrow_length` (10 cm) per 10 % of the module's weight |
| Ink arrow from a module's centre (`total`) | Total non-gravity force applied this step (`total`) | Same N-per-cm as thrust: 4 × 6 cm at hover weight |
| Red arrow from a module's centre (`weld`) | Compliant-weld connector force on the module (`bushing`) | Same N-per-cm as thrust |
| Vertical slice (`slice`) | Air speed |u| on the vertical x-z plane through the assembly centroid (`flow_xz`, `flow_origin`, extents in `manifest.flow`), bilinear between cells and interpolated between frames | Shared air-speed ramp, 0 to the top of the legend (m/s). Opacity rises with speed: still air (below about 1 % of the top) is clear. Thin contours at each legend tick |
| Ground slice (`ground`) | Air speed on the plane `ground_z_m` (2 cm) above the floor, centred under the centroid (`flow_ground`) | Same ramp and opacity |
| Arrows on the vertical slice (`arrows`) | In-plane air velocity (u_x, u_z), sampled on a 16 × 12 grid | Direction; length grows with speed up to half the top of the legend, then saturates; clear below 4 % of the top |
| Smoke: streaks with soft heads (`smoke`) | Tracers released at each rotor disk, at a rate proportional to its thrust, carried by the air. A streak is a tracer's path over the last 1/30 s, so its length shows the speed as well as its colour | The same air-speed ramp as the slices. One sequential blue ramp: in the dark theme slow air is dim and fast air is bright; in the light theme slow is pale and fast is deep navy |
| Cage tint and lines between centres (`strain`) | How far each welded pair sits from its slot offset, once its mission has snapped | mm. Grey to red; the top is the run's 98th percentile, so the snap itself does not set the scale |

Force arrows longer than 0.6 m are cut at 0.6 m. Two runs share one air-speed scale (the larger top of the two).

### Plots

The plot panels share the timeline. Shaded bands are phases of mission 0, named above the plot when they are wide enough; dashed lines are events (snap, failure, weld break; coloured per run with two runs). Hovering a panel moves a cursor on every panel at once (uPlot cursor sync), and each legend shows its line's value at that instant ("at 3.42 s"); away from the plots the legends read the playhead. A click or drag seeks. Each panel has an `i` button (what it shows, how it is computed, how to read it) and the error panels a `log` button (logarithmic axis by default: whole decades, at most four below the top, values floored at 0.001 of the unit). "Plots" (or P) picks the panels; only those whose data some run recorded are offered. Panels have a minimum height and the list scrolls, instead of squeezing many panels flat.

| Panel (`plots=`) | All modules | One module (focus) | Needs |
|---|---|---|---|
| Height, m (`height`) | Mass-weighted centre of each mission, solid; its setpoint, dashed | Its height; its setpoint, dashed | `core` |
| Tracking error, cm (`error`, log) | \|centre − setpoint\| (mass-weighted), worst mission, solid; vertical part, dashed | Module to its setpoint | `core` |
| Estimate error, cm (`esterr`, log) | \|est − pose\| of the worst module at each frame, solid; speed × latency of that module, dashed (speed: central difference of the recorded poses; latency: `<positioning>_latency`, 0 with `pos_latency` disabled; no dashed line for `positioning: none` or zero latency) | This module | `estimate` |
| Rotor speed, krpm (`rotor`) | Actual mean over all rotors, solid; slowest-to-fastest band; command mean, dashed (when `omega` is recorded); the rotor limit `max_rpm`, dotted (runs recorded since 2026-12-05) | Its four rotors | `rotors` (`cmd`) |
| Air's force, % of weight (`air`) | Largest module, solid; mean, dashed | This module | `forces` |
| Weld strain, mm (`strain`) | Largest weld, solid; mean over welds, dashed | The welds of this module | `welds` |
| Battery, V (`vbat`) | Lowest module, solid; mean, dashed | This module | `power` |
| Gyro \|ω\|, rad/s (`gyro`) | Largest module, solid; mean, dashed | This module | `sensors` |
| Accelerometer \|a\|, m/s² (`acc`) | Largest module, solid; mean, dashed (body specific force, ~9.81 at hover) | This module | `sensors` |

Every panel is computed from `replay.bin` (not the manifest's series), once per run and focus, and cached, so old and new replays plot the same way. The estimate error used to share the position-error panel as a dotted line on the tracking error's linear axis; it has its own panel since 2026-12-05.

**Reading the estimate error.** It is bounded and follows speed, by design: the estimator fuses an external fix (`positioning`, default mocap at 100 Hz, 17 ms latency) as if it were current, like the firmware (`realism_sensing.md`, "Estimator"), so the estimate trails a moving module by about v·latency and returns to the noise floor when it stops. Measured 2026-12-05 on `scenarios/box/pair.yaml --circle true`, MuJoCo, `realism: full`, seed 0 (worst module): with mocap the error correlates with speed at r = 1.00 and peaks at 2.35 cm while circling; with `--mocap_latency 0` it stays at 0.07–0.11 cm mean in every phase (r = 0.19); with `--positioning none` it grows to 16.6 m within 12 s and the run fails.

```bash
python simulate.py --scenario scenarios/box/pair.yaml --circle true --output_folder results/est/mocap
python simulate.py --scenario scenarios/box/pair.yaml --circle true --mocap_latency 0 --output_folder results/est/no_latency
python simulate.py --scenario scenarios/box/pair.yaml --circle true --positioning none --output_folder results/est/none
```

### Loading and speed

- The `.bin` is streamed once into one buffer (the status line counts the MB) and never copied; every view reads it in place.
- Per frame, nothing is allocated: poses are interpolated into reused vectors, the flow slices are written into reused half-float textures (speed / top of the legend, 64 × 48 and 64 × 64 texels) and the arrows into reused buffers.
- Per run, rotor discs, ticks and each kind of force arrow are one instanced mesh each, and each module's airframe is one merged mesh. A 12-module run with every layer on draws in 70 calls.
- Measured 2026-11-28 on `box/rows` with `rows: [3, 3, 3, 3]` (12 modules, MuJoCo, `realism: full`), headless Chromium on the laptop's Intel Iris Xe (ANGLE, Vulkan), 1440 × 900, every layer on: 0.6 ms per frame updating the scene, 2.6 ms for the whole render call, 60 fps (median and 95th-percentile frame 16.7 ms). `window.replay.bench(frames)` repeats the measurement in any browser.

## The gallery

`task: replay` with a `replay_dir` that is not itself a run serves the gallery: every run below it (any depth; hidden folders, `__pycache__`, `node_modules` and `vendor` skipped).

- **Cards, not rows.** The page draws one card per layout, grouped by showcase purpose. The sections are one list in `viz/gallery.py`, `SHOWCASE` (`[{key, title, short, about, realism?, chapter?, chapter_about?, entries: [{layout, variants?, sub?, note?}]}]`), sent to the client as `gallery.json` `"showcase"`: edit memberships, explanations and "Why:" notes there, nothing in the JS. Page order: `SHOWCASE` as four chapters (a section with `chapter` starts one, its title and `chapter_about` drawn above it: 1 where we started (upstream hover, upstream downwash), 2 what we built (cage variety and missions, `realism: ideal`), 3 made it realistic (the same, `realism: full`), 4 breaking it (3-D structures, mixed sizes, no positioning, controller, cage physics)), then Your runs (`group: simulate`), then "Other recorded runs", a collapsed `<details>` that holds every run no entry shows (a covered layout's other variants included, so nothing is lost). An entry draws one card from the runs of its `layout` (restricted to `variants`); with no runs it is skipped (no empty cards); a layout may repeat across sections; `sub` makes subheadings. Library layouts are `box/3x3`; new scenario files `scenarios/showcase/<name>.yaml` give layout `showcase/<name>` (group `showcase`, variant from the phases: FAILURE fail, CIRCLE circle, else base; title in `TITLES`, blurb from the header line). A section's `realism` keeps only runs of that preset (so a layout appears once per chapter); there is no preset switch. `viz/gallery.py` computes the keys, so `gallery.js` only groups on them: `group`, `layout` (`box/3x3`), `variant` (`base`/`circle`/`fail`), `card` (title, from `TITLES`), and `blurb` (one sentence: line 1 of `scenarios/<layout>.yaml` or `<layout>/base.yaml`, after the `<layout>: ` prefix; else the manifest title). `layout_of()` reads the scenario path (old `<cage>/<layout>/<variant>.yaml` and new `<cage>/<layout>.yaml`); for the flat form the variant is the run folder's `_base/_circle/_fail` suffix, else the manifest phases (FAILURE: fail, CIRCLE: circle, else base). Worlds, hover and realism runs have one variant. The old fields (`family`, `name`, `sim`, ...) are kept, so older viewers keep working. A run of a library layout whose scenario file no longer exists (the removed `hover/hex`, for example) gets `retired: true`: it is still served by id but draws no card. The card's top view draws each module at its last target (its slot), turned as it flew when it ended within 10 cm of the slot, else as it started, so a run that broke apart still shows the shape it was meant to fly.
- **Result grid.** Rows: the variants present (Hover = base, Circle, Failure); columns: simulators present. A cell is the best run of that (variant, simulator): one under a `runs/` folder first, else the newest. It links to the replay, shows pass (●), fail (✕) or unknown (○), the sim time, and in its tooltip the failed checks, compute time and preset. The card footer sums compute time and replay size. Pass or fail is from `summary.json` next to `replay.json` (ensemble runs write it, or any run with `--summary_json <folder>/summary.json`): passed = `exit_code` 0 and every entry of `checks` true; no `summary.json`: unknown.
- **Controls.** Search over card title, blurb, cage and layout (`/` focuses, Esc clears), Failed only, Compare, and a sticky section index with counts. Kept in the URL: `q=`, `failed=1`.
- **Open.** A click on a result cell opens the viewer on that run (`index.html?r=<id>`; the viewer gets an "All runs" link back). Compare mode (or shift-click) picks two cells, then "Open side by side" (`?r=<a>&r=<b>`); a third pick replaces the oldest.
- **Ids.** A run's id is its folder relative to the `replay_dir`; with several `replay_dir`s, prefixed by the index of its root (`0/tetra/full`).
- **Cost.** The index reads each run's manifest and three small seeks into `replay.bin` (the last frame's poses and targets and the first frame's poses, for the layout), never the rest of the `.bin`, and caches the entry by the files' mtime and size: 170 runs of 28 MB took 0.49 s cold and 16 ms cached (measured 2026-11-28). Opening a run streams its `.bin` only then. The server is threaded, so a large download does not block the index.

Server routes (`tasks/replay.py`): `/` (viewer or gallery), `/index.html` (the viewer), `/runs.json` (the runs the viewer loads; in gallery mode those named by `?r=`), `/gallery.json` (the index), `/runs/<i>/<file>` (run mode), `/g/<id>/<file>` (gallery mode; only `replay.json`, `replay.bin`, `summary.json` and `scenario.yaml` of a known run), `/api/run-scenario?id=<id>` (the scenario behind a gallery run), `/simulate.html` and `/api/*` (the Simulate page, below). `replay_video` needs run folders, not a folder of runs.

## The Simulate page (`/simulate.html`)

Compose a scenario from fields, preview it, run it; served by the same server in both modes. Files:
`viz/replay/simulate.html`, `simulate.js` (form, YAML, runs), `simulate-scene.js` (three.js preview),
`simulate.css`; Python: `viz/api.py` (routes), `config/ui.py` (field catalog), `config/scenario_text.py`
(YAML text to values and back), `viz/preview.py`, `viz/jobs.py`. Tests: `tests/test_simulate.py`.

API (all JSON): `GET /api/fields`, `GET /api/scenarios`, `GET /api/scenario?path=scenarios/...`,
`POST /api/parse {yaml}`, `POST /api/yaml {values, comment}`, `POST /api/preview {yaml}`, `POST /api/run {yaml, name?}`,
`GET /api/jobs` (newest first: id, name, folder, run_id, status running|passed|failed|cancelled|error, started,
wall_s, sim_t, planned_s, progress, exit_code, log_tail), `POST /api/jobs/<id>/cancel`; `POST /api/runs/delete {"id"}` moves a gallery run into `<its root>/.trash/<time>-<path with / as __>` (never a served root itself, never a running job; the gallery skips dot folders).

- **Field catalog** (`config/ui.py`, `GET /api/fields`). Each registered field has a control or a reason in
  `HIDDEN`. The Model block resolves Auto from the preset. Active model sections expose effect lists and
  primary inputs, with calibrated settings under Advanced. A configured field remains visible when its model
  is inactive.
- **YAML is the source of truth.** `POST /api/yaml` writes only the fields that differ from their defaults, in
  `FIELDS` order, values formatted as in master.yaml (an `include` of several files one per line), under the
  explainer comment. `POST /api/parse` runs `read_yaml` and `load` on the text (a temporary file; paths such as
  `include` are relative to the codebase root, the server's working directory) and returns the fields it sets,
  the merged config and the comment, or the loader's error message.
- **Preview** (`POST /api/preview`, `viz/preview.py`): the scenario is loaded and built by `dock/world.missions()`
  (layouts, module types, staging, ground grid, failure IDs, include placement), without stepping physics. On desktop the preview stays on the right. Pick in preview opens the docked assembly so clicks toggle map IDs in YAML. For multi-scenario worlds, set IDs in each included file. Keyframes are planned
  states of every module (position, quaternion): ground, staged (`rise_t`), docked (`+ close_t`), hover
  (`+ hover_t`), failure (climb at `climb_rate` to `fail_z`, `hold_t`), recovered (`+ outage_t` + the 5 s
  allowance of `planned_duration` + `final_t`), circle (`laps x lap_t`), landed (two-speed descent + 1 s).
  `task: hover`: one module rising to `hover_target`. Cached by YAML text. The tiling patch
  (`dock/tilings._patch`, O(tiles^2)) is replaced in the server process by a vectorised equivalent with identical
  output (tested), memoised: the slowest library preview is about 0.4 s cold (the six-assembly `tiling` composite, since removed), world/zoo 0.1 s.
- **Runs** (`POST /api/run`, `viz/jobs.py`): `python simulate.py --scenario <run>/scenario.yaml --output_folder
  <run> --summary_json <run>/summary.json --gui false --plot false --live_plot false --plume off`, cwd the codebase
  root, output in `<run>/stdout.log` (first line: the command), `<run>` = `<simulate_dir>/<YYYYmmdd-HHMMSS>-<slug>`.
  Only `task: dock` and `task: hover`. Progress = the last `t=` status line over the planned duration of the
  preview (null without either; `sim: both` counts each pass as half). Cancel terminates the process group. In
  gallery mode the runs under `simulate_dir` are listed too: under their own path when a `replay_dir` contains it, else with ids `@simulate/<run folder>` (the `replay_dir` ids never change), so a finished run gets
  a gallery id and "Open replay"; in runs mode the page shows the folder and the command that opens it.
- **Security.** Bound to 127.0.0.1. Every POST needs `Content-Type: application/json`; an `Origin` header other
  than `http://127.0.0.1:<port>` or `http://localhost:<port>` is refused (403), so another web page cannot make the
  server run scenarios. `GET /api/scenario` reads only files under `scenarios/`. No output path comes from the client.

## Smoke: where the air comes from (`smoke_flow`)

| Value | Source of the air velocity |
|---|---|
| `aero` (default) | The realism layer's `Aero.velocity_at(points, t)`: the jets and the wind the physics uses |
| `jet` | A stand-alone field from the rotor thrusts (`viz/smoke.JetField`), see below |

`smoke_flow: aero` shows no smoke when there is no air model to carry it, and prints why:

- under `realism: ideal`;
- while `velocity_at` is zero below every thrusting rotor (the aero stub before the analytic jets were merged).

The `jet` field:

- Every rotor gets the Kiran, Ayanian and Breuer 2025 (arXiv 2507.09463) Crazyflie centreline law, u_c = U_i · 9.508 / (z/l + 6.0585). U_i = sqrt(T_r / (2ρA)) and l = 32.5 mm × k.
- Each jet has a Gaussian profile of half-width R_p + 0.094 z (round jet, Pope 2000).
- A module's four jets merge as a speed-weighted mean, which is Kiran's whole-drone law far downstream.
- Jets of different modules add by momentum flux (|u|² sums).
- There is no ground interaction: tracers below the floor are dropped.
- Level: L1 visual model.

Tracer settings:

| Field | Meaning |
|---|---|
| `smoke_rate` | Tracers per newton-second (lowered for all rotors alike when the budget is full) |
| `smoke_life` | Lifetime, s |
| `smoke_max` | Tracers in flight, live and in each replay frame |

Advection is RK2 at the drawing rate: `plume_rate` live, `replay_rate` in a replay.

## Live overlay (`plume`)

| Value | What it draws |
|---|---|
| `air` | Smoke and arrows. The default under `realism: full` with `gui: true` (`plume: auto`; bare `--plume` means air) |
| `forces` | Thrust and aero-force arrows only. The default under `realism: ideal` with a gui |
| `smoke` | Smoke only |
| `dw`, `gnd`, `drag`, `all` | The older isolines of equal force (`viz/plume.py`) |

How each backend draws it:

- **MuJoCo:** spheres and arrows in the viewer's user scene (up to `maxgeom`), a colour bar beside the modules and a key top left.
- **PyBullet:** debug points (no alpha, so faded tracers blend into the background), lines with arrowheads and labelled colour-bar swatches.

Redrawn `plume_rate` times per second of sim time (30 Hz).

## Files and format (`viz/export.py`)

`replay.bin` holds little-endian float32 frames at `replay_rate` (30 Hz by default; it must divide `freq`), back to back. The blocks of each frame are listed in `replay.json["frame"]["blocks"]` as `[name, offset, shape]`, in the layer order below. Format `modular_uav.replay/2`. All vectors are world frame (z up) unless the table says body.

| Layer | Block | Shape | Units and content | When present |
|---|---|---|---|---|
| `core` | `t` | (1,) | s, sim time | Always, when anything is recorded |
| | `pose` | (N, 7) | True pose: position m (body origin), quaternion x y z w (body → world) | |
| | `target` | (N, 3) | m, each module's current position setpoint | |
| `estimate` | `est` | (N, 7) | Onboard estimate (EKF), same layout as `pose` | `realism: full` |
| `rotors` | `thrust` | (N, 4) | N along each rotor axis (ideal: KF rpm² of the command) | Always |
| | `omega` | (N, 4) | krpm, actual rotor speed (realism: actuator state; ideal: the command, clipped at MAX_RPM) | |
| | `cmd` | (N, 4) | krpm, commanded rotor speed | |
| | `rotor_force` | (N, 4, 3) | N, each rotor's whole force on the body: thrust along the axis + H-force, drag and the other in-plane rotor loads (ideal: thrust along the axis) | |
| `forces` | `aero` | (N, 3) | N, the air's force beyond the isolated rotors (the orange arrow) | Always |
| | `total` | (N, 3) | N, total non-gravity force applied this step (realism: the realism wrench, bushing included; ideal: Σ `rotor_force` + `aero`) | |
| | `bushing` | (N, 3) | N, compliant-weld connector force on the module | `structure: compliant`, with welds |
| `smoke` | `smoke` | (S, 5) | Tracers x, y, z (m), air speed (m/s), age (s); NaN rows are empty slots, a row stays one tracer until its age drops | An air model (`realism: full`, or `smoke_flow: jet`) |
| `flow` | `flow_xz` | (48, 64, 2) | m/s, (u_x, u_z) on the vertical x-z plane through the assembly centroid, `[iz, ix]` at cell centres | Same as smoke |
| | `flow_origin` | (3,) | m, plane centre this frame: centroid x, y and the middle of the z range | |
| | `flow_ground` | (64, 64) | m/s, air speed on the plane z = 0.02 m, `[iy, ix]` centred on the centroid's x, y | |
| `welds` | `weld` | (W,) | mm, how far each welded pair sits from its slot offset; NaN before the snap | Runs with welds |
| `sensors` | `gyro` | (N, 3) | rad/s, body: the IMU output the estimator received | `realism: full` |
| | `acc` | (N, 3) | m/s², body specific force, same | |
| `power` | `vbat` | (N,) | V, battery terminal voltage | `realism: full` |
| | `current` | (N,) | A, battery current | |

Realism values are those of the last physics substep before the frame (`sim.realism.viz`): zeros for rotors and forces, NaN for sensors and power, before the first substep.

Flow slices come from the same air model as the smoke (`Aero.velocity_at` under `smoke_flow: aero`, else the stand-alone `JetField`), one vectorised call per slice per frame. Their extents are fixed at the first frame and stored in `replay.json["flow"]`: width = clip(4 r + 0.6, 1, 4) m with r the largest module distance from the centroid plus the arm; z from 0 to max(centroid z, highest planned target z) + 0.3 m; cell x = centroid x + (i + 0.5)/64 · width − width/2, likewise for z and the ground grid.

`replay.json` holds the manifest:

- the scenario and the key fields;
- module geometry: cage rods, rotors, prop radius, scale, weight;
- welds and missions;
- `layers`: `{name: {label, blocks, units: {block: unit}, note}}` for the layers recorded, and `layers_skipped`: `{name: why}` for those requested but not available (for example "realism: ideal has no IMU");
- `smoke` and `flow` settings (`flow`: nx, nz, ng, width_m, z0_m, z1_m, ground_z_m, speed_max);
- phase segments and events;
- the metric series of the plots, plus `vbat_min` (V) and `gyro_rms` (rad/s, over modules) when those layers exist.

`viz.export.read(folder)` parses a replay back into arrays, every block. The run prints one line at the end with the layers written, frames, size and the view command.

Size and cost on `scenarios/tetra/4.yaml` (MuJoCo, `realism: full`, 4 modules, 30 Hz, 13.1 s, measured 2026-11-28 in-process as time inside `Replay` over the rest of the run, on a loaded machine):

| Layers | Size | Rate | Overhead |
|---|---|---|---|
| all | 28.3 MB | 2.2 MB/s | 15 % |
| all but `flow` | 12.2 MB | 0.93 MB/s | 7 % |
| all but `smoke`, `flow` | 0.4 MB | 0.03 MB/s | 2 % |

`flow` (1.2 MB/s, 7168 air-velocity evaluations per frame) and `smoke` (0.9 MB/s at `smoke_max` 1500) dominate.

## Video and screenshots (`viz/video.py`)

- `replay_video` drives headless Chromium over the DevTools protocol (the `websockets` package; no Playwright needed). The binary comes from `$REPLAY_CHROMIUM`, else Playwright's cache, else `PATH`.
- The page opens with `?video=1`: controls hidden, the layer panel reduced to the legend of what is on, the orbit camera turning 7° per second of sim time. `REPLAY_CAM` picks another camera; `replay_show` the views (`layers=`, default: the viewer's start set).
- Each frame sets the clock with `window.replay.seek(t)`, captures `replay_video_size` (default 1920×1080 CSS pixels) times `replay_video_scale` (device scale factor; 2 gives a 3840×2160 frame with sharp lines and text, about 4× slower) and pipes it to ffmpeg: H.264, 30 fps, at `replay_video_speed`. `replay_video_panel: false` hides the plot column and the layer legend so the 3-D view fills the frame (viewer URL parameters `charts=0` and `panel=0`; `panel` now also applies in video mode).
- The browser can only reach 127.0.0.1.
- Speed: an 11 s, 4-module side-by-side replay takes about 40 s.
- `viz.video.screenshot(url, path)` takes one PNG; the URL carries the view (`layers=`, `plots=`, `t=`, `theme=`, ...).
- Video and screenshots render on SwiftShader (CPU), so they do not show the viewer's real-time speed; see "Loading and speed".

## Known limits

- The live overlay draws in the simulator windows but has not been checked by eye (both backends ran with it, without errors). A MuJoCo gui run ends with a segfault at viewer teardown, with or without the overlay; that comes from upstream, not from this code.
- Under `realism: ideal` the aero arrow is the regularised (or original) downwash at each module's centre, the force the simulator applies. Ground effect and drag are not included.
- A replay of a long, many-module run is large (see the size line above; the flow slices are the largest layer). Lower `replay_rate` or `smoke_max`, or leave out `flow` or `smoke`, if needed.
- The viewer holds every opened `.bin` in memory: two 150 MB runs side by side need about 300 MB in the browser tab.
- The vertical flow slice is one x-z plane through the centroid; in a layout whose rows straddle that plane (for example `box/rows`) it cuts between the jets and shows little. The ground slice and the smoke show those jets.
- Rotor-speed tint: the hover speed is estimated from the recorded thrust and speed (no kf in the manifest), so under `realism: full` it includes the inflow and ground-effect changes of thrust.
- Real-time speed was measured on one laptop iGPU (Intel Iris Xe); other GPUs not checked.
