# The pages in the browser

How the pages are built: the story, the videos, the gallery, a flight, Fly, Settings, Writing and References. How to use them is in [results.md](../results.md#the-pages). The same quantities can be seen live in the simulator's own window while a run flies ([below](#live-overlay-plume)).

All of this only watches. A flight is identical, bit for bit, with any choice of `layers`, because the smoke has a random stream of its own and the air is only read. With `layers: none` and `plume: off` nothing of this code runs.

| Part | Where |
|---|---|
| Recording a flight | `viz/export.py` |
| The server | `tasks/replay.py`, with `viz/gallery.py` (the list of runs), `viz/chosen.py` (those that come with the simulator), `viz/story.py`, `viz/exposures.py`, `viz/many.py`, `viz/packed.py` |
| Composing and flying a run | `viz/api.py`, `viz/hangar.py`, `viz/preview.py`, `viz/jobs.py`, `viz/match.py`, `config/ui.py`, `config/scenario_text.py` |
| The pages | `viz/replay/` |
| Videos and pictures | `viz/video.py` |
| Live | `viz/overlay.py`, `viz/plume.py`, `viz/live.py`, `viz/smoke.py` |

## What is recorded

`layers` picks it: `all` is the default, `none` writes nothing, a list records `core` and those layers, and a list of `-name` all but those. `python simulate.py --help layers` explains them. A run of `physics_benchmark` records nothing, because that would distort its timings, and the flights of a gate, scorecard or ablation record nothing unless `layers` is given to the study.

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --layers rotors,flow             # core and those
python simulate.py --scenario scenarios/tetra/4.yaml --layers -smoke,-flow            # all but those
```

### Files

`replay.bin` holds little-endian float32 frames at `replay_rate` (30 Hz by default; it must divide `freq`), back to back. `replay.json["frame"]["blocks"]` lists the blocks of a frame as `[name, offset, shape]`, in the order below. The format is called `modular_uav.replay/2`. Vectors are in the world frame (z up) unless the table says body. N is the number of modules.

| Layer | Block | Shape | Units and content | When present |
|---|---|---|---|---|
| `core` | `t` | (1,) | s, simulated time | Always, when anything is recorded |
| | `pose` | (N, 7) | True pose: position m, quaternion x y z w (body to world) | |
| | `target` | (N, 3) | m, where each module is sent | |
| `estimate` | `est` | (N, 7) | The onboard estimate, as `pose` | `sensing: onboard` |
| `rotors` | `thrust` | (N, 4) | N along each rotor axis | Always |
| | `omega` | (N, 4) | krpm, true rotor speed | |
| | `cmd` | (N, 4) | krpm, commanded rotor speed | |
| | `rotor_force` | (N, 4, 3) | N, the whole force of each rotor on the body: thrust, drag, imbalance | |
| `forces` | `aero` | (N, 3) | N, what the air does to a module beyond its rotors' thrust alone in still air (`StepResult.air_force`) | Always |
| | `total` | (N, 3) | N, everything that pushes on it but gravity | |
| | `bushing` | (N, 3) | N, from the joints to its neighbours | `structure: compliant` or `elastic`, with joints |
| `smoke` | `smoke` | (S, 5) | Tracers: x, y, z (m), air speed (m/s), age (s). A row is one tracer until its age drops; NaN rows are empty | The run has an air field, or `smoke_flow: jet` |
| `flow` | `flow_xz` | (48, 64, 2) | m/s, (u_x, u_z) on the vertical x-z plane through the centre of the structure, `[iz, ix]` at cell centres | As smoke |
| | `flow_origin` | (3,) | m, centre of that plane in this frame | |
| | `flow_ground` | (64, 64) | m/s, air speed 2 cm above the ground, `[iy, ix]` around the centre of the structure | |
| `welds` | `weld` | (W,) | mm, how far each docked pair sits from its slot offset; NaN before the snap | Runs with joints |
| `sensors` | `gyro` | (N, 3) | rad/s, body: what the estimator received | `sensing: onboard` |
| | `acc` | (N, 3) | m/s², body: specific force, same | |
| `power` | `vbat` | (N,) | V, battery voltage | `actuators: crazyflie` |
| | `current` | (N,) | A, battery current | |

Rotors, forces, sensors and power are those of the last physics step before the frame (`sim.result`, `physics/result.py`). Before the first step, rotors and forces are zero, and sensors and power are NaN.

The flow slices come from the same air as the smoke, one call per slice and frame. Their size is fixed at the first frame and stands in `replay.json["flow"]`: clip(4 r + 0.6, 1, 4) m wide, with r the largest distance of a module from the centre plus its arm, and up to 0.3 m above the highest target.

`replay.json` also holds the scenario and its main settings, the geometry and weight of every module, joints and missions, the layers with their units and those that were asked for but not available (`layers_skipped`, with the reason), phases with what ended each, events, and a few curves. `viz.export.read(folder)` reads a recording back into arrays.

**Size.** `scenarios/tetra/4.yaml` (4 modules, 13 s) takes 28 MB with every layer, 12 MB without `flow` and 0.4 MB without `flow` and `smoke`. Recording everything adds about 15 % to the computing time of such a flight, and 2 % without the two. For a long run of many modules, lower `replay_rate` or `smoke_max`, or leave those two out.

### Many flights

`task: batch` records its first `batch_record` flights in `flights.json` and `flights.bin` (`viz/many.py`): at 20 pictures a second the poses as 16-bit numbers with the mean rotor speed of each module, and four measurements of the whole structure.

## The server

`task: replay` serves on `http://127.0.0.1:8765/` (`replay_port`) until Ctrl-C.

- **One run or many.** When every `replay_dir` is a run (a folder with `replay.json` and `replay.bin`) with no other run below it, the flight page opens on those runs. Otherwise the folders are searched for runs at any depth, without hidden folders, and the pages show the story and the gallery. The code calls this the gallery mode.
- **Offline.** three.js, KaTeX and the fonts lie in `viz/replay/vendor/` (versions and licences in its README). Only a video that is played comes from elsewhere, from YouTube.
- **Ids.** A run's id is its folder relative to the `replay_dir`. With several `replay_dir`s it starts with the number of its folder (`0/tetra/full`). Runs from the Fly page have ids `@simulate/<run folder>` when no `replay_dir` contains them, and the flights that come with the simulator `@gallery/<name>`.
- **Cost.** The list of runs reads manifests and summaries, never a `.bin`, and keeps an entry until its files change: 170 runs took 0.49 s at first and 16 ms afterwards.
- **Security.** The server listens on this computer only. Every POST needs `Content-Type: application/json`, and an `Origin` header must be the server's own, so another web page cannot make it fly scenarios. `GET /api/scenario` reads only files under `scenarios/`, and no output path comes from the browser.

| Address | Answer |
|---|---|
| `GET /gallery.json` | Every run, the flights that come with the simulator, and the story |
| `GET /runs.json?r=<id>` | Where the named runs lie |
| `GET /g/<id>/<file>` | `replay.json`, `replay.bin`, `summary.json`, `scenario.yaml` |
| `GET /g/<id>/exposures.json` | At most 121 poses per module at equal steps in time, for the picture of a flight |
| `GET /api/fields`, `GET /api/references` | The settings, and the cited works with the settings that use them |
| `GET /api/scenarios`, `GET /api/scenario?path=` | The library with an outline and the settings of every structure, and one file of it |
| `GET /api/experiments`, `POST /api/experiment/save` | The menu of experiments, and a new one |
| `GET /api/drones`, `GET /api/drone?name=`, `GET /api/parts` | The drones, what is known about one, and the parts to build one from |
| `POST /api/drone/check`, `/save`, `/test` | A drone from parts, numbers or a file: what it could do, as a file in `my_drones/`, and its test flights |
| `GET /api/start` | The run that the Fly page begins with, and its plan |
| `GET /api/run-scenario?id=` | The scenario of a run and what it takes to repeat it |
| `POST /api/parse`, `POST /api/yaml` | YAML text to settings, and back |
| `POST /api/preview` | The plan of a flight as keyframes, or why it cannot be built |
| `POST /api/match` | A saved run that flew exactly this and still holds |
| `POST /api/run` | Fly it, or name the saved run (`force` flies anyway; `times` and `vary` make ghosts of it; `batch` flies one of many again) |
| `GET /api/jobs`, `POST /api/jobs/<id>/cancel` | Runs that were started here |
| `POST /api/runs/delete` | Moves a run to `.trash/` in its folder; never a served folder itself, never a running one |

## As a website

```bash
python -m modular_uav.viz.online build/site              # needs Chromium, for the picture of the Fly page
python -m http.server 8790 --directory build/site
```

This asks the server for everything the pages need and writes the answers as files, about 150 MB. They hold the flights that come with the simulator and nothing of one's own. The Fly page needs a physics engine, so `replay/online.html` stands in its place and says how to get the simulator. `<html data-online>` tells the pages that no server answers (`ONLINE` in `shared.js`). `gallery.html` is then the window around the pages, and `gallery.page.html` the page in it. The recordings are gzip files that the browser unpacks. `.github/workflows/website.yml` puts all this on GitHub Pages with every release.

## One look

The pages are plain HTML, CSS and JavaScript modules without a build step:

| File in `viz/replay/` | Holds |
|---|---|
| `theme.css` | Every colour, size and spacing token, both themes, and the shared parts |
| `shell.html` | The window around the pages: it shows the next page when it is whole, and keeps the sound and the history |
| `shared.js` | The bar, the theme switch, names and numbers, copy and save, the small notes (`data-note`), the Repeat sheet |
| `exposures.js` | A flight as one picture |
| `sound.js`, `sounds/` | Effects, and the hum of the rotors |
| `dropdown.js` | The list of every `<select>`. A page writes a plain one and hears its `change`; for a finger the browser's own list opens |
| `story.*`, `gallery.*`, `lists.css` | The story and the gallery |
| `gallery/` | The flights that come with the simulator, packed, one folder each. A run on the cluster leaves them out |
| `videos.*`, `videos/` | The Videos page. `videos.json` has the texts, the chapters and the address of each video; a test compares it with the links in the documents |
| `index.html`, `app.js`, `viewer.css` | The flight page: panels, time axis, keyboard, address |
| `state.js`, `scene.js`, `measures.js`, `tracks.js` | Its state and how a recording is read; the 3-D view; what can be measured; one measurement as a row |
| `many.*` | Many flights of one scenario in one picture |
| `simulate.*`, `panels.js`, `settings.js` | The Fly page: its steps, the time axis and the launch; what the two panels are drawn with; every setting and its rules |
| `simulate-drone.js`, `drone-facts.js`, `new-drone.js` | Its first step: the sheet of a drone, and a new one |
| `simulate-experiment.js`, `simulate-ghosts.js`, `waypoints.js`, `simulate-scene.js` | Its experiments, how many fly and what makes them differ, the points of a path, and the plan in 3-D |
| `settings.html`, `fields.js` | The Settings page |
| `references.*` | The References page, from `docs/references.md`. A source that names a work by author and year, or by its DOI, becomes a link to it |
| `lookup.*` | What Settings and References share: the index, the search, the addresses |
| `writing.*`, `writing/` | The Writing page. `writing.json` lists the works |

The look is black, white and one red. Red only ever means failure. The other colours belong to a measurement or to a block of the mission (`--sky`, `--amber`, ...), and a thing keeps its colour on every page. The 3-D views read their colours from the same tokens, so a new colour goes into `theme.css` and nowhere else.

**Size.** The interface scales with the window: the root font goes from 90 % on a low laptop window to 125 % on a large one. Lengths of 4 px and more are in rem, or use `unit()` in the scripts.

**Rules.** `tests/test_pages.py` holds these in a real browser: the main tasks work, also with the keyboard alone, every control has a name, the bar stays in sight, no page scrolls sideways at 390 px, nothing fails to load. When the look changes, check in both themes as well: contrast of 4.5:1 for text, targets of at least 24 px, a visible focus, 200 % zoom, and no motion under `prefers-reduced-motion`.

**The exposure** (`exposures.js`). One WebGL context draws every picture: the structure at equal steps in time, seen from the side, moved to the right with time, and lines in between. The steps stand as close as the structure is wide. The story and the gallery draw a picture when it comes near the window. The flight page makes it from the frames it has loaded, and the Fly page from the plan. `Exposure.at(t)` lights one moment and dims the rest. A circle in the story is drawn where it was flown instead (`lap`).

**Sound** (`sound.js`). The effects are short files. The hum is made in the browser: up to twelve rotors, spread over the structure, each a tone at its recorded speed (`omega`) with the harmonics of a two-blade propeller, and a hiss that grows with the cube of the speed. The balance follows a public-domain recording of a mini quadcopter (freesound 383904). The camera's distance sets the loudness and its side the direction, and slow motion lowers the pitch. The effects of a flight come from its events: `SNAP`, `FAILURE`, `BREAK`, and the end of `LAND`.

**From page to page** (`shell.html`). Whatever page a window asks for, the server gives it this small one, which shows the page in a frame. When a link is followed, the next page is drawn under the one on the screen and takes its place when it is whole: its `data-state` is no longer `loading`, and its fonts and the images in sight are there. So nothing flashes or fills up piece by piece. After 1.5 s it is shown as it is, and says itself how far it is. The shell also holds the one audio context that all pages use, because a browser lets only a page sound that was clicked, and a flight opened from the story would be silent. The history belongs to it as well: a script opens another page with `visit()` (`shared.js`), never with `location`. Without it are a page inside somebody else's (`Sec-Fetch-Dest` says which it is) and a video (`?video=1`).

## The story and the gallery

- **The flights that come with the simulator** (`viz/chosen.py`) are at most 24. Each has what flies, a scenario and what is asked of it, and the reason why it is there, for whoever changes the list. Another one has to show something that none of them shows yet: another outcome, another kind of machine, or the same flight with one cause removed. After a change of the list, of the physics or of a drone, `python -m modular_uav.viz.chosen` says which are missing or flown with older code, and `python -m modular_uav.viz.chosen fly` flies those and packs them into `viz/replay/gallery/<name>/`. Then read what the story says about them. Nothing in there tells of the computer that flew them, and `tests/test_gallery.py` checks that.
- **Packed** (`viz/packed.py`), a recording has `replay.xz` instead of `replay.bin`: numbers as whole steps, only their change from picture to picture, compressed with xz. A flight of 75 MB takes 3 MB, and is back in a third of a second. The server unpacks it when a page asks for `replay.bin`.
- **The story** (`viz/story.py`) tells some of these flights in chapters, by their names. So its words are about that very recording, whatever else was flown here. `[words](12.5)` in a text opens that second of the flight, `[^name]` is a footnote from `SOURCES`, and `show` holds the views, the measurements and the camera that the flight opens with.
- **Names** come from the settings a run flew with, never from the name of its scenario file (`what_flew`, `what_it_did`, `notes` in `viz/gallery.py`).
- **Results** come from `summary.json`: passed means exit code 0 and every check true. `how_it_ended` puts it into a phrase, by the reason why the flight was given up, else by the first check that failed.
- **The address** of the gallery keeps the search: `q=`, `show=held|failed|many`, and `pick=<id>` to start a comparison.
- **Repeat.** The command is built from what the run recorded (`results.command`): the scenario file and the flags it was given. If that file has changed since, or lies outside the library, the command runs the saved settings instead, and the sheet offers them as a file.

## The flight page

### Address

The view is in the address, so a link reproduces it. Changes of the views and the measurements rewrite it in place. "Copy link" adds the moment, the camera and the module in focus.

| Parameter | Effect |
|---|---|
| `r=<id>` (twice for two) | In the gallery mode: the runs to open. `run=1` shows only one of the runs that were named on the command line |
| `layers=bodies,slice,thrust` | Views on. The name of a layer turns on all its views (`layers=flow`), `-name` turns one off, `default` is the usual set, `all` everything recorded (`layers=all,-smoke`) |
| `plots=height,tilt,rotor` | The measurements, by their names in the [table below](#measurements). Without it: `height,error,rotor,air` |
| `focus=3`, `focus=3,5` | Measure these modules alone. `failing`, `working`: those that fail, and the others; `s1`: the second of several structures. With two runs, one `focus` for each, in their order; a single one counts for both |
| `stats=mean,half` | How the modules are summed up, by the names below. Without it: `auto` |
| `t=6.5`, `play=1`, `speed=2` | The moment, playing, and how fast |
| `cam=follow\|orbit\|side\|top\|tour` | The camera. `tour` needs several structures |
| `theme=dark\|light` | Without it: the last choice, else light |
| `panel=0\|1`, `charts=0` | Both side panels closed or open; without the measurements |

### Views

The panel is the same for every run. A view that this run did not record keeps its place, struck through, and a note says so.

| View (`layers=`) | From | Meaning | Scale |
|---|---|---|---|
| `bodies` | `core` | True pose of every module, interpolated between frames | |
| `target` | `core` | Small diamond: where a module is sent | |
| `est` | `estimate` | Dashed cage: where a module thinks it is | Its error is drawn 10 times larger, because real errors are millimetres |
| `thrust` | `rotors` | Blue arrow on each rotor: thrust. The cross-tick marks hover | `arrow_length` (6 cm) in hover, × the drone's size compared with a Crazyflie |
| `speed` | `rotors` | Colour of the rotor disk: speed over the module's hover speed | Grey in hover. Cold colours below it, one for every 20 %; warm ones above it, one for every fifth of what the motor still has. Hover speed is estimated from the recorded thrust and speed |
| `rforce` | `rotors` | Gold arrow: the whole force of a rotor | As thrust; the part across the axis is drawn 10 times larger |
| `air` | `forces` | Orange arrow from the centre: what the air adds to the module's own rotors | `aero_arrow_length` (10 cm) per 10 % of the weight, × the same size |
| `total` | `forces` | Ink arrow: everything that pushes on the module but gravity | As thrust: 24 cm in hover |
| `weld` | `forces` | Plum arrow: the force of the joints | As thrust |
| `slice` | `flow` | Air speed on the vertical plane through the centre | From 0 to the top of the legend; still air is clear |
| `ground` | `flow` | Air speed 2 cm above the ground | The same |
| `arrows` | `flow` | Direction of the air on the vertical slice | Length grows with speed up to half the top of the legend |
| `smoke` | `smoke` | Tracers from each rotor disk. A streak is the path of the last 1/30 s | Colour as the slices |
| `strain` | `welds` | Colour of the cages, and a line between docked modules: how far a pair sits from its slot offset | Grey to plum; the top is the run's 98th percentile, so the snap does not set the scale |
| `sensors`, `power` | the same | Turn on the measurements of the motion sensor and the battery | |

Force arrows are cut at 0.6 m. Two runs share one scale for air speed and one for strain. In a layout whose rows straddle the vertical plane, such as `box/rows`, the slice runs between the jets and shows little; the ground slice and the smoke show them.

### Camera

It follows the middle of the box around the modules, and stands as far away as it must to have all of them in the free part of the view at the typical moment of the mission. When the modules stand further apart than that, it backs off, at most 12 times. A module that is thrown out, faster than 8 m/s, leaves the picture. A view moved by hand keeps its distance until a camera is chosen. The tour depends on the time of the flight alone, so a moment always looks the same: all structures, then each one from its take-off to that of the next (or for an equal time, when they fly together), then all again.

### Measurements

Everything is computed from `replay.bin` in `measures.js`, once per run and choice, so old and new recordings are measured the same way. A new measurement is one entry of `PANELS`, with its colour and its place in the menu (`FAMILIES`). An error is on a logarithmic axis until `log` switches it: whole decades, at most four, and values below 0.001 of the unit sit on the floor.

| Measurement (`plots=`) | What it is, for one module | Automatic | Needs |
|---|---|---|---|
| Height, m (`height`) | Above the ground | The centre of mass of each structure; dashed, where it is sent | `core` |
| Speed, m/s (`speed`) | Of its centre | The structure, the fastest of several | `core` |
| Tilt, ° (`tilt`) | Between its axis and the vertical | Largest; mean, dashed | `core` |
| Off target, cm (`error`, log) | From its own setpoint | The structure, the worst of several; the vertical part, dashed | `core` |
| Estimate error, cm (`esterr`, log) | From its estimate to its true place | Largest; speed × delay of that module, dashed | `estimate` |
| Rotor speed, krpm (`rotor`) | Of each of its four rotors | Mean and full range; mean command, dashed; the limit, dotted | `rotors` |
| Thrust, % of weight (`thrust`) | Its four rotors over its weight | Mean and full range | `rotors` |
| Battery, V (`vbat`) | Voltage | Smallest; mean, dashed | `power` |
| Battery current, A (`current`) | Drawn from its battery | Largest; mean, dashed | `power` |
| Push of the air, % of weight (`air`) | Force of the air on it | Largest; mean, dashed | `forces` |
| Joint strain, mm (`strain`) | Of each of its joints | Largest; mean, dashed | `welds` |
| Turning rate, rad/s (`gyro`) | As its motion sensor reports it | Largest; mean, dashed | `sensors` |
| Acceleration, m/s² (`acc`) | As its motion sensor reports it, about 9.81 in hover | Largest; mean, dashed | `sensors` |

| `stats=` | |
|---|---|
| `auto` | What suits the measurement, as in the table above |
| `whole` | One body: the centre of mass, the summed thrust and force over the summed weight, the summed current; the mean where there is no such thing |
| `mean`, `median`, `max`, `min`, `sum`, `rms`, `std` | Mean, median, largest, smallest, total, root mean square, standard deviation |
| `mode` | The most common value: the middle of the densest half, taken again and again |
| `half`, `range` | A band: the middle half with the median, or from the smallest to the largest with the mean |
| `each` | One thin line for every module |

Why the estimate error follows the speed is in [results.md](../results.md#why-the-estimate-error-goes-down).

### Loading and speed

A `.bin` is streamed once into one buffer and never copied; every view reads it in place. Per frame, nothing is allocated. Rotor disks, ticks and each kind of arrow are one instanced mesh per run, and each module's body is one merged mesh. An 8 × 8 grid with every layer on ran at 60 frames per second on the laptop's own graphics (Intel Iris Xe, 1440 × 900): 0.3 ms to update the scene and 1.4 ms for the render call. `window.replay.bench(frames)` repeats that measurement in any browser. Two runs of 150 MB each take about 300 MB in the browser.

## Many flights in one picture (`many.html`)

- **Every flight has a colour, and all are ghosts.** The lines are counted first, into a picture of their own, and this count is laid over the page on a soft scale: on paper it takes light away, on black it gives light. So one ghost can be seen, and two hundred on top of each other are not a blob.
- **Which are drawn.** 32 at first. *Spread* takes the seeds in the order of the golden ratio, so one more flight never moves the others. *Typical* and *unusual* go by the distance from the median flight in each measurement, in widths of the middle half; *best* and *worst* by the largest error.
- **The camera** follows the middle of the drawn flights along a path that is smoothed beforehand, so it does not shake when one of them leaves.
- **Open it alone.** The recording holds only poses, the mean rotor speed and four measurements. So the page flies the picked seed again (`POST /api/run` with `batch`) and opens the full recording, which stays in the folder of the batch.
- **A setting that changes** (`vary` in `flights.json`, from `config/vary.py`) names the flights instead of their seeds. `errors` holds how far each was off in the hover, on the circle or the path and at the end, and `limits` what each may be; the plot shows the one that comes closest to its limit.
- **The address** keeps the choice: `pick=34,51` (seeds, or places in the row when a setting changes), `which=held|failed|<reason>`, `n=32`, `by=even|random|typical|unusual|best|worst`, `colour=own|end|off|tilt|over`, `drawn=cages,drones,paths`, `ghosts=0..100`, `t`, `speed`, `cam`, `play`.

Each kind of cage is one instanced draw of lines. Its vertex shader blends between two pictures of the recording, which go to the graphics card as they are in the file.

## The Fly page (`simulate.html`)

- **Six steps** (`STEPS` in `simulate.js`) are the only navigation. A step changes the two panels and nothing else. `?step=` opens one, `?s=` a scenario, `?run=` the settings of a recorded run.
- **What flies** has three layers, put together by `compose()`: the structure's settings, the experiment's over them, and what the user changed on top. Under them lies what is *usual*: the drone's own number, what follows from its size, or the default. `scenario_text.write` leaves out only what is usual.
- **The settings** come from the registry (`config/ui.py`), each with a control, or a reason in `HIDDEN` or `HIDDEN_GROUPS`, and show while their own rule holds (`config/rules.py`). The last step makes every control once, and the others borrow the ones they show.
- **The YAML text is the source of truth.** The simulator's own loader reads it. An experiment is written out, so that each of its settings can be changed.
- **The plan** is built by `dock/world.missions()`, the code that a run uses, without a step of physics. Times assume that every phase succeeds. `BLOCKS` in `simulate.js` says which settings each block of the mission holds.
- **The first picture is the whole page.** The server writes the lists into it (`data-from`), and the browser keeps the last run. Only the 3-D view and the picture of the flight fade in, into places that have their size.
- **Flying** (`viz/jobs.py`) starts `simulate.py` on the settings, with every window off, in `<simulate_dir>/<name>/`. `stdout.log` there starts with the command. Cancel ends the whole process group, and so does stopping the server.

## Smoke and air

`smoke_flow` says where the air comes from:

| Value | Source of the air velocity |
|---|---|
| `aero` (default) | `sim.velocity_at(points)`: the jets, the wind or the simulated flow that the physics uses. Under `realism: ideal` there is no such field, so there is no smoke, and the run says so |
| `jet` | A stand-alone field from the rotor thrusts (`viz/smoke.JetField`), for pictures only |

`JetField` gives every rotor the centreline speed that Kiran, Ayanian and Breuer 2025 measured below a Crazyflie, with a Gaussian profile that widens like a round jet. The four jets of a module merge as a mean weighted by speed, and jets of different modules add by momentum.

Tracers start at random points of each rotor disk, at a rate that follows its thrust, and move with the air (second-order Runge–Kutta, at `plume_rate` live and `replay_rate` in a recording). `smoke_rate` is how many per newton-second, `smoke_life` how long each lives, and `smoke_max` how many there can be.

## Live overlay (`plume`)

| Value | What it draws |
|---|---|
| `air` | Smoke and arrows. The default with `--gui` when the run has an air field |
| `forces` | Arrows of thrust and air force only. The default with `--gui` under `realism: ideal` |
| `smoke` | Smoke only |
| `dw`, `gnd`, `drag`, `all` | Lines of equal force of the fitted air models ([dock.md](dock.md#isolines-of-the-fitted-air-plume)) |

MuJoCo draws spheres and arrows into the viewer's user scene, with a colour bar beside the modules and a key at the top left. PyBullet draws points and lines that cannot be transparent, so faded tracers blend into the background. Isaac Sim has no window here. The overlay redraws `plume_rate` (30) times per simulated second.

## Videos and pictures (`viz/video.py`)

```bash
python simulate.py --task replay --replay_dir results/runs/tetra-4/mujoco-full --replay_video results/full.mp4 --replay_show bodies,slice,arrows,thrust
python simulate.py --task replay --replay_dir results/runs/tetra-4/mujoco-full --replay_video results/full_4k.mp4 --replay_video_scale 2 --replay_video_panel false
```

- It drives a Chromium without a window over its DevTools protocol (package `websockets`) and pipes every frame to `ffmpeg` (H.264, 30 frames per second). The browser comes from `REPLAY_CHROMIUM`, else from Playwright's cache, else from `PATH`. It can only reach this computer.
- The page opens with `?video=1`: no controls, the left panel as a legend, no sound, and the orbit camera turning 7° per simulated second. The environment variable `REPLAY_CAM` picks another camera, and `replay_show` the views.
- `replay_video_size` is the size of the page, `replay_video_scale` how many pixels each of its points gets (2 gives 3840 × 2160, about four times slower), and `replay_video_panel: false` lets the picture fill the frame.
- `viz.video.screenshot(url, path)` takes one PNG; the address carries the view.
- It renders on the processor, about 0.2 s per frame, so a video says nothing about the speed of the page.
