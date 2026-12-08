# Scenarios

A scenario is a YAML file of settings. You run one with `--scenario FILE`. Every scenario file starts with a comment that says what it runs and how.

## The families

Docking scenarios follow one pattern: one file per layout, `scenarios/<cage>/<layout>.yaml`, for example `scenarios/box/3x3.yaml`. The first line of each file says what makes that layout different from the others.

| Cage | Layouts |
|---|---|
| `box` | `pair`, `3x3`, `diamond`, `rows` |
| `tetra` | `4`, `10`, `recursive` |
| `triangle` | `edge3`, `edge6`, `face4`, `face6` |
| `hex` | `pair`, `7` |
| `dodeca` | `quad`, `hexa`, `hexa6dof`, `tetraquad`, `tetradeca`, `tetrahexadeca` (the six Dodecacopter configurations of Garanger et al. 2026) |
| `tiling` | `rhombitri`, `kagome`, `snub`, `elongated`, `octagons`, `dodecagons` (mixed polygon cages, drones sized to fit each tile) |

Every layout file flies the plain mission (dock, hover, land). Two switches add a segment, and the file already holds sensible values for them:

- `--failure true`: after the hover, some modules drop to half thrust for 0.5 s; the assembly recovers and lands. `fail_modules` in the file says which.
- `--circle true`: after the hover, fly two laps of a 1 m circle, then land. `radius`, `laps` and `lap_t` set the circle.

The two switches are independent, so `--circle true --failure true` does both. Before 2026-12-08 each layout was a folder with `base.yaml`, `fail.yaml` and `circle.yaml`; those old paths still work and print what they map to (for example `scenarios/box/3x3/fail.yaml` is `scenarios/box/3x3.yaml` with `failure: true`).

Other folders:

| Folder | What it holds |
|---|---|
| `hover/` | One module hovering on the simulator's stock controller: `box.yaml`, `tetra.yaml`, and `none.yaml` (a bare drone) |
| `world/` | Several scenarios in one simulation: `paper.yaml` (the six Dodecacopter configurations, 46 modules), `zoo.yaml` (one assembly of every cage, 51 modules) |
| `realism/` | Realism checks: gate, scorecard, ablation and the single-effect experiments ([experiments.md](experiments.md)) |
| `studies/` | Controller and scaling studies ([experiments.md](experiments.md)) |
| `physics/` | Opt-in elastic cages and local flow simulation (experimental, slow) |
| `showcase/` | Runs that fail on purpose, one cause each (no positioning, controller choices, elastic cages, aerodynamics off, the upstream downwash): the failure sections of the gallery. The gate leaves them out. Re-record one with `python simulate.py --scenario scenarios/showcase/<name>.yaml --sim <sim> --output_folder results/gallery/showcase/runs/<sim>/<name> --summary_json results/gallery/showcase/runs/<sim>/<name>/summary.json` |

## Which one to pick

- To check that things work: `box/pair.yaml` (2 modules, about a minute).
- To see a real assembly: `box/3x3.yaml` or `tetra/4.yaml`.
- To see failure recovery: any layout file with `--failure true`.
- To see everything at once: `world/zoo.yaml --gui`. It is large and slow.

Larger scenarios take longer. A 46-module world file takes much longer than a pair.

## Change a setting

Every setting is a field. A field has the same name in a YAML file and as a flag: `size: 4` in a file is `--size 4` on the command line. A flag beats the file, and the file beats the default.

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --size 4         # 4 x 4 instead of 3 x 3
python simulate.py --scenario scenarios/box/3x3.yaml --sim mujoco     # MuJoCo instead of PyBullet
python simulate.py --scenario scenarios/box/3x3.yaml --circle         # add the circle after the hover
python simulate.py --scenario scenarios/tetra/10.yaml --circle true --radius 1.5  # m, circle radius
python simulate.py --scenario scenarios/box/3x3.yaml --sim both       # run both simulators and compare
```

Lists take commas: `--rows 2,1,2`.

To save your own scenario, copy the closest file, change the fields, and keep the comment at the top up to date.

## Find a field

| You want | Use |
|---|---|
| The common flags | `python simulate.py -h` |
| Every field, explained | `python simulate.py --help all` |
| Fields about one topic | `python simulate.py --help WORD`, for example `--help circle` or `--help battery` |
| One group of fields | `python simulate.py --help GROUP`, for example `--help realism` |
| The settings a run would use, without running it | `python simulate.py --scenario FILE --print_config` |
| A searchable page | [docs/fields.html](fields.html) in a browser |
| Every field at its default, as YAML | `scenarios/master.yaml` (one shorter file per cage: `scenarios/<cage>/master.yaml`) |

`--print_config` is the quickest way to check that a flag did what you meant: add it to the command, read the merged settings, then drop it to run.

## Select failing modules

Enable the failure segment with `failure: true`. For example, in a 3 × 3 box, `fail_modules: [0, 3, 6]` selects the left column. IDs start at zero and follow the printed layout map. `edge` selects the −x edge of the bottom layer and `[]` selects none. In the Simulate page, choose **Pick in preview** and click the docked modules, or use the module ID list with the keyboard. For a world made of included scenarios, edit the selection in each included file.

Next: [realism.md](realism.md).
