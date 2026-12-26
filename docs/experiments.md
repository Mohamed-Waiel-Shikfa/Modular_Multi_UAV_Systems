# Experiments

Some scenario files do not fly one mission. They run many flights in parallel and write a report. You start them the same way, with `--scenario`.

They reuse every saved flight that [still holds](results.md#does-a-saved-result-still-hold), so a second run after a small change is much faster than the first. They use every processor core they can without running out of memory. To leave cores free, cap the number of flights at a time with `--ensemble_workers 4`.

Before the first flight they work out how long they would take. Above ten minutes they stop and say so. Then either raise the limit with `--ensemble_limit 90` (minutes), or send the whole study to a cluster with `--cluster true` ([cluster.md](cluster.md)). [reproduce.md](reproduce.md) says how long each study took.

## How often does it work?

Video: [Experiments](https://youtu.be/CnCsbp2OKHQ) (1:45)

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --task batch --batch_flights 1000
```

One scenario with a thousand seeds, all at once. It prints the share that passes with its 95 % range, the errors, and why the others failed. It is made for an NVIDIA graphics card and also runs, much more slowly, on a processor ([how it works, and how fast](dev/batch.md)). Three seeds tell you whether a design can work; a share of 99 % needs hundreds.

## How much can it take?

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --task batch --batch_flights 24 --batch_vary wind_sigma --batch_values 0 0.8 --batch_chance false
```

The same flights at once, but here one setting changes from each to the next. `--batch_vary` names it, and `--batch_values` says how far it goes: two numbers are the ends of the way, and words or more than two numbers are flown one by one. With `--batch_chance false` the noise, the gusts and the modules are the same in all of them, so nothing but the setting makes a difference. With chance, every flight also draws its own.

The answer is one line, here `it holds with wind_sigma below 0.33 m/s`. The Fly page asks the same questions with a few clicks: the ghosts, beside the Fly button and in the Experiment step. It shows all flights [in one picture](results.md#many-flights-in-one-picture), coloured by the setting.

Nine boxes that dock, hover and land, one setting at a time, 24 flights each on MuJoCo with version 2.0.0:

| Setting | Usual value | It holds |
|---|---|---|
| Strength of the drafts, `wind_sigma` | 0.1 m/s | up to 0.33 m/s |
| Weight of each drone, `drone_mass` | 27 g | up to 45 g |
| Time a motor needs to speed up, `motor_tau_rise` | 72 ms | up to 0.20 s |
| Strength of the jets, `jet_gain` | 1 | up to 1.6 |
| Difference in weight between the modules, `spread_mass` | 2 % | up to 20 % |
| Delay of the cameras, `mocap_latency` | 17 ms | up to 44 ms |
| Time to close in, `close_t` | 4 s | from 0.4 s |
| Reach of the latches, `snap_gap` | 3 cm | from 1.8 cm |
| Speed of the attitude control, `att_wn_rp` | 20 rad/s | from 13 to 32 rad/s |
| Charge of the battery at take-off, `battery_soc0` | 100 % | from 4 % |
| Thrust that three failing modules keep for half a second, `outage` | 50 % | from 24 % |
| Time for which they give only half of it, `outage_t` | 0.5 s | up to 1.9 s |
| Time for a lap of 2 m across, `lap_t` | 10 s | from 5.5 s |

Every row is one draw of noise and gusts, so another seed moves these limits a little. They are those of this structure, and one setting at a time says nothing about two together.

## Engines and seeds

The gate and the scorecard run every experiment on every engine (`engines`) with three random seeds (`seeds`). Do the same with your own experiments (`--seed 0`, `1` and `2`). A result seen on one engine or one seed may be an accident of that engine or that seed.

- **Engines.** MuJoCo, PyBullet and Isaac Sim. The reports use the ones installed on this computer and list the others as "not run", never as passed.
- **Seeds.** They drive the noise, the wind and the spread between units under `realism: full`. Under `realism: ideal` nothing is random, so one seed is enough.
- **Reporting.** Give the number of passes out of all runs, and the mean and range over the seeds. When engines or seeds disagree, report that as a result. `gate.md` and `scorecard.md` list every such case.

To look at one flight only, set the seed yourself: `--seed 7` flies that seed and no other.

## Test bench

Is this version of the simulator better than the last?

```bash
python simulate.py --scenario scenarios/realism/testbench.yaml
```

It runs the scorecard and the gate, the gate a second time under ideal physics, and compares the result with the last accepted version, seed by seed. `results/testbench-full/testbench.md` says what got worse, what got better, and which errors moved. The same seed draws the same noise, so a difference comes from the change and not from luck. The run fails if anything got worse: a measurement that left its band, a flight that passes with fewer seeds, or one that now ends in "not a number", even if it never passed. Flights that fail as before but for another reason are listed.

The accepted version is one file in the repository, `docs/dev/realism/accepted.json`. When the new numbers are the ones you want, make them the accepted ones, draw the figures of the README again from that file, and commit both with your change:

```bash
python simulate.py --scenario scenarios/realism/testbench.yaml --testbench_accept true
python -m modular_uav.evidence.readme_figures
```

A part of it, while you work (only what both versions ran is compared):

```bash
python simulate.py --scenario scenarios/realism/testbench.yaml --engines mujoco --gate_scenarios "scenarios/tetra/*.yaml"
```

This tests the simulator. It does not compare ways of assembling a structure.

## Gate

Does every scenario still fly?

```bash
python simulate.py --scenario scenarios/realism/gate.yaml
```

It flies each of the 26 layout files three times (plain, `--circle true`, `--failure true`), the two `world/` files and the three `hover/` files: 83 scenarios. With three engines and three seeds that is 747 flights, and 249 under `realism: ideal`, where one seed is enough. It exits with 0 only if every flight that was made passes. Under `realism: full` some structures do not ([which, and how often](reproduce.md#results)).

The report is in `results/gate-full/`: `gate.md` (passes, disagreements, and numbers with their range), `gate.json` and `cpu.json`. Each flight has a folder of its own in `results/runs/`.

A smaller gate:

```bash
python simulate.py --scenario scenarios/realism/gate.yaml --engines mujoco --seeds 0
python simulate.py --scenario scenarios/realism/gate.yaml --gate_scenarios "scenarios/tetra/*.yaml"
```

## Scorecard

Does each part match the real drone?

```bash
python simulate.py --scenario scenarios/realism/scorecard.yaml
python simulate.py --scenario scenarios/realism/scorecard.yaml --scorecard_only motor_step tracking_rmse
```

Each entry reproduces a published measurement of the Crazyflie in simulation (motor step, battery sag, sensor noise, two drones stacked, ground effect, drag, tracking error, ...) and checks it against the published range. It also runs once with all noise off, to separate physics from noise. The report is in `results/scorecard-full/`: `scorecard.md`, `scorecard.json`, `scorecard.png` and one figure per entry.

The other files in `scenarios/realism/` (`stacked_pair`, `offset_pair`, `ground_sweep`, `motor_step`, `imu_static`, `battery_hover`, `hover_jitter`) belong to single entries. The comment at the top of each says what it reproduces, and what you see when you fly it alone.

## Recorded flights

How far does the simulator drift from a real drone, when both get the same rotor speeds?

```bash
python simulate.py --scenario scenarios/realism/real_flights.yaml
```

The first run downloads the recordings. [real-flights.md](dev/realism/real-flights.md) has the method and the results.

## Ablation

Which effect changes a flight the most?

```bash
python simulate.py --scenario scenarios/realism/ablation.yaml
python simulate.py --scenario scenarios/realism/ablation.yaml --ablation_seeds 3   # quicker
```

It turns each effect off one at a time from `full`, and on one at a time from a full run with every effect off, over 8 seeds and 5 scenarios. Then it ranks the effects by how much they change the flight, and says how much of the change comes from noise alone. The whole study is 2,285 flights. The ranking in [the report on realism](dev/realism/README.md#ablation) is from an older one, flown with a private version of the simulator before 1.0.0. The report is in `results/ablation-full/`: `ablation.md` (the ranked table), `ablation.json`, figures and `cpu.json`.

## Settings for every flight of a study

Any other setting is passed on to every flight inside. For example, the gate under ideal physics:

```bash
python simulate.py --scenario scenarios/realism/gate.yaml --realism ideal
```

How the studies are built and measured is in [evidence.md](dev/realism/evidence.md).
