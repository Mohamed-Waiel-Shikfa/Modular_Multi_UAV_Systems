# Run on a cluster

Isaac Sim does not run on every laptop. A run can fly on a Slurm cluster instead, and its result comes back here. Slurm is the program that shares a cluster's machines between its users: you hand it a job, and it starts the job when there is room.

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --sim isaac --cluster true
```

This one command:

1. copies the code, as it is on your disk now, to a folder on the cluster;
2. submits the job and waits for it;
3. prints what the run printed there;
4. copies the results into `results/` here, and exits with the run's own exit code.

The result is filed under the same name as a local run, here `results/runs/box-3x3/isaac-full/`. It opens in the [pages](results.md), and `--task results` knows whether it still holds. Press Ctrl-C while it waits to cancel the job.

## Studies of many flights

The gate, the scorecard, the test bench and the ablation can take hours on a laptop ([experiments.md](experiments.md)). On a cluster the whole test bench, with all three engines, is one command:

```bash
python simulate.py --scenario scenarios/realism/testbench.yaml --cluster true
```

These studies ask for 16 processor cores, 32 GB and the time they need. A single flight takes the options in `local.env` as they are. For anything else, add options of your own, and the last one of a kind counts: `--cluster_options "-t 04:00:00"`. A test bench flown with `--testbench_accept true` also brings the accepted state back.

A gate on your own computer counts the flights that came back, as long as they [still hold](results.md#does-a-saved-result-still-hold), and flies only the rest. Flights of an engine that you do not have, and that did not come back, are reported as "not run".

## Send a job now, collect it later

```bash
python simulate.py --scenario scenarios/realism/testbench.yaml --cluster true --cluster_wait false   # prints the job's number
python simulate.py --cluster_collect <number>                                                        # waits if it still runs
python simulate.py --cluster_collect <number> --cluster_wait false                                   # or only asks how far it is
```

A job goes on without your computer. When the connection drops, the command connects again for ten minutes, and never sends the job a second time. After that it prints the line that collects the results.

## Set it up once

Names and folders of a cluster do not belong in the repository. They go into a file `local.env` at the top of the repository, which git ignores. Environment variables of the same name win over the file.

```
UAV_CLUSTER=<login machine, as you type it after ssh>
UAV_CLUSTER_FOLDER=<folder there, relative to your home folder>
UAV_CLUSTER_SBATCH=-t 00:20:00 --mem=8G --cpus-per-task=4 <partition, GPU, account, ...>
UAV_CLUSTER_SETUP=export PATH=<environment>/bin:$PATH UAV_ISAAC_PYTHON=<Isaac environment>/bin/python OMNI_KIT_ACCEPT_EULA=YES
```

GPU stands for the graphics card. The variables:

| Variable | Meaning |
|---|---|
| `UAV_CLUSTER` | `ssh` must log in without asking for a password |
| `UAV_CLUSTER_FOLDER` | Each version of the code gets a folder of its own in it, so a waiting job never sees a later change. Delete old ones when you like |
| `UAV_CLUSTER_SBATCH` | The options of `sbatch`, Slurm's command to submit a job, for one flight. Studies of many flights replace the time, the memory and the number of processor cores. Plan about 1.5 GB of memory per core for Isaac Sim |
| `UAV_CLUSTER_SETUP` | Shell commands that run before the flight. They put this package's Python first on the path and say where Isaac Sim's is |

`OMNI_KIT_ACCEPT_EULA=YES` states that you accept NVIDIA's licence for Omniverse. Read it first.

The cluster needs two Python environments, because Isaac Sim 5.1 needs Python 3.11 and this package needs 3.12 or newer:

```bash
conda create -n drones python=3.12 && conda activate drones && pip install -r requirements.txt
conda create -n isaac python=3.11 && conda activate isaac && pip install "isaacsim[all,extscache]==5.1.0.0" --extra-index-url https://pypi.nvidia.com
```

Keep the first one at the versions in `requirements.txt`. With other versions the results come back as stale.

`--ns_backend cuda` ([performance.md](dev/performance.md#the-flow-solver-on-a-graphics-card)) also needs CuPy, the counterpart of NumPy for these cards. It can live in a folder of its own, so that the environment stays as it is:

```bash
pip install --target <folder> --no-deps cupy-cuda13x cuda-bindings cuda-core cuda-pathfinder nvmath-python
```

Then add `PYTHONPATH=<folder>` to `UAV_CLUSTER_SETUP`. This uses the CUDA toolkit of the machine that runs the job. Where there is none, install `"cupy-cuda13x[ctk]"` instead, with its dependencies.

## Good manners

- One command is one job, and it goes through one `ssh` connection, which asks every 10 s whether the job is done. Login machines may block a computer that opens many connections.
- Ask for a short time limit. The job ends when the run does.
- On the login machine, only copy, install and submit.

## When it fails

| You see | Cause |
|---|---|
| `needs UAV_CLUSTER in local.env` | The setup above is missing |
| `the job was not accepted` | `sbatch` refused the options; its message is above that line |
| Exit code 1 and no checks at the end | Slurm stopped the job, usually at its time or memory limit. The last line of the output says so |
| `python: not found` or `Permission denied` in the job's output | The machine that runs jobs may not see what the login machine sees, such as a shared conda installation. Put the environment's own `bin` folder on `PATH`, as above |
| `lost the connection` | The job goes on without you, and the results stay in its folder there. Collect them with the command in the message |
| `cannot be reached, and no job was sent` | The computer is offline, or the cluster is only reachable through a VPN |
| `Isaac Sim stopped`, with the end of its log | Isaac Sim's Python is wrong, its licence is not accepted, or it ran out of memory |

## Record new reference flights

`tests/test_ideal_regression.py` compares each engine with recorded flights. After a deliberate change of the ideal physics, run it with `REALISM_RECORD=1`. For Isaac Sim, run it where that is installed, and copy `tests/data/ideal/*_isaac.npy` back.
