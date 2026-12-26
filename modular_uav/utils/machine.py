"""What is particular to this computer: where Isaac Sim is, and which cluster to use. Never in the repository.

Each value is an environment variable, or a line NAME=value of `local.env` at the top of the repository, which git
ignores. The variables, all optional:

    UAV_ISAAC_PYTHON     the Python that has Isaac Sim installed on this computer (sims/isaac_sim.py)
    UAV_CLUSTER          the cluster's login machine, as ssh knows it
    UAV_CLUSTER_FOLDER   folder there for the code and its results
    UAV_CLUSTER_SBATCH   options of sbatch: time, memory, partition, ...
    UAV_CLUSTER_SETUP    shell commands before the flight: activate an environment, export UAV_ISAAC_PYTHON
"""
import os
from pathlib import Path

LOCAL = Path(__file__).resolve().parents[2] / "local.env"


def setting(name):
    """The value of one variable, or None."""
    if name in os.environ:
        return os.environ[name]
    lines = LOCAL.read_text().splitlines() if LOCAL.is_file() else []
    return next((value.strip() for key, eq, value in (line.partition("=") for line in lines)
                 if eq and key.strip() == name), None)
