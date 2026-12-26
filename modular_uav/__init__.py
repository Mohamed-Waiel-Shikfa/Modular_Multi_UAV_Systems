"""Modular multi-UAV simulation: small caged drones dock in the air and fly as one vehicle.

Entry point: simulate.py at the repository root. Read in this order:

    models/   one module: the drone, its cage, and size scaling
    sims/     the physics engines (MuJoCo, PyBullet, Isaac Sim) behind one interface
    batch/    all physics, sensors and controllers as compiled kernels, for one flight and for thousands
    dock/     layouts, the assembly controller, mission phases and self-checks
    control/  per-module controllers and where they run
    physics/  air, rotors, welds and flexible cages, from textbook fits to measured models
    sensing/  IMU, positioning systems and the onboard estimator
    config/   the field registry (every parameter), drone files, experiments, and the YAML + command-line loader
    tasks/    what a run can do: dock, hover, batch, drone, gate, scorecard, ablation, replay, ros2
    ros2/     the link to ROS 2 for task: ros2, and an example node that docks two modules
    viz/      replay recording, the browser viewer and gallery, live overlays

Skip on a first read: evidence/ (parallel runs, metrics, timing), utils/ (flight log,
run summary, random streams), assets/ (drone meshes), drones/ (one file per drone).
"""
import time as _time

__version__ = "2.0.0"

CLOCK = [_time.perf_counter()]   # s, start of the current run's compute: process start, then each replay's end (viz/export.py)
