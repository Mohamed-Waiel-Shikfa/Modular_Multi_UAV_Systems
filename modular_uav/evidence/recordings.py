"""Recorded flights of a real drone: where they come from, and how to read them.

Busetto et al. 2025, "Nonlinear System Identification Nano-drone Benchmark", arXiv 2512.14450: 15 flights of a Crazyflie
2.1 Brushless, sampled at 100 Hz, with position, velocity, attitude, turn rate, accelerometer and measured rotor speeds.
Its development branch adds the raw logs, from which only the motor commands and the battery voltage are read here.
The repository has NO licence: its files may be used here but never passed on. They are fetched once into a folder that
git ignores (`flights_folder`), from fixed commits, and checked.

Frames, units and motor order are the same as ours, so nothing is converted: world z up, body x forward, y left, z up;
quaternions x y z w, body to world; turn rate in the body frame, rad/s; motors M1 front right, M2 back right, M3 back
left, M4 front left, in rad/s. docs/dev/realism/real-flights.md shows how that was proven.
"""
import hashlib
import time
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REPOSITORY = "idsia-robotics/nanodrone-sysid-benchmark"
COMMIT = "2d921b57d166fe2debe08a5d39bd07297c5abc39"                # branch main, 21 April 2026
RAW_COMMIT = "f17f6b30aa656abdcc1765ea0a416ca9edee8977"            # branch dev, 12 December 2025
TEST = [f"melon_20251017_run{i}" for i in (1, 2, 3)]
TRAIN = [f"{path}_20251017_run{i}" for path in ("random", "square", "chirp") for i in (1, 2, 3, 4)]
POLE_PAIRS = 6                                                     # of the motors: electrical turns per turn


@dataclass
class Flight:
    """T samples. World frame z up, body x forward and z up, SI units."""
    name: str
    t: np.ndarray                        # (T,) s
    pos: np.ndarray                      # (T, 3) m, world
    vel: np.ndarray                      # (T, 3) m/s, world
    quat: np.ndarray                     # (T, 4) x y z w, body to world
    w: np.ndarray                        # (T, 3) rad/s, body
    acc: np.ndarray                      # (T, 3) m/s^2, body: the accelerometer, which reads 9.81 upwards at rest
    speed: np.ndarray                    # (T, 4) rad/s, measured rotor speeds, order M1 to M4
    duty: np.ndarray | None = None       # (T, 4) 0 to 1, the motor command as a share of the battery voltage
    battery: np.ndarray | None = None    # (T,) V


def _get(url):
    with urllib.request.urlopen(url, timeout=60) as r:
        return r.read()


def _tries(what, attempt, tries=5):
    """attempt() -> bytes, or None when they are broken; tried again after a pause, because networks drop."""
    for k in range(tries):
        try:
            data = attempt()
            if data is not None:
                return data
        except OSError as e:
            if k == tries - 1:
                raise OSError(f"could not fetch {what}: {e}") from e
        time.sleep(2 ** k)
    raise OSError(f"could not fetch {what}: the download does not match its checksum")


def fetch(commit, name, folder):
    """One recording. GitHub keeps a pointer with the checksum in the repository and the file on its media server."""
    path = Path(folder) / name
    if path.is_file():
        return path
    pointer = _tries(name, lambda: _get(f"https://raw.githubusercontent.com/{REPOSITORY}/{commit}/{name}")).decode()
    want = pointer.split("sha256:")[1].split()[0]
    print(f"fetching {name}")

    def attempt():
        data = _get(f"https://media.githubusercontent.com/media/{REPOSITORY}/{commit}/{name}")
        return data if hashlib.sha256(data).hexdigest() == want else None
    data = _tries(name, attempt)
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_suffix(".part")
    part.write_bytes(data)
    return part.replace(path)


def _table(path):
    """{column: values} of a CSV file; anything that is not a number is NaN."""
    with open(path) as f:
        names = f.readline().strip().split(",")
        data = np.genfromtxt(f, delimiter=",")
    return dict(zip(names, data.T))


def _columns(table, *names):
    return np.column_stack([table[n] for n in names])


def benchmark(name, folder, raw=False):
    """One flight of the benchmark. raw: add the motor commands and the battery voltage of the raw log."""
    folder = Path(folder) / "benchmark"
    a = _table(fetch(COMMIT, f"data/{'test' if name in TEST else 'train'}/{name}.csv", folder))
    f = Flight(name.replace("_20251017", ""), a["t"] - a["t"][0], _columns(a, "x", "y", "z"),
               _columns(a, "vx", "vy", "vz"), _columns(a, "qx", "qy", "qz", "qw"), _columns(a, "wx", "wy", "wz"),
               _columns(a, "ax_body", "ay_body", "az_body"), _columns(a, *(f"m{i}_rads" for i in range(1, 5))))
    return add_commands(f, _table(fetch(RAW_COMMIT, f"data/real/raw/csv/{name}.csv", folder))) if raw else f


def add_commands(f, raw):
    """The raw log runs longer. The released flight is a cut of it, found again by its own rotor speed, because the
    authors shifted the motor signals by a sample or two to match the accelerometer."""
    n = len(f.t)
    speed = raw["m1_erpm"] / POLE_PAIRS * np.pi / 30
    k = int(np.argmin([np.nanmean(np.abs(speed[k:k + n] - f.speed[:, 0])) for k in range(len(speed) - n + 1)]))
    f.duty = np.column_stack([_held(raw[f"m{i}_thrust"])[k:k + n] for i in range(1, 5)])
    f.battery = _held(raw["Vbat"])[k:k + n]
    return f


def _held(x):
    """Missing samples keep the last value before them."""
    return x[np.maximum.accumulate(np.where(np.isfinite(x), np.arange(len(x)), 0))]
