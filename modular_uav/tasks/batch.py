"""task: batch. One scenario flown many times at once, on a graphics card if there is one, else on half of the processor's cores:
how often does it work? And with a setting that changes from flight to flight (config/vary.py): how much of it can it take?

Everything is computed by the kernels in modular_uav/batch, on the same physics as a single flight. Answers batch.json in the
output folder: every flight with its checks and numbers, and why it was given up. summary.json says what produced it. The first `batch_record` flights are also
recorded, for the page that lays them over each other (viz/many.py)."""
import itertools
import json
import math
import multiprocessing
import os
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from modular_uav.config import vary
from modular_uav.dock import checks
from modular_uav.evidence.ensemble import mem_available_kb, pool_size
from modular_uav.utils import results
from modular_uav.utils.results import say
from modular_uav.viz import many

TOGETHER = 16                                    # flights that one core computes at once
PROCESS_KB, SPARE_KB = 400 * 1024, 512 * 1024    # memory of one process, and what stays free for the rest of the computer

NUMBERS = {"hover error, cm": ("hover", "err_cm"), "slot error, cm": ("hover", "slot_cm"), "circle error, cm": ("circle", "err_cm"), "path error, cm": ("path", "err_cm"),
           "tilt in the failure, deg": ("failure", "max_tilt"), "final error, cm": ("final", "err_cm")}


def likely(passed, n, z=1.96):
    """The range in which the true share lies with 95 % confidence (Wilson 1927)."""
    p, d = passed / n, 1 + z * z / n
    half = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (p + z * z / (2 * n)) / d - half, (p + z * z / (2 * n)) / d + half


def pick(device):
    import warp as wp
    if device == "auto":
        device = "cuda" if wp.is_cuda_available() else "cpu"
    if device == "cuda" and not wp.is_cuda_available():
        raise SystemExit("config error: batch_device: cuda needs an NVIDIA graphics card. Fly on the cluster with --cluster true, or use cpu")
    return wp.get_device("cuda:0" if device == "cuda" else "cpu")


def group(cfg, flights, record, device="cpu", says=False):
    """These flights, [(seed, {setting: value})]. -> [{seed, changed, checks, log}], and what was recorded of the first `record` of them.
    says: print once for every second in the air how far they are."""
    from modular_uav.batch.batch import Batch
    configs = [vary.one(cfg, seed, changed) for seed, changed in flights]
    batch, seen, tick = Batch(configs, device), many.Recorder(record) if record else None, itertools.count()

    def watch(b):
        if seen:
            seen(b)
        if says and next(tick) % many.RATE == 0:
            print(f"t={b.clock.numpy()[0] * b.dt:6.2f}s", flush=True)
    logs = batch.fly(cfg.max_t, watch, 1 / many.RATE) if record or says else batch.fly(cfg.max_t)
    return [dict(seed=seed, **({"changed": changed} if changed else {}), checks=checks.evaluate(m.cfg, log, m.N, m.mask, m.rest_z), log=log)
            for (seed, changed), m, log in zip(flights, batch.missions, logs)], seen


def limit(flown):
    """Between which values of a setting that goes from one to another it holds: (from, to, how many flights contradict that). None for an end
    that no flight set. None altogether when all of them end the same way."""
    held, x = np.array([all(f["checks"].values()) for f in flown]), [next(iter(f["changed"].values())) for f in flown]
    if held.all() or not held.any() or not isinstance(x[0], (int, float)):
        return None
    n, inside = len(held), np.concatenate([[0], np.cumsum(np.where(held, 1, -1))])       # held less failed, before each flight
    gain = np.triu(inside[None, 1:] - inside[:-1, None])                                  # of the flights i to j. The widest of the best
    gain = np.where(np.triu(np.ones((n, n), bool)), gain * n + np.arange(n)[None] - np.arange(n)[:, None], -n * n)
    i, j = np.unravel_index(np.argmax(gain), gain.shape)
    middle = lambda k: (x[k - 1] + x[k]) / 2                                                                                 # noqa: E731
    return middle(i) if i else None, middle(j + 1) if j < n - 1 else None, int((~held[i:j + 1]).sum() + held[:i].sum() + held[j + 1:].sum())


def groups(cfg, device, size):
    """How the flights are shared out: (flights in one group, groups side by side)."""
    if device.is_cuda:
        return max(int(0.8 * device.free_memory // size), 1), 1
    most = pool_size(max((os.cpu_count() or 2) // 2, 1), mem_available_kb(), PROCESS_KB + TOGETHER * size / 1024, SPARE_KB)
    return min(math.ceil(cfg.batch_flights / most), TOGETHER), min(most, cfg.batch_flights)


def run(cfg):
    from modular_uav.batch.batch import Batch
    device, flown, recorders, clock = pick(cfg.batch_device), [], [], time.perf_counter()
    flights, count, changes = vary.flights(cfg), cfg.batch_flights, vary.told(cfg)
    try:
        one = Batch([cfg], device)
        size = one.bytes()
    except ModuleNotFoundError:
        raise SystemExit("config error: task: batch needs MuJoCo Warp for a structure without flexible cages: pip install \".[batch]\"") from None
    room, workers = groups(cfg, device, size)
    print(f"{count} flights on {device.name}, up to {min(room * workers, count)} at once ({size / 1e6:.1f} MB each)", flush=True)
    if changes:
        print(f"{changes['name']} {'goes from' if changes['steps'] else 'is'} {(' to ' if changes['steps'] else ' or ').join(changes['values'])} {changes['unit']}".rstrip(), flush=True)
    jobs = [(cfg, flights[s:s + room], max(cfg.batch_record - s, 0)) for s in range(0, count, room)]
    alone = device.is_cuda or len(jobs) == 1
    # one core computes a group, so a processor flies several of them side by side. A flight comes out the same in any group
    pool = None if alone else ProcessPoolExecutor(workers, multiprocessing.get_context("spawn"))
    done = (group(*job, device, True) for job in jobs) if alone else pool.map(group, *zip(*jobs), itertools.repeat("cpu"), (k % workers == 0 for k in range(len(jobs))))
    for some, seen in done:
        flown += some
        recorders += [seen] if seen else []
        print(f"  {len(flown)} of {count} flown, {time.perf_counter() - clock:.0f} s", flush=True)
    if pool:
        pool.shutdown()
    seconds = time.perf_counter() - clock
    passed = [all(f["checks"].values()) for f in flown]
    low, high = likely(sum(passed), count)
    chance = f" The true share lies between {100 * low:.1f} and {100 * high:.1f} % (95 % confidence)." if cfg.batch_chance and not changes else ""
    print(f"\n{sum(passed)} of {count} pass: {100 * sum(passed) / count:.1f} %.{chance} {60 * count / seconds:.0f} flights per minute")
    if changes and changes["steps"]:
        if at := limit(flown):
            ends = " and ".join(f"{word} {v:.3g}" for word, v in zip(("above", "below"), at) if v is not None)
            print(f"  it holds with {changes['name']} {ends} {changes['unit']}".rstrip() + (f", and {at[2]} flights say otherwise" if at[2] else ""))
    elif changes:
        for word, some in itertools.groupby(zip(flown, passed), key=lambda x: say(next(iter(x[0]["changed"].values())))):
            some = [ok for _, ok in some]
            print(f"  {changes['name']}: {word:26s} {sum(some)} of {len(some)}")
    for name, (phase, key) in NUMBERS.items():
        if values := [f["log"][phase][key] for f in flown if phase in f["log"]]:
            print(f"  {name:26s} half of the flights below {np.median(values):.2f}, 95 % below {np.percentile(values, 95):.2f}, worst {max(values):.2f}")
    why = Counter(f["log"]["stopped"]["reason"] if "stopped" in f["log"] else next(k for k, ok in f["checks"].items() if not ok)
                  for f, ok in zip(flown, passed) if not ok)
    for reason, n in why.most_common():
        print(f"  {n:5d} x {reason}")
    if lost := [f["seed"] for f, ok in zip(flown, passed) if not ok] if not changes else []:
        print("  seeds that fail: " + ", ".join(map(str, lost[:20])) + (" ..." if len(lost) > 20 else ""))
    out = Path(cfg.output_folder) / "batch.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(dict(scenario=cfg.scenario, device=device.name, seconds=seconds, passed=sum(passed), flights=flown), default=float))
    (out.parent / "summary.json").write_text(json.dumps(dict(flown=count, passed=sum(passed), provenance=results.stamp(cfg)), indent=2, default=float) + "\n")
    for old in many.FILES:                                # the recording that this one replaces
        (out.parent / old).unlink(missing_ok=True)
    print(f"every flight is in {out}")
    if recorders:
        size = many.write(out.parent, cfg, one.missions[0], recorders, flown, device.name)
        print(f"{min(cfg.batch_record, count)} of them can be watched together ({size / 1e6:.1f} MB): python simulate.py --task replay --replay_dir {out.parent}")
    return 0
