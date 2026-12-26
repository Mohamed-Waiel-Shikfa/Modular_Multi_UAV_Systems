"""Parallel ensemble runner: many `simulate.py` runs at once, one simulator per process, with a CPU proof.

    res = run_many(specs, workers=None, folder="results/gate")

spec: {scenario: path | None, sim: str | None, overrides: {field: value}, out: folder, timeout: s,
       name: str (optional), args: [extra raw argv] (optional), summary: bool (default True)}
Each spec becomes `python simulate.py --scenario S --sim B --output_folder OUT --summary_json OUT/summary.json
--field value ...` (CLI > scenario YAML, so overrides win), plus `--layers none` (no replay) unless the overrides or
args set layers (forwarded() passes them on when the calling task set them explicitly). Result per spec: the spec plus exit_code, wall_s,
peak_rss_mb (the child's own peak, wait4 ru_maxrss), stdout_tail, checks ([{check, pass}] from the PASS/FAIL
lines), logs (save-flight-*.npy paths), summary (the run's summary JSON, or None), timed_out.
A spec whose engine is not installed here is answered by its saved run, for example one flown on the cluster, when that
is still current. Otherwise its result is the spec plus not_run: why.

Why subprocesses driven from one loop (not a ProcessPoolExecutor of Python workers): every run is already its
own process, so a pool of Python workers would only add one idle interpreter per slot. Parallelism is real
(separate processes, no GIL), and the parent polls /proc for memory between launches.

Threads: each child gets OMP_NUM_THREADS = OPENBLAS_NUM_THREADS = MKL_NUM_THREADS = 1, so
N children use N hardware threads with no oversubscription.

Pool size: min(hardware threads, floor((MemAvailable - reserve) / per-process peak RSS)), where the peak is
measured on the first run (run alone as a probe) unless given. Before every launch the parent re-reads
MemAvailable and also subtracts the growth still to come of the runs in flight, so other applications growing
during an ensemble cannot push it into swap. Memory: /proc/meminfo (MemAvailable, kB) and /proc/<pid>/status
(VmRSS, VmHWM, kB). No psutil.

CPU proof: CpuSampler reads /proc/stat every 0.5 s and writes cpu.json: per-core busy % over the ensemble,
their mean, the timeline (per-core busy % per interval) and the worker count. Busy = user + nice + system +
irq + softirq + steal (jiffies); idle = idle + iowait.
"""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

from modular_uav import sims
from modular_uav.config.resolve import needs_substeps
from modular_uav.utils import results

ROOT = Path(__file__).resolve().parents[2]
SINGLE_THREAD = {k: "1" for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")}
CHECK = re.compile(r"^\s*\[(PASS|FAIL)\]\s+(.*?)\s*$")


# ---------------------------------------------------------------- CPU
def parse_proc_stat(text):
    """{core index: (busy jiffies, total jiffies)} from /proc/stat text (the aggregate `cpu` line skipped)."""
    out = {}
    for line in text.splitlines():
        if line.startswith("cpu") and line[3:4].isdigit():
            name, *v = line.split()
            user, nice, system, idle, iowait, irq, softirq, steal = (int(x) for x in (v + ["0"] * 8)[:8])
            busy = user + nice + system + irq + softirq + steal           # guest time is inside user already
            out[int(name[3:])] = (busy, busy + idle + iowait)
    return out


def busy_fractions(before, after):
    """Per-core busy fraction (0..1) between two /proc/stat texts, cores in index order."""
    a, b = parse_proc_stat(before), parse_proc_stat(after)
    out = []
    for k in sorted(b):
        db, dt = b[k][0] - a.get(k, (0, 0))[0], b[k][1] - a.get(k, (0, 0))[1]
        out.append(db / dt if dt > 0 else 0.0)
    return out


class CpuSampler:
    """Background thread: /proc/stat every `interval` s. start() -> self; stop(path, workers) -> cpu dict."""

    def __init__(self, interval=0.5):
        self.interval, self.timeline, self.cores = interval, [], os.sched_getaffinity(0)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    @staticmethod
    def _read():
        return Path("/proc/stat").read_text()

    def _busy(self, before, after):
        """Busy fraction of each core this process may use (a Slurm job gets a few of the machine's)."""
        return [x for core, x in enumerate(busy_fractions(before, after)) if core in self.cores]

    def start(self):
        self.t0, self.first = time.perf_counter(), self._read()
        self._thread.start()
        return self

    def _loop(self):
        prev = self.first
        while not self._stop.wait(self.interval):
            now = self._read()
            per = self._busy(prev, now)
            self.timeline.append(dict(t=round(time.perf_counter() - self.t0, 3),
                                      per_core=[round(100 * x, 1) for x in per],
                                      mean=round(100 * sum(per) / len(per), 1)))
            prev = now

    def stop(self, path=None, workers=None, **extra):
        self._stop.set()
        self._thread.join()
        last = self._read()
        per = self._busy(self.first, last)            # whole-window average, exact (not a mean of samples)
        out = dict(interval_s=self.interval, duration_s=round(time.perf_counter() - self.t0, 3),
                   hardware_threads=len(per), workers=workers,
                   per_core_busy_pct=[round(100 * x, 1) for x in per],
                   mean_busy_pct=round(100 * sum(per) / len(per), 1),
                   note="busy = user+nice+system+irq+softirq+steal over all jiffies, from /proc/stat; "
                        "per_core_busy_pct and mean_busy_pct cover the whole window, timeline each interval",
                   **extra, timeline=self.timeline)
        if path is not None:
            Path(path).parent.mkdir(parents=True, exist_ok=True)
            Path(path).write_text(json.dumps(out, indent=1) + "\n")
        return out


# ---------------------------------------------------------------- memory
def _kb(path, key):
    try:
        for line in Path(path).read_text().splitlines():
            if line.startswith(key + ":"):
                return int(line.split()[1])
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        pass
    return 0


def _family_kb(pid, key):
    """The sum over a process and the ones it started: Isaac Sim is a process of its own, and the larger one."""
    try:
        started = Path(f"/proc/{pid}/task/{pid}/children").read_text().split()
    except (FileNotFoundError, ProcessLookupError):
        started = []
    return sum(_kb(f"/proc/{p}/status", key) for p in (pid, *started))


def mem_available_kb():
    return _kb("/proc/meminfo", "MemAvailable")


def pool_size(threads, mem_available_kb, peak_rss_kb, reserve_kb=0, cap=None):
    """Workers = min(hardware threads, floor((MemAvailable - reserve) / per-process peak RSS), cap), at least 1."""
    by_memory = int(max(0, mem_available_kb - reserve_kb) // max(1, peak_rss_kb))
    return max(1, min(threads, by_memory, cap or threads))


# ---------------------------------------------------------------- one run
def cli_args(spec):
    """simulate.py argv (without the interpreter) for one spec."""
    out = Path(spec["out"])
    args = ["simulate.py"]
    if spec.get("scenario"):
        args += ["--scenario", str(spec["scenario"])]
    if spec.get("sim"):
        args += ["--sim", spec["sim"]]
    args += ["--output_folder", str(out)]
    if spec.get("summary", True):
        args += ["--summary_json", str(out / "summary.json")]
    overrides = spec.get("overrides") or {}
    args += results.flags(overrides)
    extra = list(spec.get("args", []))
    if "layers" not in overrides and not any(a == "--layers" or a.startswith("--layers=") for a in extra):
        args += ["--layers", "none"]                  # ensemble runs record no replay unless the caller asked
    return args + extra


def parse_checks(text):
    """[{check, pass}] from the `[PASS] ...` / `[FAIL] ...` lines of a run's output, in order."""
    return [{"check": m.group(2), "pass": m.group(1) == "PASS"}
            for m in map(CHECK.match, text.splitlines()) if m]


class _Run:
    def __init__(self, i, spec):
        self.i, self.spec = i, spec
        out = Path(spec["out"])
        out.mkdir(parents=True, exist_ok=True)
        self.log_path = out / "stdout.log"
        self.cmd = [sys.executable, *cli_args(spec)]
        self._log = self.log_path.open("w")
        self.t0 = time.perf_counter()
        self.proc = subprocess.Popen(self.cmd, cwd=ROOT, env={**os.environ, **SINGLE_THREAD},
                                     stdout=self._log, stderr=subprocess.STDOUT)
        self.rss_kb = self.hwm_kb = 0
        self.t_grow = self.t0                                  # last time the peak grew
        self.timed_out = False

    def settled(self, after=3.0, flat=2.0):
        """The peak has not grown for `flat` s and the run is at least `after` s old (set-up memory is in)."""
        now = time.perf_counter()
        return now - self.t0 >= after and now - self.t_grow >= flat

    def poll(self):
        """True once finished (reaped here with wait4, which gives the child's own peak RSS)."""
        hwm = _family_kb(self.proc.pid, "VmHWM")
        if hwm > self.hwm_kb:
            self.hwm_kb, self.t_grow = hwm, time.perf_counter()
        self.rss_kb = _family_kb(self.proc.pid, "VmRSS")
        if time.perf_counter() - self.t0 > self.spec.get("timeout", 3600) and not self.timed_out:
            self.timed_out = True
            self.proc.kill()
        pid, st, ru = os.wait4(self.proc.pid, os.WNOHANG)
        if pid == 0:
            return False
        self.wall = time.perf_counter() - self.t0
        self.proc.returncode = os.waitstatus_to_exitcode(st)
        self.hwm_kb = max(self.hwm_kb, ru.ru_maxrss)          # kB on Linux
        self._log.close()
        return True

    def result(self):
        text = self.log_path.read_text(errors="replace")
        out = Path(self.spec["out"])
        summary = out / "summary.json"
        try:
            summ = json.loads(summary.read_text()) if summary.is_file() else None
        except json.JSONDecodeError:
            summ = None
        return {**self.spec, "cmd": " ".join(self.cmd[1:]), "exit_code": self.proc.returncode,
                "wall_s": round(self.wall, 3), "peak_rss_mb": round(self.hwm_kb / 1024, 1),
                "timed_out": self.timed_out, "stdout_tail": "\n".join(text.splitlines()[-40:]),
                "checks": parse_checks(text), "logs": sorted(str(p) for p in out.glob("save-flight-*.npy")),
                "summary": summ}


# ---------------------------------------------------------------- the ensemble
METRICS_CODE = "evidence/flight_metrics.py"


def saved(spec, on_done=None):
    """The result of a spec whose saved run is still current, or None. What on_done made of the run is saved with
    it, so the flight log is needed only when that is missing or the metrics code has changed."""
    from modular_uav.config.loader import load
    from modular_uav.config.resolve import recorded_layers
    try:
        cfg = load(cli_args(spec)[1:])
    except SystemExit:
        return None
    out = Path(spec["out"])
    summary = results.read_summary(out)
    if summary is None or results.status(out, cfg)[0] != "current" \
            or not set(recorded_layers(cfg)) <= set(summary["provenance"]["layers"]):
        return None
    logs = sorted(str(p) for p in out.glob("save-flight-*.npy"))
    kept = summary.get("derived", {})
    if on_done is not None and kept.get("code") == results.file_hash(METRICS_CODE):
        spec = {**spec, "derived": kept["value"]}
    elif cfg.save_log and not logs:
        return None
    return {**spec, "cmd": "", "exit_code": summary["exit_code"], "wall_s": round(summary["wall_s"], 3), "peak_rss_mb": 0.0,
            "timed_out": False, "stdout_tail": "", "logs": logs, "summary": summary, "reused": True,
            "checks": [{"check": k, "pass": v} for k, v in summary["checks"].items()]}


def _derive(result, on_done):
    """result["derived"] = on_done(result), also saved in the run's summary."""
    try:
        result["derived"] = on_done(result)
    except Exception as e:
        result["derived"] = {"error": f"{type(e).__name__}: {e}"}
        return
    path = Path(result["out"]) / "summary.json"
    if result["summary"] is not None:
        from modular_uav.utils.run_summary import plain
        path.write_text(json.dumps({**result["summary"], "derived": dict(code=results.file_hash(METRICS_CODE),
                                                                         value=plain(result["derived"]))}, indent=1) + "\n")


FLIGHT_S = {"ideal": 7.0, "full": 60.0}       # s, a typical flight of the library on a laptop that flies several at a time
FLIGHT_MB = 450.0                            # its memory, until the first run has measured it


def refuse_if_long(specs, limit_min, workers=None, peak_rss_mb=None, reserve_mb=256):
    """Stop before the first flight when these runs would take longer than limit_min here. A Slurm job has a limit of its
    own."""
    if limit_min is None or not specs or "SLURM_JOB_ID" in os.environ:
        return
    at_once = pool_size(len(os.sched_getaffinity(0)), mem_available_kb(), int(1024 * (peak_rss_mb or FLIGHT_MB)),
                        int(1024 * reserve_mb), workers)
    seconds = [FLIGHT_S["ideal" if s.get("overrides", {}).get("realism") == "ideal" else "full"] for s in specs]
    minutes = max(sum(seconds) / min(at_once, len(specs)), max(seconds)) / 60
    if minutes > limit_min:
        raise SystemExit(f"This would take about {minutes:.0f} min on this computer: {len(specs)} flights, {at_once} at a time. "
                         f"The limit is {limit_min:g} min (ensemble_limit).\nOn the cluster: the same command with --cluster true. "
                         f"Here anyway: with --ensemble_limit {math.ceil(1.5 * minutes / 10) * 10}")


def run_many(specs, workers=None, folder=None, peak_rss_mb=None, reserve_mb=256, poll_s=0.1, verbose=True,
             on_done=None, reuse=False, limit_min=None):
    """Run every spec; results in spec order. workers: cap (None = hardware threads); the memory rule always
    applies. folder: where cpu.json and ensemble.json go (default: the parent of the first spec's out).
    on_done(result) -> value, called in this process as each run finishes; stored as result["derived"].
    reuse: keep the result of every spec whose saved run is still current (utils/results.py), run only the others.
    limit_min: see refuse_if_long()."""
    specs = list(specs)
    if not specs:
        return []
    folder = Path(folder if folder is not None else Path(specs[0]["out"]).parent)
    folder.mkdir(parents=True, exist_ok=True)
    threads = len(os.sched_getaffinity(0))                    # the ones this process may use: a Slurm job gets a few
    reserve_kb = int(reserve_mb * 1024)
    answers = [saved(s, on_done) if reuse else None for s in specs]
    reused = sum(a is not None for a in answers)
    for a in answers:
        if a is not None and on_done is not None and "derived" not in a:
            _derive(a, on_done)
    away = {e: sims.missing(e) for e in {s.get("sim") for s in specs} if e}
    answers = [{**s, "not_run": away[s["sim"]]} if a is None and away.get(s.get("sim")) else a for s, a in zip(specs, answers)]
    queue, running = [(i, s) for i, s in enumerate(specs) if answers[i] is None], []
    refuse_if_long([s for _, s in queue], limit_min, workers, peak_rss_mb, reserve_mb)
    if queue:
        from modular_uav.batch.physics import ready
        ready()                                               # once, and not in every flight that starts now
    sampler = CpuSampler().start()
    t0 = time.perf_counter()
    peak_kb = int(peak_rss_mb * 1024) if peak_rss_mb else None
    probe = peak_kb is None
    size = 1 if probe else pool_size(threads, mem_available_kb(), peak_kb, reserve_kb, workers)
    planned, max_live, done, total = size, 0, 0, len(queue)

    def say(msg):
        if verbose:
            print(msg, flush=True)

    for reason in {a["not_run"] for a in answers if a and "not_run" in a}:
        say(f"ensemble: not run: {reason}")
    if reused:
        say(f"ensemble: {reused} of {len(specs)} runs are unchanged and reused, {len(queue)} to fly")
    while queue or running:
        # admit: under the pool size, and only if the memory still free after the runs in flight grow to the
        # peak leaves room for one more peak (always admit when nothing runs, so the ensemble makes progress)
        while queue and len(running) < size:
            if running and peak_kb:
                growth = sum(max(0, peak_kb - r.rss_kb) for r in running)
                if mem_available_kb() - growth - reserve_kb < peak_kb:
                    break
            i, spec = queue.pop(0)
            running.append(_Run(i, spec))
            max_live = max(max_live, len(running))
        time.sleep(poll_s)
        finished = [r for r in running if r.poll()]
        for r in finished:
            running.remove(r)
            answers[r.i] = r.result()
            if on_done is not None:                     # e.g. reduce a run's log to metrics, then drop the log
                _derive(answers[r.i], on_done)
            done += 1
            res = answers[r.i]
            say(f"[{done}/{total}] {res.get('name') or res['out']}: exit {res['exit_code']}"
                f"{' (timeout)' if res['timed_out'] else ''}, {res['wall_s']:.1f} s, {res['peak_rss_mb']:.0f} MB")
            peak_kb = max(peak_kb or 0, r.hwm_kb)
        # the first run is the memory probe: size the pool once it finished (its exact peak, 1.2x margin) or its
        # peak has stopped growing (set-up done; 1.5x margin for growth later in the run)
        if probe and (finished or running[0].settled()):
            probe = False
            peak_kb = int(1.2 * peak_kb) if finished else int(1.5 * running[0].hwm_kb)
            planned = size = pool_size(threads, mem_available_kb(), peak_kb, reserve_kb, workers)
            say(f"ensemble: probe peak {peak_kb / 1024:.0f} MB with margin, MemAvailable "
                f"{mem_available_kb() / 1024:.0f} MB -> {size} workers (of {threads} hardware threads)")
    wall = time.perf_counter() - t0
    ran = [r for r in answers if not r.get("reused") and "not_run" not in r]
    cpu = sampler.stop(folder / "cpu.json", workers=planned, max_concurrent=max_live, runs=len(ran), reused=reused,
                       wall_s=round(wall, 3), serial_sum_s=round(sum(r["wall_s"] for r in ran), 3),
                       peak_rss_mb=round((peak_kb or 0) / 1024, 1))
    (folder / "ensemble.json").write_text(json.dumps(dict(
        runs=len(ran), reused=reused, workers=planned, max_concurrent=max_live, hardware_threads=threads,
        wall_s=round(wall, 3), serial_sum_s=cpu["serial_sum_s"], mean_busy_pct=cpu["mean_busy_pct"],
        peak_rss_mb=cpu["peak_rss_mb"], failed=sum(r["exit_code"] != 0 for r in answers if "not_run" not in r)), indent=1) + "\n")
    say(f"ensemble: {len(ran)} runs in {wall:.1f} s on {planned} workers (sum of run times {cpu['serial_sum_s']:.1f} s), "
        f"mean CPU busy {cpu['mean_busy_pct']:.0f}% of {threads} threads")
    return answers


def seeds(cfg):
    """The seeds a gate or scorecard flies: `seeds`; only `seed` when that is the one that was set, or when no model
    in the run draws random numbers."""
    given = {name for name in ("seed", "seeds") if cfg._source.get(name, "default") != "default"}
    if given == {"seed"}:
        return [cfg.seed]
    return cfg.seeds if needs_substeps(cfg) else cfg.seeds[:1]


def forwarded(cfg, skip=()):
    """{field: value} set in the calling task's scenario or on its command line, to pass on to every run of an
    ensemble (e.g. --aero analytic on a gate). Run-control and evidence fields are not forwarded."""
    from modular_uav.config.fields import FIELDS
    keep = ("task", "experiment", "sim", "cluster", "output_folder", "gui", "record", "print_every", "include", "plot", "live_plot",
            "save_log", "log_rate", *skip)
    return {f.name: getattr(cfg, f.name) for f in FIELDS
            if getattr(cfg, "_source", {}).get(f.name, "default") != "default"
            and f.name not in keep and not f.extra.get("evidence")}
