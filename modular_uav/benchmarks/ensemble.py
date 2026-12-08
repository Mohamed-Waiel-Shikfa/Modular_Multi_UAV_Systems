"""Parallel ensemble runner: many `simulate.py` runs at once, one simulator per process, with a CPU proof.

    res = run_many(specs, workers=None, folder="results/gate")

spec: {scenario: path | None, sim: str | None, overrides: {field: value}, out: folder, timeout: s,
       name: str (optional), args: [extra raw argv] (optional), summary: bool (default True)}
Each spec becomes `python simulate.py --scenario S --sim B --output_folder OUT --summary_json OUT/summary.json
--field value ...` (CLI > scenario YAML, so overrides win), plus `--layers none` (no replay) unless the overrides or
args set layers (forwarded() passes them on when the calling task set them explicitly). Result per spec: the spec plus exit_code, wall_s,
peak_rss_mb (the child's own peak, wait4 ru_maxrss), stdout_tail, checks ([{check, pass}] from the PASS/FAIL
lines), logs (save-flight-*.npy paths), summary (the run's summary JSON, or None), timed_out.

Why subprocesses driven from one loop (not a ProcessPoolExecutor of Python workers): every run is already its
own process, so a pool of Python workers would only add one idle interpreter per slot. Parallelism is real
(separate processes, no GIL), and the parent polls /proc for memory between launches.

Threads: each child gets NUMBA_NUM_THREADS = OMP_NUM_THREADS = OPENBLAS_NUM_THREADS = MKL_NUM_THREADS = 1, so
N children use N hardware threads with no oversubscription (spec section 8).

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
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SINGLE_THREAD = {k: "1" for k in ("NUMBA_NUM_THREADS", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS",
                                  "MKL_NUM_THREADS")}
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
        self.interval, self.timeline = interval, []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    @staticmethod
    def _read():
        return Path("/proc/stat").read_text()

    def start(self):
        self.t0, self.first = time.perf_counter(), self._read()
        self._thread.start()
        return self

    def _loop(self):
        prev = self.first
        while not self._stop.wait(self.interval):
            now = self._read()
            per = busy_fractions(prev, now)
            self.timeline.append(dict(t=round(time.perf_counter() - self.t0, 3),
                                      per_core=[round(100 * x, 1) for x in per],
                                      mean=round(100 * sum(per) / len(per), 1)))
            prev = now

    def stop(self, path=None, workers=None, **extra):
        self._stop.set()
        self._thread.join()
        last = self._read()
        per = busy_fractions(self.first, last)        # whole-window average, exact (not a mean of samples)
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


def mem_available_kb():
    return _kb("/proc/meminfo", "MemAvailable")


def pool_size(threads, mem_available_kb, peak_rss_kb, reserve_kb=0, cap=None):
    """Workers = min(hardware threads, floor((MemAvailable - reserve) / per-process peak RSS), cap), at least 1."""
    by_memory = int(max(0, mem_available_kb - reserve_kb) // max(1, peak_rss_kb))
    return max(1, min(threads, by_memory, cap or threads))


# ---------------------------------------------------------------- one run
def _flag(k, v):
    if isinstance(v, bool):
        return [f"--{k}", "true" if v else "false"]
    if v is None:
        return [f"--{k}", "null"]
    if k == "fail_modules" and v == []:
        return ["--fail_modules", "[]"]
    if isinstance(v, (list, tuple)):
        return [f"--{k}", *map(str, v)]
    return [f"--{k}", str(v)]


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
    for k, v in overrides.items():
        args += _flag(k, v)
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
        status = f"/proc/{self.proc.pid}/status"
        hwm = _kb(status, "VmHWM")
        if hwm > self.hwm_kb:
            self.hwm_kb, self.t_grow = hwm, time.perf_counter()
        self.rss_kb = _kb(status, "VmRSS")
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
def run_many(specs, workers=None, folder=None, peak_rss_mb=None, reserve_mb=256, poll_s=0.1, verbose=True,
             on_done=None):
    """Run every spec; results in spec order. workers: cap (None = hardware threads); the memory rule always
    applies. folder: where cpu.json and ensemble.json go (default: the parent of the first spec's out).
    on_done(result) -> value, called in this process as each run finishes; stored as result["derived"]."""
    specs = list(specs)
    if not specs:
        return []
    folder = Path(folder if folder is not None else Path(specs[0]["out"]).parent)
    folder.mkdir(parents=True, exist_ok=True)
    threads = os.cpu_count() or 1
    reserve_kb = int(reserve_mb * 1024)
    sampler = CpuSampler().start()
    t0 = time.perf_counter()
    results, queue, running = [None] * len(specs), list(enumerate(specs)), []
    peak_kb = int(peak_rss_mb * 1024) if peak_rss_mb else None
    probe = peak_kb is None
    size = 1 if probe else pool_size(threads, mem_available_kb(), peak_kb, reserve_kb, workers)
    planned, max_live, done = size, 0, 0

    def say(msg):
        if verbose:
            print(msg, flush=True)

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
            results[r.i] = r.result()
            if on_done is not None:                     # e.g. reduce a run's log to metrics, then drop the log
                try:
                    results[r.i]["derived"] = on_done(results[r.i])
                except Exception as e:
                    results[r.i]["derived"] = {"error": f"{type(e).__name__}: {e}"}
            done += 1
            res = results[r.i]
            say(f"[{done}/{len(specs)}] {res.get('name') or res['out']}: exit {res['exit_code']}"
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
    cpu = sampler.stop(folder / "cpu.json", workers=planned, max_concurrent=max_live, runs=len(specs),
                       wall_s=round(wall, 3), serial_sum_s=round(sum(r["wall_s"] for r in results), 3),
                       peak_rss_mb=round((peak_kb or 0) / 1024, 1))
    (folder / "ensemble.json").write_text(json.dumps(dict(
        runs=len(specs), workers=planned, max_concurrent=max_live, hardware_threads=threads,
        wall_s=round(wall, 3), serial_sum_s=cpu["serial_sum_s"], mean_busy_pct=cpu["mean_busy_pct"],
        peak_rss_mb=cpu["peak_rss_mb"], failed=sum(r["exit_code"] != 0 for r in results)), indent=1) + "\n")
    say(f"ensemble: {len(specs)} runs in {wall:.1f} s on {planned} workers (sum of run times {cpu['serial_sum_s']:.1f} s), "
        f"mean CPU busy {cpu['mean_busy_pct']:.0f}% of {threads} threads")
    return results


def forwarded(cfg, skip=()):
    """{field: value} set in the calling task's scenario or on its command line, to pass on to every run of an
    ensemble (e.g. --aero analytic on a gate). Run-control and evidence fields are not forwarded."""
    from modular_uav.config.fields import FIELDS
    keep = ("task", "sim", "output_folder", "gui", "record", "print_every", "include", "plot", "live_plot",
            "save_log", "log_rate", *skip)
    return {f.name: getattr(cfg, f.name) for f in FIELDS
            if getattr(cfg, "_source", {}).get(f.name, "default") != "default"
            and f.name not in keep and not f.extra.get("evidence")}
