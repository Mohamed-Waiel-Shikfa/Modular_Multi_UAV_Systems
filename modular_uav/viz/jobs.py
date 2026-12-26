"""Runs launched from the Fly page: one subprocess of the master script per job, in memory, thread-safe.

    python simulate.py --scenario <simulate_dir>/<run>/scenario.yaml --output_folder <simulate_dir>/<run>
                       --summary_json <simulate_dir>/<run>/summary.json --gui false --plot false --live_plot false
                       --plume off
cwd: the codebase root; stdout and stderr (unbuffered) go to <run>/stdout.log, whose first line is the command.
The run folder is the slug of the run's name under simulate_dir (-2, -3, ... when taken); its scenario.yaml is the
record of what ran and its run.json {"name", "created"} holds the human name, which is the run's title in the gallery,
the jobs panel and the viewer (stored_name). The forced flags keep a run
headless (no window may open on the server); they override the YAML because a flag beats the file.

Progress: the run prints a status line "t= 3.50s ..." every print_every s of sim time (dock/mission.py,
tasks/hover.py). progress = last t / planned_s, planned_s from the preview's plan (viz/preview.py); several engines fly
it one after the other, each its share of the bar. No status lines (print_every 0) or no plan: progress is null.
A test of a drone (task: drone, kind "drone") counts flights instead, `flight 12 of 78`, and leaves drone.json. One scenario flown many
times (task: batch, kind "many") counts them as well, `16 of 64 flown`, and says between two such lines how far those in the air are.
Status: running, passed (exit 0), failed (exit != 0), cancelled (by the page), error (could not start).
"""
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]                # codebase/: simulate.py and scenarios/
STATUS_T = re.compile(r"t=\s*([0-9]+(?:\.[0-9]+)?)s")
FLIGHT = re.compile(r"flight (\d+) of (\d+)")
AT_ONCE, FLOWN = re.compile(r"^(\d+) flights on .*, up to (\d+) at once"), re.compile(r"(\d+) of \d+ flown")
FORCED = ["--gui", "false", "--plot", "false", "--live_plot", "false", "--plume", "off"]
TAIL_BYTES = 16384


def slug(text, fallback="run"):
    s = re.sub(r"[^a-z0-9]+", "-", str(text or "").lower()).strip("-")
    return s[:48].strip("-") or fallback


def stored_name(folder):
    """The human name a run of the Fly page was given (run.json in the run folder or the folder above a per-backend
    replay), or None."""
    for f in (Path(folder), Path(folder).parent):
        try:
            name = json.loads((f / "run.json").read_text()).get("name")
        except (OSError, ValueError, AttributeError):
            continue
        if isinstance(name, str) and name.strip():
            return name.strip()
    return None


def read_tail(path, lines=20):
    """Last lines of a text file (reads at most TAIL_BYTES)."""
    try:
        with open(path, "rb") as fh:
            fh.seek(0, 2)
            size = fh.tell()
            fh.seek(max(0, size - TAIL_BYTES))
            text = fh.read().decode("utf-8", "replace")
    except OSError:
        return []
    out = text.splitlines()
    if size > TAIL_BYTES:
        out = out[1:]                                      # first line is probably cut
    return [ln.replace("\x1b", "") for ln in out[-lines:]]


class Job:
    def __init__(self, name, folder, planned_s, passes, kind="flight"):
        self.id = uuid.uuid4().hex[:10]
        self.name, self.folder, self.planned_s, self.passes = name, Path(folder), planned_s, passes
        self.kind, self.status, self.exit_code, self.error = kind, "running", None, None
        self.started, self.ended = time.time(), None
        self.proc, self.run_id, self.cancelled = None, None, False

    @property
    def log(self):
        return self.folder / "stdout.log"

    def sim_progress(self, tail):
        """(sim_t of the current pass, progress 0..1 or None) from the status lines in the log tail."""
        times = [float(m.group(1)) for ln in tail for m in [STATUS_T.search(ln)] if m]
        sim_t = times[-1] if times else None
        if self.status == "passed":
            return sim_t, 1.0
        if sim_t is None or not self.planned_s:
            return sim_t, None
        k = sum("===== mujoco =====" in ln for ln in read_tail(self.log, 400)) if self.passes > 1 else 0
        return sim_t, min(1.0, (k + min(sim_t / self.planned_s, 1.0)) / self.passes)

    def as_dict(self):
        tail = read_tail(self.log, 20)
        sim_t, progress = self.sim_progress(tail)
        end = self.ended or time.time()
        if self.kind == "drone":
            return self.drone_test(tail, end)
        many = self.many_flights() if self.kind == "many" else {}
        return dict(id=self.id, kind=self.kind, name=self.name, folder=str(self.folder), run_id=self.run_id, status=self.status,
                    started=round(self.started, 3), wall_s=round(end - self.started, 1), sim_t=sim_t,
                    planned_s=self.planned_s, progress=progress, exit_code=self.exit_code,
                    log_tail=tail + ([f"error: {self.error}"] if self.error else [])) | many

    def many_flights(self):
        """How far the flights of a batch are, and in the end how many held."""
        log, count, room, done, t = read_tail(self.log, 400), 0, 0, 0, 0.0
        for line in log:
            if m := AT_ONCE.search(line):
                count, room = map(int, m.groups())
            elif m := FLOWN.search(line):
                done, t = int(m[1]), 0.0
            elif m := STATUS_T.search(line):
                t = float(m[1])
        out = dict(flown=done, count=count, progress=(done + min(room, count - done) * min(t / self.planned_s, 1)) / count if count and self.planned_s else None)
        if self.ended:
            try:
                s = json.loads((self.folder / "summary.json").read_text())
                out |= dict(passed=s["passed"], end=f"{s['passed']} of {s['flown']} held")
            except (OSError, ValueError, KeyError):
                pass
        return out

    def drone_test(self, tail, end):
        steps = [m for ln in tail for m in [FLIGHT.search(ln)] if m]
        try:
            test = json.loads((self.folder / "drone.json").read_text()) if self.ended else None
        except (OSError, ValueError):
            test = None
        return dict(id=self.id, kind=self.kind, name=self.name, status=self.status, wall_s=round(end - self.started, 1), step=[int(x) for x in steps[-1].groups()] if steps else None,
                    test=test, exit_code=self.exit_code, log_tail=tail + ([f"error: {self.error}"] if self.error else []))


class Jobs:
    """The job registry of one server. locate(folder) -> gallery run id or None (set when a job ends)."""

    def __init__(self, root_dir, locate=None):
        self.root_dir = Path(root_dir).resolve()
        self.locate = locate or (lambda folder: None)
        self._jobs, self._lock = {}, threading.Lock()

    def folder_for(self, name, inside=None):
        base = Path(inside or self.root_dir) / slug(name)
        folder, n = base, 2
        while folder.exists():
            folder, n = Path(f"{base}-{n}"), n + 1
        return folder

    def start(self, yaml_text, name, planned_s=None, passes=1, inside=None, kind="flight"):
        """Write the scenario into a fresh run folder, in root_dir or `inside` another folder, and launch the master script on it."""
        with self._lock:
            folder = self.folder_for(name, inside)
            folder.mkdir(parents=True)
        job = Job(name, folder, planned_s, passes, kind)
        (folder / "run.json").write_text(json.dumps({"name": str(name), "created": round(job.started, 3)}) + "\n")
        scenario = folder / "scenario.yaml"
        scenario.write_text(yaml_text if yaml_text.endswith("\n") else yaml_text + "\n")
        rel = lambda p: os.path.relpath(p, ROOT) if ROOT in Path(p).parents else str(p)   # noqa: E731 (short titles)
        cmd = [sys.executable, "simulate.py", "--scenario", rel(scenario), "--output_folder", rel(folder),
               "--summary_json", rel(folder / "summary.json"), *FORCED]
        try:
            with open(job.log, "w") as log:
                log.write("$ " + " ".join(cmd) + "\n")
                log.flush()
                job.proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                            env={**os.environ, "PYTHONUNBUFFERED": "1"}, start_new_session=True)
        except OSError as e:
            job.status, job.error, job.ended = "error", str(e), time.time()
        with self._lock:
            self._jobs[job.id] = job
        if job.proc:
            threading.Thread(target=self._wait, args=(job,), daemon=True).start()
        return job.as_dict()

    def _wait(self, job):
        code = job.proc.wait()
        job.ended, job.exit_code = time.time(), code
        job.status = "cancelled" if job.cancelled else "passed" if code == 0 else "failed"
        try:
            job.run_id = self.locate(job.folder)
        except Exception:                                  # noqa: BLE001 (no link, the job still ends)
            job.run_id = None

    def list(self):
        with self._lock:
            jobs = sorted(self._jobs.values(), key=lambda j: j.started, reverse=True)
        for j in jobs:                                     # a run indexed after it ended (gallery cache)
            if j.status in ("passed", "failed") and j.run_id is None and j.ended and time.time() - j.ended < 30:
                try:
                    j.run_id = self.locate(j.folder)
                except Exception:                          # noqa: BLE001
                    pass
        return [j.as_dict() for j in jobs]

    def get(self, job_id):
        with self._lock:
            return self._jobs.get(job_id)

    def cancel(self, job_id, grace=3.0):
        """Terminate a running job's process group (SIGTERM, SIGKILL after grace s)."""
        job = self.get(job_id)
        if job is None:
            return None
        if job.status == "running" and job.proc and job.proc.poll() is None:
            job.cancelled = True
            try:
                os.killpg(job.proc.pid, signal.SIGTERM)
                job.proc.wait(timeout=grace)
            except subprocess.TimeoutExpired:
                os.killpg(job.proc.pid, signal.SIGKILL)
                job.proc.wait()
            except ProcessLookupError:
                pass
            for _ in range(50):                            # let _wait record the end
                if job.ended:
                    break
                time.sleep(0.01)
        return job.as_dict()

    def shutdown(self):
        """Stop every running job (the server is going away)."""
        for j in list(self._jobs.values()):
            if j.status == "running":
                self.cancel(j.id, grace=1.0)
