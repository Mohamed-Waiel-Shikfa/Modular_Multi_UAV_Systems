"""cluster: true. Send this run to a Slurm cluster, wait for it, and copy its results back (docs/cluster.md).

The code goes into a folder named by its contents, so a job never sees a later change. Everything runs through one ssh
connection, because login machines block a computer that opens many. When it drops it is opened again, and a job is never
sent twice. cluster_wait: false sends the job off; cluster_collect brings the results of a job back by its number.
Names, folders and job options come from utils/machine.py: the repository holds none of them. Ctrl-C cancels the job.
"""
import contextlib
import hashlib
import shlex
import subprocess
import tempfile
import time
import uuid

from modular_uav.utils import results
from modular_uav.utils.machine import setting

ACCEPTED = "docs/dev/realism/accepted.json"                          # what a test bench is compared with, and may replace
RECORDED = "modular_uav/viz/replay/gallery"                          # the flights that come with the pages: 30 MB that no run reads, so they stay here
BACK = ("results", ACCEPTED)                                         # everything it may write
# Time, memory and processor cores of a study of many flights. One flight takes the options of local.env as they are.
ROOM = {"testbench": "-t 02:00:00 --mem=32G --cpus-per-task=16", "gate": "-t 02:00:00 --mem=32G --cpus-per-task=16",
        "scorecard": "-t 01:00:00 --mem=32G --cpus-per-task=16", "ablation": "-t 06:00:00 --mem=32G --cpus-per-task=16", "batch": "-t 01:00:00 --mem=32G",
        "real_flights": "-t 01:00:00 --mem=32G --cpus-per-task=16"}
LOST = {255, 10, 12, 30, 35}                                         # exit codes of ssh and rsync without a connection
TRIES, PAUSE, EVERY = 20, 30, 10                                     # how often to connect again, s in between; s between two looks

# The job's number is kept in a file, so asking again after a dropped connection does not send the job again.
SUBMIT = "cd {folder} && {{ [ -s {token} ] || sbatch --parsable --output=job-%j.log {options} > {token}; }} && cat {token}"
FIND = "grep -lx {number} {top}/*/sent-*"
STATE = 'squeue -h -j {number} -o "%T for %M of %l" 2>&1 | grep -v "Invalid job id"'
# Until the job leaves the queue. `sbatch --wait` would notice the end minutes late. No exit code: Slurm stopped the job.
WAIT = ("cd {folder} && until [ -e job-{number}.exit ] || [ -z \"$(" + STATE + ")\" ]; do sleep {every}; done; "
        "exit $(cat job-{number}.exit 2>/dev/null || echo 1)")


def needed(name):
    value = setting(name)
    if not value:
        raise SystemExit(f"config error: cluster: true needs {name} in local.env (docs/cluster.md)")
    return value


def sent():
    """Everything a run reads. The user's own drones and experiments are there only once there is one."""
    return ["modular_uav", "scenarios", "simulate.py", ACCEPTED, *(x for x in ("my_drones", "my_experiments") if (results.ROOT / x).is_dir())]


def fingerprint():
    """Short hash of everything that is sent."""
    digest = hashlib.sha256()
    for top in sent():
        path = results.ROOT / top
        for f in sorted(path.rglob("*")) if path.is_dir() else [path]:
            if f.is_file() and "__pycache__" not in f.parts and results.ROOT / RECORDED not in f.parents:
                digest.update(f"{f.relative_to(results.ROOT)}\0".encode() + f.read_bytes())
    return digest.hexdigest()[:10]


def job(cfg):
    """The shell script of the job, run from the folder the code was copied to."""
    given = {name: getattr(cfg, name) for name, source in cfg._source.items()
             if source == "cli" and not name.startswith("cluster")}
    words = (["--scenario", cfg.scenario] if cfg.scenario else []) + results.flags({**given, "cluster": False})
    return "\n".join(["#!/bin/bash", needed("UAV_CLUSTER_SETUP"), f"export UAV_COMMIT={results.commit() or ''}",
                      "python simulate.py " + shlex.join(words), "echo $? > job-$SLURM_JOB_ID.exit"]) + "\n"


class Connection:
    """One ssh connection to the login machine, shared by every command."""

    def __init__(self, folder):
        self.host, self.number = needed("UAV_CLUSTER"), None
        self.ssh = ["ssh", "-o", "ControlMaster=auto", "-o", f"ControlPath={folder}/ssh", "-o", "ControlPersist=60",
                    "-o", "ServerAliveInterval=30", "-o", "ConnectTimeout=30"]

    def _run(self, words, tries, **options):
        for n in range(tries):
            done = subprocess.run(words, text=True, **options)
            if done.returncode not in LOST:
                return done
            if n + 1 < tries:
                print("cluster: the connection dropped, trying again", flush=True)
                time.sleep(PAUSE)
        if self.number:
            raise SystemExit(f"cluster: lost the connection. Job {self.number} goes on there. Bring its results back with\n"
                             f"  python simulate.py --cluster_collect {self.number}")
        raise SystemExit("cluster: the login machine cannot be reached, and no job was sent. Does the cluster need a VPN?")

    def __call__(self, command, tries=TRIES, **options):
        """Run a shell command there -> CompletedProcess."""
        return self._run([*self.ssh, self.host, command], tries, **options)

    def copy(self, *words):
        """rsync, from the top of the repository."""
        done = self._run(["rsync", "-aR", "--partial", "--exclude", "__pycache__", "--exclude", f"/{RECORDED}", "-e", shlex.join(self.ssh), *words],
                         TRIES, cwd=results.ROOT)
        if done.returncode:
            raise SystemExit(f"cluster: rsync failed with exit code {done.returncode} (see above)")

    def close(self):
        subprocess.run([*self.ssh, "-O", "exit", self.host], stderr=subprocess.DEVNULL)


def send(cfg, there):
    """Copy the code and submit the job -> its folder."""
    options, script = " ".join((needed("UAV_CLUSTER_SBATCH"), ROOM.get(cfg.task, ""), cfg.cluster_options)), job(cfg)
    folder = f"{needed('UAV_CLUSTER_FOLDER')}/{fingerprint()}"
    if there(f"mkdir -p {folder}/results", tries=1).returncode:
        raise SystemExit(f"cluster: could not make {folder} there (see above)")
    there.copy(*sent(), f"{there.host}:{folder}/")
    reply = there(SUBMIT.format(folder=folder, token=f"sent-{uuid.uuid4().hex[:8]}", options=options), input=script,
                  stdout=subprocess.PIPE)
    there.number = reply.stdout.strip()
    if reply.returncode or not there.number:
        raise SystemExit("cluster: the job was not accepted (see above)")
    print(f"cluster: job {there.number} submitted", flush=True)
    return folder


def find(number, there):
    """The folder of a job that was sent earlier, from this computer or another one."""
    top = needed("UAV_CLUSTER_FOLDER")
    found = there(FIND.format(number=number, top=top), tries=1, stdout=subprocess.PIPE).stdout.split()
    if not found:
        raise SystemExit(f"cluster: job {number} was not sent from this project")
    there.number = number
    return found[0].rpartition("/")[0]


def run(cfg):
    with tempfile.TemporaryDirectory() as tmp, contextlib.closing(Connection(tmp)) as there:
        collected = cfg.cluster_collect is not None
        folder = find(cfg.cluster_collect, there) if collected else send(cfg, there)
        number = there.number
        if not cfg.cluster_wait:
            state = there(STATE.format(number=number), stdout=subprocess.PIPE).stdout.strip().lower()
            if state or not collected:
                print(f"cluster: job {number} is {state or 'on its way'}. Bring its results back with\n"
                      f"  python simulate.py --cluster_collect {number}")
                return 0
        try:
            code = there(WAIT.format(folder=folder, number=number, every=EVERY)).returncode
        except KeyboardInterrupt:
            if not collected:                                        # a job that was sent off goes on
                there(f"scancel {number}", tries=1)
            raise
        there(f"cat {folder}/job-{number}.log")
        there.copy("--update", *(f"{there.host}:{folder}/./{path}" for path in BACK), "./")
    print(f"cluster: job {number} ended with exit code {code}; its results are in {results.RESULTS}/")
    return code
