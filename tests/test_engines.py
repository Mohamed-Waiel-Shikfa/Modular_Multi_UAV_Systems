"""Every engine is optional: without it the others fly, choosing it says how to get it, and reports call it not run."""
import os
import shutil
import subprocess
import sys

import pytest

from modular_uav import sims
from modular_uav.config import load
from modular_uav.tasks import run
from modular_uav.utils import cluster, results

# simulate.py in a Python where one engine cannot be imported
WITHOUT = ("import runpy, sys; sys.modules[sys.argv[1]] = None; sys.argv = ['simulate.py', *sys.argv[2:]]; "
           "runpy.run_path('simulate.py', run_name='__main__')")
HOVER = ["--task", "hover", "--hover_duration", "0.1", "--hover_tol", "1", "--layers", "none"]


@pytest.mark.parametrize("hidden, other", [("mujoco", "pybullet"), ("pybullet", "mujoco"), ("isaac", "mujoco")])
def test_the_others_fly_without_it(hidden, other):
    if sims.missing(other):
        pytest.skip(sims.missing(other))
    env = {**os.environ, "UAV_ISAAC_PYTHON": ""}
    def fly(engine):
        return subprocess.run([sys.executable, "-c", WITHOUT, hidden, *HOVER, "--sim", engine], cwd=results.ROOT, env=env,
                              capture_output=True, text=True)
    assert fly(other).returncode == 0
    refused = fly(hidden)
    assert refused.returncode == 1
    (line,) = refused.stderr.splitlines()                                      # one line, no traceback
    assert line.startswith(f"config error: {hidden} is not installed here.")


@pytest.fixture
def hide(monkeypatch):
    """hide("mujoco", ...): these engines are not installed, for the rest of the test."""
    really = sims.missing
    def these(*engines):
        monkeypatch.setattr(sims, "missing", lambda e: f"{e} is hidden" if e in engines else really(e))
        sims.version.cache_clear()
    yield these
    sims.version.cache_clear()


def test_gate_reports_a_missing_engine_as_not_run(hide, tmp_path):
    def gate(*engines):
        code = run(load(["--task", "gate", "--gate_scenarios", "scenarios/hover/box.yaml", "--realism", "ideal", "--engines",
                         *engines, "--output_folder", str(tmp_path)]))
        return code, (tmp_path / "gate.md").read_text()
    hide("pybullet", "isaac")
    code, text = gate("mujoco", "pybullet")
    assert code == 0 and "**1 of 1 runs passed**, and 1 runs on pybullet were **not run**" in text
    assert "| 1/1, " in text and " s | not run |" in text and "Not run: pybullet is hidden." in text
    code, text = gate("pybullet")
    assert code == 1 and "**0 of 0 runs passed**" in text                       # nothing flown is not a pass
    hide("mujoco", "pybullet")                                                 # flown elsewhere, copied here: it counts
    code, text = gate("mujoco", "pybullet")
    assert code == 0 and "**1 of 1 runs passed**" in text and "1 results were unchanged and reused" in text


def test_scorecard_leaves_out_a_missing_engine(hide):
    from modular_uav.tasks.scorecard import cases, markdown, row
    hide("pybullet", "isaac")
    entry = dict(name="x", kind="bench", flies=True, band=[0, 1], unit="s")
    assert cases(entry, load(["--task", "scorecard", "--seeds", "0,1"])) == [("mujoco", 0), ("mujoco", 1)]
    text = markdown([row(entry, [], None)], ["pybullet is hidden"])
    assert "*not run*" in text and "Not run: pybullet is hidden." in text and "PASS" not in text


def test_cluster_job_repeats_the_command(monkeypatch):
    """The job flies the same settings, on the cluster itself, and refuses what it could not send back."""
    monkeypatch.setenv("UAV_CLUSTER_SETUP", "activate")
    here = ["--scenario", "scenarios/box/3x3.yaml", "--sim", "isaac", "--failure", "true", "--fail_modules", "0", "3"]
    script = cluster.job(load([*here, "--cluster", "true"]))
    setup, commit, command, _ = script.splitlines()[1:]
    assert (setup, commit) == ("activate", f"export UAV_COMMIT={results.commit() or ''}")
    there = load(command.split()[2:])
    assert not there.cluster and results.settings(there) == results.settings(load(here))
    for bad in (["--live_plot"], ["--output_folder", "elsewhere"]):
        with pytest.raises(SystemExit, match="cluster: true"):
            load([*here, "--cluster", "true", *bad])
    monkeypatch.setenv("UAV_CLUSTER", "")
    with pytest.raises(SystemExit, match="needs UAV_CLUSTER in local.env"):
        run(load([*here, "--cluster", "true"]))


# ---------------------------------------------------------------- the cluster, played by this computer
FAKE = {
    "ssh": """#!/bin/bash
# Runs the command here instead of there. A line in $FAKE/drop makes one call lose its connection: before the command
# ran ("before"), or after it, which is the case that could send a job twice ("after").
while [ "$1" = -o ]; do shift 2; done
[ "$1" = -O ] && exit 0
shift; drop=$(head -1 "$FAKE/drop"); echo "$*" >> "$FAKE/calls"
case "$*" in *"${drop#* }"*) [ -n "$drop" ] && { sed -i 1d "$FAKE/drop"; [ "${drop%% *}" = after ] && bash -c "$*" > /dev/null; exit 255; } ;; esac
cd "$FAKE/home" && exec bash -c "$*"
""",
    "sbatch": """#!/bin/bash
echo "$*" >> "$FAKE/sbatch"; echo x >> "$FAKE/jobs"; n=$((40 + $(wc -l < "$FAKE/jobs"))); cat > "job-$n.sh"
(sleep 0.2; SLURM_JOB_ID=$n bash "job-$n.sh" > "job-$n.log" 2>&1) > /dev/null 2>&1 & echo $n
""",
    "squeue": """#!/bin/bash
[ -e job-$3.exit ] || ls "$FAKE"/home/top/*/job-$3.exit > /dev/null 2>&1 || echo "RUNNING for 0:01 of 20:00"
""",
}


@pytest.fixture
def cluster_here(tmp_path, monkeypatch):
    """A cluster made of three small programs. drop("after sbatch", ...) loses the connection at those commands."""
    here, top = tmp_path / "repo", tmp_path / "fake"
    for folder in (here / "modular_uav", here / "scenarios", here / "docs/dev/realism", top / "home", top / "bin"):
        folder.mkdir(parents=True)
    (here / "simulate.py").write_text("")
    (here / cluster.ACCEPTED).write_text("old")
    for name, text in FAKE.items():
        (top / "bin" / name).write_text(text)
        (top / "bin" / name).chmod(0o755)
    for name in ("drop", "calls", "sbatch", "jobs"):
        (top / name).write_text("")
    for name, value in dict(FAKE=str(top), PATH=f"{top / 'bin'}:{os.environ['PATH']}", UAV_CLUSTER="host", UAV_CLUSTER_FOLDER="top",
                            UAV_CLUSTER_SBATCH="-t 00:20:00", UAV_CLUSTER_SETUP="true").items():
        monkeypatch.setenv(name, value)
    monkeypatch.setattr(results, "ROOT", here)
    monkeypatch.setattr(cluster, "PAUSE", 0)
    monkeypatch.setattr(cluster, "EVERY", 0.1)
    monkeypatch.setattr(cluster, "job", lambda cfg: "#!/bin/bash\nmkdir -p results/x; echo flown > results/x/run; "
                                                    f"echo new > {cluster.ACCEPTED}; echo 0 > job-$SLURM_JOB_ID.exit\n")
    return here, top, lambda *lines: (top / "drop").write_text("\n".join(lines) + "\n")


@pytest.mark.skipif(shutil.which("rsync") is None, reason="needs rsync")
def test_cluster_survives_dropped_connections(cluster_here):
    """Lost while copying, just after the job was accepted, and while waiting: one job, and its results come back."""
    here, top, drop = cluster_here
    drop("before rsync", "after sbatch", "before until", "before rsync")
    bench = ["--scenario", "scenarios/realism/testbench.yaml", "--cluster", "true", "--cluster_options", "-t 03:00:00"]
    assert run(load(bench)) == 0
    assert (top / "drop").read_text().strip() == "", "a drop did not happen"
    assert (here / "results/x/run").read_text() == "flown\n" and (here / cluster.ACCEPTED).read_text() == "new\n"
    sent, = (top / "sbatch").read_text().splitlines()                          # sent once
    assert sent.endswith("-t 00:20:00 -t 02:00:00 --mem=32G --cpus-per-task=16 -t 03:00:00")     # the last -t counts


@pytest.mark.skipif(shutil.which("rsync") is None, reason="needs rsync")
def test_cluster_job_collected_later(cluster_here, capsys):
    here, top, drop = cluster_here
    assert (results.PACKAGE.parent / cluster.RECORDED).is_dir(), "the recordings lie somewhere else now"
    before = cluster.fingerprint()
    (here / cluster.RECORDED).mkdir(parents=True)
    (here / cluster.RECORDED / "replay.xz").write_text("30 MB")
    (here / cluster.RECORDED).with_suffix(".js").write_text("")
    assert cluster.fingerprint() != before
    flight = ["--scenario", "scenarios/box/pair.yaml", "--cluster", "true", "--cluster_wait", "false"]
    assert run(load(flight)) == 0
    there, = (top / "home/top").glob("*/modular_uav/viz/replay")
    assert [f.name for f in there.iterdir()] == ["gallery.js"]                   # the pages, without their recordings
    assert "--cluster_collect 41" in capsys.readouterr().out and not (here / "results").exists()
    assert run(load(["--cluster_collect", "41"])) == 0 and (here / "results/x/run").is_file()
    with pytest.raises(SystemExit, match="job 7 was not sent from this project"):
        run(load(["--cluster_collect", "7"]))
    drop("before mkdir")
    with pytest.raises(SystemExit, match="cannot be reached, and no job was sent"):
        run(load(flight))
    assert len((top / "jobs").read_text().split()) == 1


def test_long_studies_do_not_start_here(monkeypatch):
    """498 flights are refused before the first one, except on the cluster or when the limit is raised."""
    from modular_uav.evidence.ensemble import refuse_if_long
    monkeypatch.delenv("SLURM_JOB_ID", raising=False)
    many, few = [dict(sim="mujoco", overrides={})] * 498, [dict(sim="mujoco", overrides={"realism": "ideal"})] * 20
    with pytest.raises(SystemExit, match="(?s)498 flights.*--cluster true"):
        refuse_if_long(many, 10)
    refuse_if_long(few, 10)
    refuse_if_long(many, None)
    with pytest.raises(SystemExit, match="ensemble_limit"):
        run(load(["--scenario", "scenarios/realism/testbench.yaml", "--ensemble_workers", "1", "--output_folder", "results/none"]))
    monkeypatch.setenv("SLURM_JOB_ID", "1")
    refuse_if_long(many, 10)
