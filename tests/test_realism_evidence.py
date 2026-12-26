"""Evidence harness (Task 7): ensemble runner, CPU proof, run summary, scorecard, ablation, gate.

The ablation design reads the named model effects from the configuration registry.
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from modular_uav.config import load
from modular_uav.config.fields import EFFECTS
from modular_uav.tasks import run

ROOT = Path(__file__).resolve().parents[1]


# ---------------------------------------------------------------- ensemble and CPU proof
STAT_A = """cpu  100 0 100 800 0 0 0 0 0 0
cpu0 50 0 50 400 0 0 0 0 0 0
cpu1 50 0 50 400 0 0 0 0 0 0
intr 1 2 3
"""
STAT_B = """cpu  400 0 200 1000 0 0 0 0 0 0
cpu0 250 0 50 400 0 0 0 0 0 0
cpu1 150 0 150 600 0 0 0 0 0 0
intr 1 2 3
"""


@pytest.mark.timing
def test_cpu_sampler_reads_proc_stat(tmp_path):
    from modular_uav.evidence.ensemble import CpuSampler, busy_fractions, parse_proc_stat
    cores = parse_proc_stat(STAT_A)
    assert sorted(cores) == [0, 1]                       # the aggregate "cpu" line is not a core
    busy = busy_fractions(STAT_A, STAT_B)
    assert busy == pytest.approx([1.0, 0.5])             # cpu0: 200 busy of 200; cpu1: 200 busy of 400
    # the real /proc/stat: one value per hardware thread, a timeline, and cpu.json on disk
    s = CpuSampler(interval=0.1).start()
    t = time.perf_counter()
    while time.perf_counter() - t < 0.5:                  # keep one core busy
        sum(i * i for i in range(1000))
    out = s.stop(tmp_path / "cpu.json", workers=1)
    assert len(out["per_core_busy_pct"]) == len(os.sched_getaffinity(0))
    assert 0 < out["mean_busy_pct"] <= 100 and len(out["timeline"]) >= 2
    assert sum(out["per_core_busy_pct"]) > 50            # the busy loop shows up (the scheduler may move it between cores)
    assert json.loads((tmp_path / "cpu.json").read_text())["workers"] == 1


def test_pool_size_respects_memory():
    from modular_uav.evidence.ensemble import mem_available_kb, pool_size
    assert pool_size(16, 3_000_000, 400_000) == 7         # floor(3.0 GB / 0.4 GB)
    assert pool_size(16, 64_000_000, 200_000) == 16       # capped by hardware threads
    assert pool_size(16, 3_000_000, 400_000, reserve_kb=600_000) == 6
    assert pool_size(16, 100_000, 400_000) == 1           # always at least one
    assert pool_size(16, 64_000_000, 200_000, cap=4) == 4
    assert mem_available_kb() > 0


def test_cli_args_and_check_parsing():
    from modular_uav.evidence.ensemble import cli_args, parse_checks
    args = cli_args(dict(scenario="scenarios/hover/tetra.yaml", sim="mujoco", out="o",
                         overrides={"seed": 3, "gui": False, "hover_target": [0, 0, 1], "freq": None}))
    s = " ".join(args)
    assert "--scenario scenarios/hover/tetra.yaml --sim mujoco --output_folder o" in s
    assert "--seed 3" in s and "--gui false" in s and "--hover_target 0 0 1" in s and "--freq null" in s
    text = "t=1\n  [PASS] all 4 modules snapped\n\n[a] \n  [FAIL] landed upright and at rest\n"
    assert parse_checks(text) == [{"check": "all 4 modules snapped", "pass": True},
                                  {"check": "landed upright and at rest", "pass": False}]


def test_run_many_runs_in_parallel_and_writes_cpu_json(tmp_path):
    from modular_uav.evidence.ensemble import run_many
    specs = [dict(scenario="scenarios/hover/tetra.yaml", out=str(tmp_path / f"r{i}"), args=["--print_config"],
                  overrides={"hover_duration": 3.5 + i}, timeout=120) for i in range(3)]
    res = run_many(specs, workers=2, folder=tmp_path, peak_rss_mb=100)
    assert [r["exit_code"] for r in res] == [0, 0, 0]
    assert all(r["wall_s"] > 0 and r["stdout_tail"] for r in res)
    assert all(f"hover_duration: {3.5 + i}\n" in (tmp_path / f"r{i}/stdout.log").read_text() for i in range(3))
    assert all(r["peak_rss_mb"] > 10 for r in res)
    cpu = json.loads((tmp_path / "cpu.json").read_text())
    assert cpu["workers"] == 2 and len(cpu["per_core_busy_pct"]) == len(os.sched_getaffinity(0))
    assert json.loads((tmp_path / "ensemble.json").read_text())["runs"] == 3


# ---------------------------------------------------------------- run summary
def test_summary_json_written(tmp_path):
    import subprocess
    path = tmp_path / "summary.json"
    r = subprocess.run([sys.executable, "simulate.py", "--scenario", "scenarios/hover/tetra.yaml", "--sim", "mujoco",
                        "--hover_duration", "1", "--hover_tol", "1", "--output_folder", str(tmp_path),
                        "--summary_json", str(path), "--seed", "5"],
                       cwd=ROOT, capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    s = json.loads(path.read_text())
    assert s["task"] == "hover" and s["sim"] == "mujoco" and s["seed"] == 5 and s["exit_code"] == 0
    assert all(s["checks"].values()) and s["wall_s"] > 0
    assert s["realism_fields"]["realism"] == "full" and "summary_json" not in s["realism_fields"]
    assert "diagnostics" in s and s["missions"][0]["phases"]["HOVER"][1] >= 0.9


# ---------------------------------------------------------------- flight metrics
def test_flight_metrics_from_synthetic_log():
    from modular_uav.evidence.flight_metrics import band_power, metrics
    fs, T = 240.0, 20.0
    t = np.arange(int(T * fs)) / fs
    a = 1e-3                                             # 1 mm at 10 Hz on x
    x = a * np.sin(2 * np.pi * 10 * t)
    assert band_power(x, fs, 1, 50) == pytest.approx(a ** 2 / 2, rel=0.05)
    assert band_power(x, fs, 20, 50) < 0.01 * a ** 2
    states = np.zeros((1, 16, t.size))                   # Logger's stored layout: pos, vel, rpy, rates, rpm
    states[0, 0], states[0, 2] = x, 1.0
    states[0, 12:16] = 15000.0
    controls = np.zeros((1, 12, t.size))
    controls[0, 2] = 1.0
    log = dict(timestamps=t[None], states=states, controls=controls)
    summary = {"task": "hover", "hover_duration": T, "wall_s": 1.0, "diagnostics": {},
               "missions": [{"log": {}, "phases": {}}]}
    m = metrics(summary, log)
    assert m["tracking_rmse_mm"] == pytest.approx(1e3 * a / np.sqrt(2), rel=0.02)
    assert m["hover_jitter_mm"] == pytest.approx(1e3 * a / np.sqrt(2), rel=0.02)
    assert m["pos_psd_mm2"] == pytest.approx(1e6 * a ** 2 / 2, rel=0.05)
    assert m["motor_cmd_cv"] == pytest.approx(0.0) and m["wall_s"] == 1.0
    assert np.isnan(m["dock_time_s"])


# ---------------------------------------------------------------- scorecard
def bench_fake(cfg):
    """Give the scorecard both a full and a quiet measurement."""
    from modular_uav.config.resolve import effects
    noisy = "thrust_noise" in effects(cfg, "actuator_effects")
    return dict(value=0.072 * (1 + noisy / 100), unit="s", series={"step": [0.0, 0.5, 1.0]})


def test_scorecard_entry_pass_fail_band():
    from modular_uav.config.loader import load
    from modular_uav.tasks.scorecard import evaluate_bench, judge
    assert judge(0.072, [0.070, 0.074]) is True
    assert judge(0.080, [0.070, 0.074]) is False
    assert judge(0.070, [0.070, 0.074]) is True             # band edges are inside
    assert judge(None, [0.070, 0.074]) is None and judge(1.0, None) is None
    assert judge(float("nan"), [0, 1]) is False
    cfg = load([])
    ok = evaluate_bench(dict(name="fake", kind="bench", call="tests.test_realism_evidence:bench_fake",
                             band=[0.070, 0.074]), cfg)
    assert ok["status"] == "measured" and ok["pass"] is True
    assert ok["value"] == pytest.approx(0.07272) and ok["physics_only"] == pytest.approx(0.072)
    assert len(ok["runs"]) == 3 and ok["inside"] == 3                                      # one per seed
    bad = evaluate_bench(dict(name="fake", kind="bench", call="tests.test_realism_evidence:bench_fake",
                              band=[0.0, 0.07]), cfg)
    assert bad["pass"] is False
    for call in ("modular_uav.physics.actuators:bench_does_not_exist", "modular_uav.no_such_module:bench_x"):
        r = evaluate_bench(dict(name="missing", kind="bench", call=call, band=[0, 1]), cfg)
        assert r["status"] == "not available yet" and r["pass"] is None


def test_scorecard_entry_passes_only_if_every_run_does(monkeypatch):
    monkeypatch.setattr("modular_uav.sims.missing", lambda engine: None)
    from modular_uav.config.loader import load
    from modular_uav.tasks.scorecard import cases, markdown, row
    entry = dict(name="x", kind="bench", flies=True, band=[0, 1], unit="s")
    todo = cases(entry, load(["--task", "scorecard", "--seeds", "0,1", "--engines", "mujoco,pybullet"]))
    assert todo == [("mujoco", 0), ("mujoco", 1), ("pybullet", 0), ("pybullet", 1)]
    r = row(entry, [(c, dict(status="measured", value=v)) for c, v in zip(todo, (0.2, 0.4, 0.6, 1.2))], None)
    assert (r["value"], r["low"], r["high"], r["inside"], r["pass"]) == (pytest.approx(0.6), 0.2, 1.2, 3, False)
    text = markdown([r])
    assert "0.6 s, 0.2 to 1.2 | FAIL 3/4" in text and "pybullet seed 1: 1.2" in text
    r = row(entry, [(todo[0], dict(status="measured", value=0.5)), (todo[1], dict(status="error", error="crashed"))], None)
    assert r["pass"] is False and "seed 1: crashed" in markdown([r])           # a run that broke is not a pass


def test_scorecard_registry_is_a_valid_scenario():
    from modular_uav.config.loader import load
    cfg = load(["--scenario", "scenarios/realism/scorecard.yaml"])
    assert cfg.task == "scorecard" and len(cfg.scorecard_entries) >= 12
    for e in cfg.scorecard_entries:
        assert {"name", "kind", "target", "band", "unit", "source", "real_test"} <= set(e), e
        assert e["kind"] in ("bench", "flight") and ("call" in e if e["kind"] == "bench" else Path(e["scenario"]).is_file())


# ---------------------------------------------------------------- ablation
def test_ablation_design_counts():
    """Every effect-list entry plus wind and weld breakaway is left out of full and added into none; -noise drops
    the scorecard's physics-only noise sources; the ideal reference runs once per scenario."""
    from modular_uav.tasks.ablation import EFFECT_FIELD, EXTRA, design, flown
    from modular_uav.tasks.scorecard import QUIET
    eff = [*EFFECT_FIELD, *EXTRA]
    assert len(EFFECT_FIELD) == sum(len(names) for names in EFFECTS.values())
    assert flown("scenarios/box/3x3.yaml:fail") == (Path("scenarios/box/3x3.yaml"), {"failure": True})
    assert all(flown(s)[0].is_file() for s in load(["--scenario", "scenarios/realism/ablation.yaml"]).ablation_scenarios)
    seeds, scenarios = [0, 1, 2], ["a.yaml", "b.yaml"]
    runs = design(eff, seeds, scenarios)
    assert len(runs) == len(scenarios) * (1 + len(seeds) * (3 + 2 * len(eff)))
    for scenario in scenarios:
        variants = {(r["variant"], r["seed"]): r["overrides"] for r in runs if r["scenario"] == scenario}
        assert variants["ideal", None]["realism"] == "ideal"
        for seed in seeds:
            full, none = variants["full", seed], variants["none", seed]
            assert all(full[field] == ["all"] for field in EFFECTS) and (full["wind"], full["bushing_break"]) == ("ou", True)
            assert all(none[field] == ["none"] for field in EFFECTS) and (none["wind"], none["bushing_break"]) == ("off", False)
            for effect, field in EFFECT_FIELD.items():
                assert variants["-" + effect, seed][field] == ["-" + effect]
                assert variants["+" + effect, seed][field] == [effect]
                for other in EFFECTS.keys() - {field}:
                    assert variants["-" + effect, seed][other] == ["all"]
                    assert variants["+" + effect, seed][other] == ["none"]
            assert variants["-wind", seed]["wind"] == "off" and variants["+wind", seed]["wind"] == "ou"
            assert variants["-weld_break", seed]["bushing_break"] is False
            assert variants["+weld_break", seed]["bushing_break"] is True
            noise = variants["-noise", seed]
            assert {f: set(x.lstrip("-") for x in noise[f]) for f in QUIET} == QUIET


def test_ablation_ranking_finds_the_big_effect():
    from modular_uav.tasks.ablation import aggregate
    rng = np.random.default_rng(0)
    rows = [dict(scenario="a", variant="ideal", seed=None, metrics=dict(m1=0.0, m2=1.0))]
    for s in range(6):
        base = dict(m1=10 + rng.normal(0, 0.1), m2=1 + rng.normal(0, 0.01))
        rows += [dict(scenario="a", variant="full", seed=s, metrics=base),
                 dict(scenario="a", variant="none", seed=s, metrics=dict(m1=0.0, m2=1.0)),
                 dict(scenario="a", variant="-big", seed=s, metrics=dict(base, m1=1.0)),
                 dict(scenario="a", variant="+big", seed=s, metrics=dict(m1=9.0, m2=1.0)),
                 dict(scenario="a", variant="-small", seed=s, metrics=dict(base, m1=base["m1"] - 0.5)),
                 dict(scenario="a", variant="+small", seed=s, metrics=dict(m1=0.4, m2=1.0))]
    table = aggregate(rows, ["big", "small"], ["m1", "m2"])
    order = [r["effect"] for r in table["ranking"]]
    assert order.index("big") < order.index("small")
    big = next(r for r in table["ranking"] if r["effect"] == "big")
    lo, hi = big["metrics"]["m1"]["loo"]["ci95"]
    assert lo <= big["metrics"]["m1"]["loo"]["mean_abs"] <= hi
    assert big["metrics"]["m1"]["loo"]["mean_abs"] == pytest.approx(9 / 10, rel=0.05)  # normalised by realism


# ---------------------------------------------------------------- gate
def test_gate_discovers_the_end_to_end_scenarios():
    from modular_uav.tasks.gate import DEFAULT_PATTERNS, discover
    found = [p.as_posix() for p in discover(DEFAULT_PATTERNS)]
    assert "scenarios/tetra/4.yaml" in found and "scenarios/box/3x3.yaml" in found
    assert "scenarios/world/zoo.yaml" in found and "scenarios/hover/tetra.yaml" in found
    assert not any(p.endswith("master.yaml") or "/physics/" in p or "/realism/" in p
                   for p in found)
    assert len(found) == len(set(found))
    tetra = [p.as_posix() for p in discover(["scenarios/tetra/*.yaml"])]
    assert len(tetra) == 3 and "scenarios/tetra/master.yaml" not in tetra
    assert len(found) == 26 + 2 + 3                      # 25 layouts and box/brushless, world/paper and zoo, hover/{none,box,tetra}


def test_gate_expands_layouts_into_variants_and_runs_the_rest_once():
    from pathlib import Path

    from modular_uav.tasks.gate import expand
    runs = expand([Path("scenarios/box/3x3.yaml"), Path("scenarios/world/zoo.yaml"), Path("scenarios/hover/box.yaml")],
                  ["base", "circle", "fail"])
    assert [r[2] for r in runs] == ["box_3x3_base", "box_3x3_circle", "box_3x3_fail", "world_zoo", "hover_box"]
    assert [r[4] for r in runs] == [{}, {"circle": True}, {"failure": True}, {}, {}]
    assert runs[2][3] == "scenarios/box/3x3.yaml \u00b7 fail" and runs[3][3] == "scenarios/world/zoo.yaml"
    assert [r[2] for r in expand([Path("scenarios/tetra/4.yaml")], ["fail"])] == ["tetra_4_fail"]
    with pytest.raises(ValueError):
        expand([Path("scenarios/box/3x3.yaml")], ["nope"])


def test_seeds_repeat_only_what_is_random():
    from modular_uav.config.loader import load
    from modular_uav.evidence.ensemble import seeds
    gate = ["--task", "gate"]
    assert seeds(load(gate)) == [0, 1, 2]
    assert seeds(load([*gate, "--realism", "ideal"])) == [0]                    # nothing random to repeat
    assert seeds(load([*gate, "--seed", "7"])) == [7]                           # that one flight, as before
    assert seeds(load([*gate, "--seed", "7", "--seeds", "4,5"])) == [4, 5]
    for bad in ("1,1", "[]"):
        with pytest.raises(SystemExit):
            load([*gate, "--seeds", bad])


def test_gate_reports_ranges_and_disagreements(tmp_path, monkeypatch):
    """Seed 2 fails on PyBullet, and the engines' circle errors lie far apart: both have to stand out."""
    from modular_uav.config.loader import load
    from modular_uav.evidence import ensemble
    from modular_uav.tasks import run

    def flown(specs, workers, folder, *a, **k):
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "cpu.json").write_text("{}")
        (folder / "ensemble.json").write_text(json.dumps(dict(
            runs=len(specs), reused=0, workers=1, max_concurrent=1, hardware_threads=1, wall_s=1.0, serial_sum_s=1.0,
            mean_busy_pct=100, peak_rss_mb=1)))
        out = []
        for s in specs:
            bad = s["sim"] == "pybullet" and s["seed"] == 2
            log = {"hover": dict(err_cm=1.0 + 0.1 * s["seed"], slot_cm=0.1)}
            if s["variant"] == "circle":
                log["circle"] = dict(err_cm=(9.0 if s["sim"] == "pybullet" else 5.0) + 0.1 * s["seed"])
            out.append({**s, "exit_code": int(bad), "wall_s": 2.0, "peak_rss_mb": 1.0, "timed_out": False,
                        "stdout_tail": "", "checks": [{"check": "assembly hovers", "pass": not bad}],
                        "summary": {"missions": [{"log": log}]}})
        return out
    monkeypatch.setattr(ensemble, "run_many", flown)
    code = run(load(["--task", "gate", "--gate_scenarios", "scenarios/box/3x3.yaml", "--gate_variants", "base,circle",
                     "--engines", "mujoco,pybullet",
                     "--output_folder", str(tmp_path)]))
    text = (tmp_path / "gate.md").read_text()
    assert code == 1 and "**10 of 12 runs passed**" in text
    assert "| `scenarios/box/3x3.yaml \u00b7 circle` | 3/3, 2 s | 2/3, 2 s |" in text
    assert "on pybullet: passes 2 of 3 seeds (fails on 2)" in text
    assert "circle cm: mujoco 5.10 (5.00 to 5.20), pybullet 9.10 (9.00 to 9.20)" in text
    assert "hover cm: mujoco" not in text.split("## Numbers")[0]                # same on both engines: not flagged



# ------------------------------------------------------------------ task: testbench
def _state(value, **runs):
    """An accepted state with one measurement (band 0.9 to 1.1) and flights {label: [(seed, pass, hover cm)]} on mujoco."""
    return dict(version="1", commit="abc", forwarded={},
                measurements={"thrust": dict(value=value, low=value, high=value, band=[0.9, 1.1], unit="N", source="",
                                             **{"pass": 0.9 <= value <= 1.1})},
                flights={label: {"mujoco": {str(s): {"pass": ok, "hover cm": cm} for s, ok, cm in rows}} for label, rows in runs.items()})


def test_testbench_compares_the_same_seeds_and_says_what_got_worse(tmp_path):
    from modular_uav.tasks import testbench
    old = _state(1.0, steady=[(0, True, 1.0), (1, True, 2.0)], lost=[(0, True, 1.0), (1, True, 1.0)], gone=[(0, True, 1.0)])
    new = _state(1.2, steady=[(0, True, 1.1), (1, True, 2.1), (2, False, 9.0)], lost=[(0, True, 4.0), (1, False, 5.0)])
    found = testbench.compare(new, old, {"hover cm": 5.0})
    assert [x.split("`")[1] for x in found["worse"]] == ["thrust", "lost"] and not found["better"]
    assert found["moved"] == ["`lost` on mujoco, hover cm: 1.00 \u2192 4.50"]        # steady: every seed up, but by too little
    n, before, after, change = found["numbers"]["hover cm"]
    assert (n, before, after) == (4, 1.25, 3.05) and change == pytest.approx(1.8)     # seed 2 has no partner
    text = testbench.markdown(new, old, found)
    assert "**2 got worse, 0 got better.**" in text and "| Before | 4/4 |" in text and "1.2 **outside**" in text
    testbench.write(new, tmp_path / "state.json")
    assert json.loads((tmp_path / "state.json").read_text()) == new
    assert [x.split("`")[1] for x in testbench.compare(old, new, {"hover cm": 5.0})["better"]] == ["thrust", "lost"]


def test_testbench_notices_a_new_reason_to_fail():
    """A flight that failed anyway and now blows up is worse; one that fails otherwise is listed. An old state without reasons counts
    as not blown up."""
    from modular_uav.tasks import gate, testbench
    old, new = (_state(1.0, blows=[(0, False, 1.0)], turns=[(0, False, 1.0), (1, False, 1.0)], same=[(0, False, 1.0)]) for _ in range(2))
    old["flights"]["turns"]["mujoco"]["0"]["why"], old["flights"]["same"]["mujoco"]["0"]["why"] = "stuck: did not dock", "model limit: a cage bent"
    for label, seed, reason in (("blows", "0", gate.NOT_A_NUMBER), ("turns", "0", "crashed: upside down"), ("turns", "1", ""), ("same", "0", "model limit: a cage bent")):
        new["flights"][label]["mujoco"][seed]["why"] = reason
    found = testbench.compare(new, old, {"hover cm": 5.0})
    assert found["worse"] == ["`blows` on mujoco: ends in a number that is none, seeds 0"]
    assert found["otherwise"] == ["`turns` on mujoco: stuck: did not dock → crashed: upside down"]


@pytest.mark.parametrize("log, reason", [
    ({}, ""), (dict(stopped=dict(reason="stuck: did not dock, and no better for 3.1 s"), home=dict(reason="module 2 upside down")), "stuck: did not dock"),
    (dict(stopped=dict(reason="model limit: a cage bent by 5.6 % of its size and a rod stretched by 1.0 %")), "model limit: a cage bent"),
    (dict(stopped=dict(reason="crashed: module 4 left the lab")), "crashed: left the lab"),
    (dict(stopped=dict(reason="stuck: did not dock"), home=dict(reason="crashed: a position or force is not a number")), "not a number")])
def test_the_reason_a_flight_failed_for_without_its_numbers(log, reason):
    from modular_uav.tasks import gate
    assert gate.why(dict(missions=[dict(log=log)])) == reason


def test_testbench_runs_a_part_and_refuses_to_accept_it(tmp_path, monkeypatch):
    from modular_uav.tasks import testbench
    accepted = tmp_path / "accepted.json"
    monkeypatch.setattr(testbench, "ACCEPTED", accepted)
    argv = ["--scenario", "scenarios/realism/testbench.yaml", "--engines", "mujoco", "--seeds", "0", "--realism", "ideal",
            "--scorecard_only", "motor_step", "--gate_scenarios", "scenarios/hover/none.yaml", "--output_folder", str(tmp_path / "out")]
    assert run(load([*argv, "--testbench_accept", "true"])) == 1 and not accepted.exists()
    state = json.loads((tmp_path / "out" / "testbench.json").read_text())
    assert state["measurements"]["motor_step"]["pass"] and state["flights"]["hover/none"]["mujoco"]["0"]["pass"]
    state["flights"]["hover/none"]["mujoco"]["0"]["pass"] = False
    testbench.write(state, accepted)
    assert run(load(argv)) == 0 and "1 got better" in (tmp_path / "out" / "testbench.md").read_text()


def test_readme_figures_show_the_accepted_state(tmp_path):
    """They are committed files, so a new accepted state must come with new figures."""
    import json

    from modular_uav.evidence import readme_figures as figures
    figures.draw(json.loads(figures.ACCEPTED.read_text()), tmp_path)
    for new in sorted(tmp_path.iterdir()):
        assert new.read_text() == (figures.FOLDER / new.name).read_text(), "run python -m modular_uav.evidence.readme_figures"
