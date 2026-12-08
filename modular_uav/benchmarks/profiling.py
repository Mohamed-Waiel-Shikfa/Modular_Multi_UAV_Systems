"""Separate deterministic/sampled profiles and distributions from unprofiled timed flights."""
import csv
import html
import json
import os
import pstats
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
from modular_uav.benchmarks.plots import NAMES, LABELS, COLORS


def call_tables(paths, dest):
    stats = pstats.Stats(str(paths[0]))
    for p in paths[1:]:
        stats.add(str(p))
    rows, edges = [], []
    for (file, line, name), (primitive, calls, self_s, cumulative_s, callers) in stats.stats.items():
        rows.append(dict(file=file, line=line, function=name, calls=calls, primitive_calls=primitive,
                         self_s=self_s, cumulative_s=cumulative_s,
                         self_us_per_call=1e6 * self_s / max(1, calls)))
        for (cf, cl, cn), info in callers.items():
            if isinstance(info, tuple):
                edges.append(dict(caller=f"{cf}:{cl}({cn})", callee=f"{file}:{line}({name})",
                                  calls=info[1], self_s=info[2], cumulative_s=info[3]))
    rows.sort(key=lambda r: r["cumulative_s"], reverse=True)
    for path, items in [(dest.with_suffix(".calls.csv"), rows), (dest.with_suffix(".edges.csv"), edges)]:
        if items:
            with path.open("w") as f:
                writer = csv.DictWriter(f, list(items[0]))
                writer.writeheader()
                writer.writerows(items)
    with dest.with_suffix(".txt").open("w") as f:
        stats.stream = f
        stats.sort_stats("cumulative").print_stats(60)
        stats.sort_stats("tottime").print_stats(60)
        stats.sort_stats("cumulative").print_callers(25)
        stats.print_callees(25)
    return rows


def run(root, output, results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    root, output = Path(root), Path(output)
    folder = output / "profiles"
    folder.mkdir(exist_ok=True)
    first_scenario = json.loads((output / "manifest.json").read_text())["scenarios"]
    first_scenario = str((root / next(iter(first_scenario))).resolve())
    selected = [r for r in results if r["repeat"] == 0 and r["scenario"] == first_scenario]
    index, table = [], []
    for original in selected:
        stem = f"{original['backend']}-{original['variant']}"
        entry = dict(backend=original["backend"], variant=original["variant"], files={})
        for mode in ("cprofile", "sampling"):
            print(f"Profiling {stem}: {mode}", flush=True)
            path = folder / f"{stem}-{mode}"
            spec = {k: original[k] for k in ("scenario", "case", "backend", "variant", "controller", "physics_implementation",
                                            "executor", "workers", "checkout")}
            spec.update(repeat=mode, profiler=mode, profile_path=str(path),
                        result_path=str(path.with_suffix(".json")), trace_path=str(path.with_suffix(".npz")))
            spec.update({k:original[k] for k in ('config_overrides','sample_ms','controller_workers','physics_workers') if k in original})
            env = {**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}
            workers = folder / (stem + "-workers")
            if mode == "cprofile" and spec["executor"] == "mpi":
                workers.mkdir(exist_ok=True)
                env["MODULAR_UAV_WORKER_PROFILES"] = str(workers)
            with path.with_suffix(".log").open("w") as log:
                started_ns = time.time_ns()
                subprocess.run([sys.executable, "-c", "import runpy; runpy.run_path(" + repr(str(root / "modular_uav/benchmarks/worker.py")) +
                                ", run_name='__main__')", json.dumps(spec)], cwd=spec["checkout"], env=env,
                               stdout=log, stderr=subprocess.STDOUT, timeout=900, check=True)
            profiled = json.loads(path.with_suffix(".json").read_text())
            entry[mode + "_overhead"] = profiled["step_ms"] / np.median([r["step_ms"] for r in results
                if (r["case"], r["backend"], r["variant"]) == (original["case"], original["backend"], original["variant"])])
            if mode == "cprofile":
                calls = call_tables([path.with_suffix(".pstats")], path)
                entry["files"]["Parent cProfile call costs"] = path.with_suffix(".txt").name
                entry["files"]["Call costs CSV"] = path.with_suffix(".calls.csv").name
                entry["files"]["Caller/callee edges CSV"] = path.with_suffix(".edges.csv").name
                wp = sorted(p for p in workers.glob("*.pstats") if p.stat().st_mtime_ns >= started_ns) if workers.exists() else []
                if wp:
                    call_tables(wp, folder / (stem + "-workers-aggregate"))
                    entry["worker_profiles"] = len(wp)
                    entry["files"]["MPI worker compute costs"] = stem + "-workers-aggregate.txt"
                table.append((original, calls))
            else:
                entry["files"]["Interactive flame chart"] = path.with_suffix(".html").name
                entry["files"]["Speedscope recording"] = path.with_suffix(".speedscope.json").name
        index.append(entry)
    latency_plot(output, results)
    backends = sorted(set(r["backend"] for r in results))
    resource_plot(output, results)
    # Show exclusive hotspots; inclusive totals overlap along call chains and must not be stacked.
    for backend in backends:
        fig, axs = plt.subplots(5, 1, figsize=(12, 17))
        for j, name in enumerate(NAMES):
            matches = [r for meta, r in table if meta["backend"] == backend and meta["variant"] == name]
            if not matches:
                continue
            calls = sorted(matches[0], key=lambda r: r["self_s"], reverse=True)[:10][::-1]
            axs[j].barh(range(len(calls)), [r["self_s"] for r in calls], color=COLORS[j])
            labels = [Path(r["file"]).name + ":" + r["function"] for r in calls]
            axs[j].set_yticks(range(len(calls)), labels, fontsize=7)
            axs[j].set(title=LABELS[j].replace("\n", " "), xlabel="Exclusive parent-process time (s)")
            axs[j].grid(axis="x", alpha=.18)
        fig.suptitle(backend.title() + " · cProfile parent-process hotspots", fontsize=17, fontweight="bold")
        fig.tight_layout(w_pad=2)
        fig.savefig(output / ("hotspots-" + backend + ".png"), dpi=170, bbox_inches="tight")
        fig.savefig(output / ("hotspots-" + backend + ".svg"), bbox_inches="tight")
        plt.close(fig)
    # Portable report: each pyinstrument HTML embeds its data and viewer (no server required).
    cards = []
    for e in sorted(index, key=lambda x: (x["backend"], NAMES.index(x["variant"]))):
        links = ''.join(f'<li><a href="{html.escape(v)}">{html.escape(k)}</a></li>' for k, v in e["files"].items())
        cards.append(f'<article><h2>{html.escape(e["backend"])} · {html.escape(e["variant"])}</h2><ul>{links}</ul>'
                     f'<p>Observed profile overhead: cProfile {e["cprofile_overhead"]:.2f}×; sampling {e["sampling_overhead"]:.2f}×.</p>'
                     f'<p>MPI worker compute profiles: {e.get("worker_profiles", 0)}.</p></article>')
    page = '''<!doctype html><meta charset="utf-8"><title>UAV profiling atlas</title>
<style>body{font:16px system-ui;color:#1f3049;background:#f6f8fc;max-width:1200px;margin:50px auto;padding:0 24px}h1{font-size:38px}h2{font-size:19px}main{display:grid;grid-template-columns:1fr 1fr;gap:18px}article{background:white;border:1px solid #dce4ef;border-radius:12px;padding:20px}a{color:#176ba0}li{margin:9px 0}p{line-height:1.6;color:#53627b}img{max-width:100%}</style>
<h1>UAV profiling atlas</h1><p>Interactive sampled flame charts, deterministic call costs, MPI worker compute profiles and unprofiled latency tails. Each profile covers one full nine-module circle flight. Open a flame chart to zoom into time ranges and inspect stacks.</p>
<p>cProfile records call counts and durations (including native calls and waits) but adds substantial overhead. Sampling records wall-time stacks at a 1 ms interval. Parent charts include dispatch and waiting; MPI compute profiles cover worker PID calls separately. Worker cumulative time must not be added to parent elapsed time. Native solver work appears under its Python binding; this is not a native C/C++ stack profile.</p>
<p><a href="../REPORT.md">Benchmark report</a> · <a href="../results.csv">Runtime and accuracy CSV</a> · <a href="../latency.csv">Latency percentiles and 240 Hz deadline misses</a></p>
<img src="../latency.png"><img src="../resources.png"><main>''' + ''.join(cards) + '</main>'
    (folder / "index.html").write_text(page)
    (folder / "index.json").write_text(json.dumps(index, indent=2))
    with (output / "REPORT.md").open("a") as f:
        f.write("\n## Profiling\n\n[Open the interactive profiling atlas](profiles/index.html). Each variant/backend has separate "
                "1 ms sampled flame charts (HTML and Speedscope), cProfile binary recordings, inclusive/exclusive function costs, "
                "call counts and caller/callee CSVs. MPI worker PID costs are profiled separately. The atlas records measured profiler overhead.\n\n"
                "[Latency CSV](latency.csv) contains pooled unprofiled per-tick p50/p95/p99/max and 240 Hz budget exceedance rates. "
                "Pooling describes ticks in the measured repetitions, not confidence intervals. Parent CPU seconds and peak RSS are in results.csv; "
                "they exclude MPI worker processes. Native internals are attributed to their Python binding, not resolved as C/C++ stacks.\n\n"
                "![Latency distributions](latency.png)\n\n![Parent-process resources](resources.png)\n\n![PyBullet hotspots](hotspots-pybullet.png)\n\n![MuJoCo hotspots](hotspots-mujoco.png)\n")


def resource_plot(output, results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output = Path(output)
    first_scenario = next((r["scenario"] for r in results if r["circle_max_m"] is not None), results[0]["scenario"])
    backends = sorted(set(r["backend"] for r in results))
    fig, axs = plt.subplots(2, len(backends), figsize=(6 * len(backends), 7), squeeze=False)
    for col, backend in enumerate(backends):
        for j, name in enumerate(NAMES):
            rr = [r for r in results if r["backend"] == backend and r["variant"] == name and r["scenario"] == first_scenario]
            for row, values in enumerate(([r["parent_cpu_s"] / r["sim_s"] for r in rr],
                                           [r["parent_peak_rss_mib"] for r in rr])):
                axs[row, col].bar(j, np.median(values), color=COLORS[j], width=.65)
                axs[row, col].plot([j] * len(values), values, "o", ms=3, color="#17253d")
        axs[0, col].set_title({"mujoco": "MuJoCo", "pybullet": "PyBullet"}[backend])
        axs[0, col].set_ylabel("Parent CPU s / simulated s")
        axs[1, col].set_ylabel("Parent peak RSS (MiB)")
        for ax in axs[:, col]:
            ax.set_xticks(range(5), LABELS, fontsize=8)
            ax.grid(axis="y", alpha=.18); ax.set_axisbelow(True)
    modules = next(r["modules"] for r in results if r["scenario"] == first_scenario)
    fig.suptitle(f"Parent-process resources · {modules} modules", fontsize=17, fontweight="bold")
    fig.text(.06, .01, "Owning process only, including its threads. MPI worker CPU and memory are excluded. Dots: unprofiled repetitions.", fontsize=9)
    fig.tight_layout(rect=(0, .04, 1, .96), h_pad=2)
    fig.savefig(output / "resources.png", dpi=190, bbox_inches="tight")
    fig.savefig(output / "resources.svg", bbox_inches="tight")
    plt.close(fig)


def latency_plot(output, results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output = Path(output)
    backends = sorted(set(r["backend"] for r in results))
    cases = sorted(set(r["case"] for r in results))
    fig, axs = plt.subplots(len(cases), len(backends), figsize=(6 * len(backends), 3.8 * len(cases)), squeeze=False)
    tails = []
    for row, case in enumerate(cases):
        for col, backend in enumerate(backends):
            ax = axs[row, col]
            for j, name in enumerate(NAMES):
                matching = [r for r in results if (r["case"], r["backend"], r["variant"]) == (case, backend, name)]
                if not matching:
                    continue
                chunks = [np.load(r["trace_path"])["compute_tick_ms"] for r in matching]
                samples = np.concatenate(chunks)
                steady = np.sort(np.concatenate([c[1:] for c in chunks]))
                budget = 1000 * matching[0]["sim_s"] / matching[0]["steps"]
                ax.plot(steady, np.linspace(0, 1, len(steady)), lw=1.5, color=COLORS[j], label=LABELS[j].replace("\n", " "))
                tails.append(dict(case=case, backend=backend, variant=name, ticks=len(samples),
                                  **{k: float(v) for k, v in zip(("p50_ms", "p95_ms", "p99_ms", "max_ms"), np.percentile(samples, [50, 95, 99, 100]))},
                                  deadline_miss_fraction=float(np.mean(samples > budget)),
                                  first_tick_median_ms=float(np.median([c[0] for c in chunks])),
                                  **{k: float(v) for k, v in zip(("steady_p50_ms", "steady_p95_ms", "steady_p99_ms", "steady_max_ms"), np.percentile(steady, [50, 95, 99, 100]))},
                                  steady_deadline_miss_fraction=float(np.mean(steady > budget))))
            ax.axhline(.99, color="#8b95a7", ls=":", lw=.8)
            ax.axvline(budget, color="#b54b55", ls="--", lw=1, label=f"{1000 / budget:g} Hz budget")
            ax.set(xlabel="Compute / tick (ms, logarithmic)", ylabel="Fraction of ticks at or below time",
                   title={"mujoco": "MuJoCo", "pybullet": "PyBullet"}[backend] + " · " + case, xscale="log", ylim=(0, 1.015))
            ax.grid(alpha=.18)
            ax.legend(frameon=False, fontsize=7, loc="lower right")
    fig.suptitle("Steady-state latency · first tick excluded", fontsize=17, fontweight="bold")
    fig.text(.06, .01, "Unprofiled flights. First-tick cost (including lazy MPI startup), all-tick percentiles and full maxima remain in latency.csv.", fontsize=9)
    fig.tight_layout(rect=(0, .035, 1, .96))
    fig.savefig(output / "latency.png", dpi=190, bbox_inches="tight")
    fig.savefig(output / "latency.svg", bbox_inches="tight")
    plt.close(fig)
    with (output / "latency.csv").open("w") as f:
        w = csv.DictWriter(f, list(tails[0])); w.writeheader(); w.writerows(tails)
