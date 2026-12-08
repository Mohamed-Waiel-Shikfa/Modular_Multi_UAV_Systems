"""Publication-style standalone benchmark figures (PNG + SVG, no interactive windows)."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

NAMES = ["centralised-regular", "distributed", "decentralised", "distributed-optimised", "decentralised-optimised"]
LABELS = ["Centralised\nregular", "Distributed\nregular", "Decentralised\nregular", "Distributed\noptimised", "Decentralised\noptimised"]
COLORS = ["#596579", "#2878b5", "#dd8452", "#168a87", "#9b59a6"]


def render(folder):
    folder = Path(folder)
    data = json.loads((folder / "results.json").read_text())
    names=[n for n in NAMES if any(r["variant"]==n for r in data)]
    labels=[LABELS[NAMES.index(n)] for n in names]
    colors=[COLORS[NAMES.index(n)] for n in names]
    micro = json.loads((folder / "executors.json").read_text())
    manifest = json.loads((folder / "manifest.json").read_text())
    cases = list(dict.fromkeys((r["case"], r["backend"]) for r in data))
    cases.sort()
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.spines.top": False,
                         "axes.spines.right": False, "figure.facecolor": "#fafbfd", "axes.facecolor": "#fafbfd",
                         "axes.titleweight": "bold", "grid.alpha": .18, "savefig.facecolor": "#fafbfd"})
    def save(fig, name):
        fig.savefig(folder / (name + ".png"), dpi=190, bbox_inches="tight")
        fig.savefig(folder / (name + ".svg"), bbox_inches="tight")
        plt.close(fig)
    def group(case, backend, name):
        return [r for r in data if (r["case"], r["backend"], r["variant"]) == (case, backend, name)]
    scenarios = sorted(set(c for c, _ in cases))
    backends = sorted(set(b for _, b in cases))
    fig, axs = plt.subplots(2 * len(scenarios), len(backends), figsize=(12.5, 5.1 * len(scenarios)), squeeze=False)
    table = []
    for case, backend in cases:
        base_row, col = 2 * scenarios.index(case), backends.index(backend)
        baseline = np.median([r["step_ms"] for r in group(case, backend, names[0])])
        for i, name in enumerate(names):
            rows = group(case, backend, name)
            time = np.array([r["step_ms"] for r in rows])
            accuracy = np.array([r["tracking_rmse_m"] * 100 for r in rows])
            passes = sum(r["exit_code"] == 0 for r in rows)
            ax = axs[base_row, col]
            ax.bar(i, np.median(time), color=colors[i], width=.68)
            ax.plot(np.full(len(time), i), time, "o", ms=3, color="#17253d")
            ax.text(i, max(time) * 1.04, f"{baseline / np.median(time):.2f}×", ha="center", fontsize=9)
            ax = axs[base_row + 1, col]
            ax.bar(i, np.median(accuracy), color=colors[i], width=.68)
            ax.plot(np.full(len(accuracy), i), accuracy, "o", ms=3, color="#17253d")
            ax.text(i, max(accuracy) * 1.05, f"{passes}/{len(rows)} pass", ha="center", fontsize=8)
            table.append((case, backend, name, np.median([r["wall_s"] for r in rows]), np.median(time),
                          baseline / np.median(time), np.median(accuracy), passes, len(rows)))
        title = {"mujoco": "MuJoCo", "pybullet": "PyBullet"}[backend]
        modules = group(case, backend, names[0])[0]["modules"]
        label = f"{modules} modules · circle" if "circle" in case else f"{modules} modules · {case}"
        axs[base_row, col].set_title(f"{title} · {label}", pad=10)
        for ax in axs[base_row:base_row + 2, col]:
            ax.set_xticks(range(len(names)), labels, fontsize=8)
            ax.grid(axis="y")
            ax.set_axisbelow(True)
            ax.margins(y=.28)
        axs[base_row, col].tick_params(labelbottom=False)
        axs[base_row, col].set_ylabel("Compute / tick (ms)")
        axs[base_row + 1, col].set_ylabel("Tracking RMSE (cm)")
    fig.suptitle("Retained module PIDs: speed and tracking accuracy", fontsize=18, fontweight="bold", y=.985)
    fig.text(.06, .015, "Dots: three full-flight repetitions. Relative speed uses median tick time vs unchanged centralised control.\n"
             "All forces, contacts and 240 Hz integration retained. Accuracy excludes approach and landing.\n"
             f"Local variants: {manifest['selected_parallel_executor'].upper()}, {manifest['workers']} workers. Pass counts include all mission checks.",
             fontsize=9, color="#526075")
    fig.subplots_adjust(left=.07, right=.98, top=.93, bottom=.11, hspace=.52, wspace=.23)
    save(fig, "comparison")
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.3))
    for mode, color in zip(dict.fromkeys(r["executor"] for r in micro), COLORS):
        counts = sorted(set(r["modules"] for r in micro))
        vals = [np.median([r["tick_ms"] for r in micro if r["modules"] == n and r["executor"] == mode]) for n in counts]
        axs[0].plot(counts, vals, "o-", label=mode, color=color, lw=2)
    axs[0].set(xlabel="Modules", ylabel="PID compute time per tick (ms)", title="Measured executor scaling")
    axs[0].legend(frameon=False)
    for j, name in enumerate(names):
        p = [np.median([r["physics_s"] / r["steps"] * 1000 for r in group(c, b, name)]) for c, b in cases]
        m = [np.median([r["mission_s"] / r["steps"] * 1000 for r in group(c, b, name)]) for c, b in cases]
        # Average case-level rates; do not pool repetitions of different flight lengths.
        axs[1].bar(j, np.mean(p), color=colors[j], width=.65)
        axs[1].bar(j, np.mean(m), bottom=np.mean(p), color=colors[j], alpha=.35, hatch="//", width=.65)
    axs[1].set(title="Compute time split\nSolid: physics; hatched: mission + PIDs", ylabel="Mean case time per tick (ms)")
    axs[1].set_xticks(range(len(names)), labels, rotation=25, ha="right", fontsize=8)
    for ax in axs:
        ax.grid(axis="y")
        ax.set_axisbelow(True)
    fig.tight_layout()
    save(fig, "execution")
    circular = [(c, b) for c, b in cases if any(r["circle_max_m"] is not None for r in group(c, b, names[0]))]
    if circular:
        fig, axs = plt.subplots(2, len(circular), figsize=(6 * len(circular), 8), squeeze=False)
        for col, (case, backend) in enumerate(circular):
            for i, name in enumerate(names):
                row = group(case, backend, name)[0]
                trace = np.load(row["trace_path"])
                on = trace["phase_0"] == "CIRCLE"
                if not on.any():
                    continue
                p, target = trace["position_0"][on], trace["target_0"][on]
                t = trace["t_0"][on]
                if i == 0:
                    axs[0, col].plot(target[:, 0], target[:, 1], "--", color="#1a2230", lw=1.2, label="Commanded path")
                axs[0, col].plot(p[:, 0], p[:, 1], color=colors[i], lw=1.5, label=labels[i].replace("\n", " "))
                axs[1, col].plot(t - t[0], 100 * np.linalg.norm(p - target, axis=1), color=colors[i], lw=1.4)
            axs[0, col].set(title={"mujoco": "MuJoCo", "pybullet": "PyBullet"}[backend], xlabel="World x (m)", ylabel="World y (m)", aspect="equal")
            axs[0, col].legend(frameon=False, fontsize=8)
            axs[1, col].set(xlabel="Time since circle start (s)", ylabel="Position tracking error (cm)")
            axs[1, col].axhline(10, color="#c63b45", ls=":", label="10 cm check threshold")
            axs[1, col].legend(frameon=False, fontsize=8)
        fig.suptitle("Circle trajectories and tracking error", fontsize=17, fontweight="bold")
        fig.tight_layout()
        save(fig, "trajectories")
    report = ["# Controller and physics benchmark\n\n",
              f"Original control commit: `{manifest['baseline_revision']}`. Implementation commit: `{manifest['revision']}`.\n\n",
              f"{manifest['repetitions']} timed full-flight repetitions per case, one excluded warm-up per case. "
              f"Selected parallel executor: **{manifest['selected_parallel_executor']}**, {manifest['workers']} workers.\n\n",
              "| Case | Backend | Variant | Wall s | Tick ms | Speedup | RMSE cm | Passed |\n",
              "|---|---|---|---:|---:|---:|---:|---:|\n"]
    for c, b, n, wall, tick, speed, acc, passed, total in table:
        report.append(f"| {c} | {b} | {n} | {wall:.2f} | {tick:.3f} | {speed:.2f}× | {acc:.3f} | {passed}/{total} |\n")
    report += ["\nSpeedup is based on median time per 240 Hz tick (mission + physics), so an early failure cannot look fast merely "
               "because it flew for less time. Wall time includes setup, lazy backend/executor imports and reporting; eager driver imports are excluded. "
               "All raw repetitions, phase checks and trace arrays are retained under `trials/`.\n\n",
               "Accuracy means tracking against the commanded trajectory; it does not establish real-world simulation fidelity. "
               "RMSE covers post-dock flight phases, excludes approach, landing and motors-off. "
               "Optimised physics retains all forces, contacts, solver settings and timestep; vectorisation may change floating-point summation order. "
               "The two backends retain their existing different drag and ground-effect implementations.\n\n",
               "Parallelism evidence: [Python executors](https://docs.python.org/3/library/concurrent.futures.html), "
               "[mpi4py process workers](https://mpi4py.readthedocs.io/en/stable/mpi4py.futures.html).\n\n",
               "![Comparison](comparison.png)\n\n![Execution](execution.png)\n\n![Trajectories](trajectories.png)\n"]
    (folder / "REPORT.md").write_text("".join(report))
