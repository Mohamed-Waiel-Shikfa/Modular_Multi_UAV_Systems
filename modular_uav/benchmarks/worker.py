"""Internal isolated trial driver; launched by the benchmark task, including for old checkouts."""
import json
import sys
import time
import resource
from pathlib import Path
import numpy as np


def trial(spec):
    # Resolve modular_uav from the selected checkout, never from the benchmark's source tree.
    sys.path.insert(0, spec["checkout"])
    from modular_uav.config import load
    from modular_uav.config.fields import BY_NAME
    from modular_uav.dock import world
    from modular_uav import sims
    from modular_uav.dock.mission import Mission
    from modular_uav.dock.checks import evaluate
    args = ["--scenario", spec["scenario"]]
    settings = dict(sim=spec["backend"], controller=spec["controller"],
                    physics_implementation=spec["physics_implementation"],
                    controller_executor=spec["executor"], controller_workers=spec.get("controller_workers",spec["workers"]),
                    physics_workers=spec.get("physics_workers",spec["workers"]),
                    gui=False, record=False, plot=False, live_plot=False, save_log=False,
                    plume="off", print_every=0, max_t=60)
    fixed={key:settings[key] for key in ('sim','controller','physics_implementation','controller_executor','controller_workers','physics_workers','gui','record','plot','live_plot','save_log','plume','print_every')}
    if 'layers' not in set(spec.get('config_overrides',{})):
        settings['layers']=['none']     # timed trials record no replay unless the benchmark set layers explicitly
    settings.update(spec.get('config_overrides',{}));settings.update(fixed)
    if 'freq' in spec: settings['freq']=spec['freq']
    for key, value in settings.items():
        if key in BY_NAME:
            if value == []:
                if key == "fail_modules":
                    args += ["--fail_modules", "[]"]
                continue
            args += ["--" + key]+([str(x) for x in value] if isinstance(value,list) else ['null' if value is None else str(value)])
    cfg = load(args)
    measured = dict(physics_s=0.0, mission_s=0.0, steps=0)
    physics_ticks, mission_ticks = [], {}
    make, mission_step = sims.make, Mission.step

    def timed_make(*a, **kw):
        sim = make(*a, **kw)
        step = sim.step
        def timed_step(rpm):
            start = time.perf_counter()
            try:
                return step(rpm)
            finally:
                elapsed = time.perf_counter() - start
                measured["physics_s"] += elapsed
                physics_ticks.append(elapsed)
                measured["steps"] += 1
        sim.step = timed_step
        return sim

    def timed_mission(self, k):
        start = time.perf_counter()
        try:
            return mission_step(self, k)
        finally:
            elapsed = time.perf_counter() - start
            measured["mission_s"] += elapsed
            mission_ticks[k] = mission_ticks.get(k, 0.0) + elapsed

    sims.make, Mission.step = timed_make, timed_mission
    mode = spec.get("profiler")
    profiler = None
    if mode == "cprofile":
        import cProfile
        profiler = cProfile.Profile()
        profiler.enable()
    elif mode == "sampling":
        from pyinstrument import Profiler
        profiler = Profiler(interval=spec.get('sample_ms',1.0)/1000)
        profiler.start()
    cpu_start = time.process_time()
    start = time.perf_counter()
    code, missions = world.run_world(cfg)
    measured["wall_s"] = time.perf_counter() - start
    measured["parent_cpu_s"] = time.process_time() - cpu_start
    measured["parent_peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    if mode == "cprofile":
        profiler.disable()
        profiler.dump_stats(spec["profile_path"] + ".pstats")
    elif mode == "sampling":
        profiler.stop()
        from pyinstrument.renderers import HTMLRenderer, SpeedscopeRenderer
        Path(spec["profile_path"] + ".html").write_text(profiler.output(HTMLRenderer(timeline=True, show_all=True)))
        Path(spec["profile_path"] + ".speedscope.json").write_text(profiler.output(SpeedscopeRenderer()))
    from scipy.spatial.transform import Rotation
    logs, traces, errors, circle_errors, slots, tilts = [], {}, [], [], [], []
    for i, m in enumerate(missions):
        trace = m.trace
        active = [r for r in trace if r[1] not in ("APPROACH", "LAND", "DONE")]
        errors.extend(float(np.linalg.norm(r[2] - r[3])) for r in active)
        circle_errors.extend(float(np.linalg.norm(r[2] - r[3])) for r in active if r[1] == "CIRCLE")
        for r in active:
            R = Rotation.from_euler("xyz", r[4]).as_matrix()
            slots.append(float(np.linalg.norm((r[5] - r[5][0]) @ R - (m.p - m.p[0]), axis=1).max()))
            tilts.append(float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))))
        logs.append(dict(log=m.log, checks={k: bool(v) for k, v in evaluate(m.cfg, m.log, m.N, m.mask, m.rest_z).items()}))
        traces.update({f"t_{i}": np.array([r[0] for r in trace]),
                       f"phase_{i}": np.array([r[1] for r in trace]),
                       f"position_{i}": np.array([r[2] for r in trace]),
                       f"target_{i}": np.array([r[3] for r in trace]),
                       f"modules_{i}": np.array([r[5] for r in trace])})
    sim_s = measured["steps"] / cfg.freq
    tick_ms = 1000 * (np.array(physics_ticks) + np.array([mission_ticks.get(i, 0.) for i in range(len(physics_ticks))]))
    measured.update({f"tick_{name}_ms": float(value) for name, value in
                     zip(("p50", "p95", "p99", "max"), np.percentile(tick_ms, [50, 95, 99, 100]))})
    traces.update(compute_tick_ms=tick_ms, physics_tick_ms=1000 * np.array(physics_ticks),
                  mission_tick_ms=1000 * np.array([mission_ticks.get(i, 0.) for i in range(len(physics_ticks))]))
    result = dict(**spec, **measured, sim_s=sim_s, rtf=sim_s / measured["wall_s"],
                  step_ms=1000 * (measured["physics_s"] + measured["mission_s"]) / max(1, measured["steps"]),
                  exit_code=code, modules=sum(m.N for m in missions),
                  tracking_rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
                  tracking_max_m=max(errors, default=None), circle_max_m=max(circle_errors, default=None),
                  slot_max_m=max(slots, default=None), tilt_max_deg=max(tilts, default=None), logs=logs)
    np.savez_compressed(spec["trace_path"], **traces)
    Path(spec["result_path"]).write_text(json.dumps(result, indent=2, default=lambda x: x.item()))


if __name__ == "__main__":
    trial(json.loads(sys.argv[1]))
