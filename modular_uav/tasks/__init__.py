"""Task registry: cfg.task -> run(cfg) -> exit code (0 = every check passed)."""


def run(cfg):
    if cfg.task == "physics_benchmark":
        from modular_uav.benchmarks.physics_closed_loop import run as task
    elif cfg.task == "report":
        from modular_uav.reports.hub import run as task
    elif cfg.task == "scalability":
        from modular_uav.benchmarks.scalability import run as task
    elif cfg.task == "benchmark":
        from modular_uav.benchmarks.runner import run as task
    elif cfg.task == "replay":
        from modular_uav.tasks.replay import run as task
    elif cfg.task == "dock":
        from modular_uav.dock.world import run as task
    elif cfg.task == "scorecard":
        from modular_uav.tasks.scorecard import run as task
    elif cfg.task == "ablation":
        from modular_uav.tasks.ablation import run as task
    elif cfg.task == "gate":
        from modular_uav.tasks.gate import run as task
    else:
        from modular_uav.tasks.hover import run as task
    return task(cfg)
