"""Task registry: cfg.task -> run(cfg) -> exit code (0 = every check passed)."""


from modular_uav.utils.results import prepare


def run(cfg):
    if cfg.cluster or cfg.cluster_collect is not None:
        from modular_uav.utils.cluster import run as task
        return task(cfg)
    prepare(cfg)
    if cfg.task == "physics_benchmark":
        from modular_uav.evidence.physics_timing import run as task
    elif cfg.task == "replay":
        from modular_uav.tasks.replay import run as task
    elif cfg.task == "dock":
        from modular_uav.dock.world import run as task
    elif cfg.task == "ros2":
        from modular_uav.tasks.ros2 import run as task
    elif cfg.task == "testbench":
        from modular_uav.tasks.testbench import run as task
    elif cfg.task == "scorecard":
        from modular_uav.tasks.scorecard import run as task
    elif cfg.task == "real_flights":
        from modular_uav.tasks.real_flights import run as task
    elif cfg.task == "ablation":
        from modular_uav.tasks.ablation import run as task
    elif cfg.task == "results":
        from modular_uav.tasks.results import run as task
    elif cfg.task == "drone":
        from modular_uav.tasks.drone import run as task
    elif cfg.task == "batch":
        from modular_uav.tasks.batch import run as task
    elif cfg.task == "gate":
        from modular_uav.tasks.gate import run as task
    else:
        from modular_uav.tasks.hover import run as task
    return task(cfg)
