"""The physics engines behind one interface. Tasks never import an engine: they call make().

    sim = sims.make(cfg, starts, welds, yaws=..., mtypes=..., kinds=...)
    sim.step(rpm)                     advance one control step with rotor speeds (N, 4), RPM
    sim.true_state(i), true_states()  engine truth: pos, vel (world), R (body to world), w (body rates)
    sim.state(i), states()            what the controllers see: truth, or the onboard estimate
    sim.drone(i)                      module i's coefficients (models/module.coefficients)
    sim.snap(which)                   weld the docked pairs
    sim.turn(i, R)                    turn module i in place, as its latch does; what it believes turns with it
    sim.place(pos, vel, R, w, rpm)    put every module into a state in the middle of a flight
    sim.stock_pid(), close()

base.py holds everything the engines share; mujoco_sim.py, pybullet_sim.py and isaac_sim.py only move rigid bodies.

Every engine is optional and imported only when a run chooses it. missing(engine) says whether it can run here.
"""
import copy
import functools
import subprocess
from importlib import metadata
from importlib.util import find_spec
from pathlib import Path

from modular_uav.utils.machine import setting


def isaac_python():
    """Path of the Python that has Isaac Sim, or None when it is not on this computer."""
    path = Path(setting("UAV_ISAAC_PYTHON") or "").expanduser()
    return path if path.is_file() else None


def missing(engine):
    """None when this engine can run here, else one line that says how to get it."""
    if engine == "isaac":
        return None if isaac_python() else ("isaac is not installed here. Fly on the cluster with --cluster true, or set "
                                            "UAV_ISAAC_PYTHON (docs/dev/engines.md)")
    return None if find_spec(engine) else f"{engine} is not installed here. Install it with: pip install {engine}"


def present(engines):
    """The engines of this list that can run here, with a printed line for each of the others."""
    for engine in engines:
        if missing(engine):
            print(f"{engine}: not run. {missing(engine)}")
    return [engine for engine in engines if not missing(engine)]


def named(cfg):
    """The engines a run asks for, as a list."""
    return [cfg.sim] if isinstance(cfg.sim, str) else list(cfg.sim)


def each(cfg):
    """A copy of cfg for every engine it asks for that can run here, with a summary and a replay folder of its own."""
    from modular_uav.config.resolve import recorded_layers
    for engine in present(named(cfg)):
        one = copy.copy(cfg)
        one.sim = engine
        if cfg.summary_json:
            one.summary_json = str(Path(cfg.summary_json).with_suffix(f".{engine}.json"))
        if recorded_layers(cfg):
            one.output_folder = str(Path(cfg.output_folder) / engine)
        print(f"\n===== {engine} =====")
        yield one


def require(engine):
    """Stop with one line when this engine cannot run here."""
    if missing(engine):
        raise SystemExit(f"config error: {missing(engine)}")


@functools.lru_cache(maxsize=None)
def version(engine):
    """The version that runs here, or None when the engine is not on this computer."""
    if missing(engine):
        return None
    if engine != "isaac":
        return metadata.version(engine)
    ask = "from importlib.metadata import version; print(version('isaacsim'))"
    return subprocess.run([isaac_python(), "-c", ask], capture_output=True, text=True, check=True).stdout.strip()


def make(cfg, starts, welds=(), yaws=None, mtypes=None, kinds=None, no_contact=()):
    """A simulation of N modules on the engine cfg.sim.

    starts: (N, 3) start positions, m. welds: (i, j, offset, quat) per docked pair: module j's pose in
    module i's frame, m and x y z w. yaws: (N,) rad. mtypes: {kind: ModuleType}
    and kinds: (N,), default cfg's own single module type. no_contact: (i, j) pairs that never collide.
    """
    require(cfg.sim)
    if mtypes is None:
        from modular_uav.models import module
        mtypes, kinds = module.types(cfg, [0]), [0] * len(starts)
    if cfg.sim == "pybullet":
        from modular_uav.sims.pybullet_sim import Sim
    elif cfg.sim == "isaac":
        from modular_uav.sims.isaac_sim import Sim
    else:
        from modular_uav.sims.mujoco_sim import Sim
    rpys = None if yaws is None else [[0, 0, y] for y in yaws]
    return Sim(cfg, starts, list(welds), rpys, mtypes, list(kinds), list(no_contact))
