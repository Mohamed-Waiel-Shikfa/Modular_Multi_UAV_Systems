"""Information boundaries, retained state, deterministic execution and physics equivalence."""
import copy
from types import SimpleNamespace
import numpy as np
import pytest
from modular_uav.config import load
from modular_uav.control.execution import ControllerExecutor
from modular_uav.control.local import commands, neighbour_corrections
from modular_uav.dock.controller import Controller, YAW_SIGN
from modular_uav.physics.batched import downwash_forces
from modular_uav.physics.downwash import force
from modular_uav import sims


def controllers(n=3):
    cfg = load([])
    rotor = .028 * np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]])
    return [Controller(cfg, rotor, YAW_SIGN * .025, .03, np.eye(3) * 2e-5, 9.8, .15, 4., 1 / 240) for _ in range(n)]


def test_decentralised_has_no_neighbour_influence():
    slots = np.array([[0., 0, 0], [.12, 0, 0], [.24, 0, 0]])
    states = [(p + [0, 0, 1], np.zeros(3), np.eye(3), np.zeros(3)) for p in slots]
    changed = copy.deepcopy(states)
    changed[1][0][2] += .2
    ex = ControllerExecutor()
    args = (slots, np.zeros(3), np.array([0, 0, 1]), np.zeros(3), np.zeros(3))
    a = commands(ex, controllers(), states, *args)
    b = commands(ex, controllers(), changed, *args)
    np.testing.assert_array_equal(a[[0, 2]], b[[0, 2]])
    assert not np.allclose(a[1], b[1])
    # In distributed mode the same disturbance reaches precisely the adjacent node.
    c = commands(ex, controllers(), states, *args, pairs=[(0, 1)], kp=4, kd=2)
    d = commands(ex, controllers(), changed, *args, pairs=[(0, 1)], kp=4, kd=2)
    assert not np.allclose(c[0], d[0])
    np.testing.assert_array_equal(c[2], d[2])


def test_edge_consensus_preserves_zero_sum_on_irregular_graph():
    rng = np.random.default_rng(21)
    delta = neighbour_corrections(rng.normal(size=(4, 3)), rng.normal(size=(4, 3)), [(0, 1), (0, 2), (0, 3)], 4, 2)
    np.testing.assert_allclose(delta.sum(0), 0, atol=1e-14)


def test_threads_preserve_pid_integrals_and_outputs():
    a, b = controllers(), controllers()
    args = [(np.array([.01, .02, 1.1]), np.zeros(3), np.eye(3), np.zeros(3), np.array([0, 0, 1]), 0.)] * 3
    ex = ControllerExecutor("threads", 2)
    try:
        for _ in range(20):
            np.testing.assert_array_equal(ControllerExecutor()(a, args), ex(b, args))
        for ca, cb in zip(a, b):
            np.testing.assert_array_equal(ca.i_err, cb.i_err)
            assert np.linalg.norm(cb.i_err) > 0
    finally:
        ex.close()


@pytest.mark.parametrize("cap,ramp,width", [(True, .05, None), (False, .05, .1), (True, 0, 0)])
def test_batched_downwash_matches_scalar_mixed_modules(cap, ramp, width):
    cfg = load(["--aero", "regularised", "--dw_thrust_cap", str(cap), "--dw_dz_ramp", str(ramp), "--dw_min_width", str(width)])
    rng = np.random.default_rng(121)
    pos = rng.normal(size=(12, 3)) * .2
    pos[:3, 2] = 1.0     # same-height pairs must be exactly off
    scales = rng.uniform(.5, 3, len(pos))
    coefs = [dict(DW_COEFF_1=2200 * k ** 3, DW_COEFF_3=-.11 * k, PROP_RADIUS=.023 * k,
                  L=.04 * k, KF=3e-10 * k ** 4) for k in scales]
    env = SimpleNamespace(DW_COEFF_1=2200, DW_COEFF_2=.16, DW_COEFF_3=-.11, PROP_RADIUS=.023, L=.04, KF=3e-10)
    rpm = rng.uniform(5000, 18000, (len(pos), 4))
    ref = []
    for j in range(len(pos)):
        total = 0.
        for i in range(len(pos)):
            source = SimpleNamespace(**{**vars(env), **coefs[i]})
            total += force(pos[i, 2] - pos[j, 2], np.linalg.norm(pos[i, :2] - pos[j, :2]), source,
                           coefs[i]["KF"] * np.sum(rpm[i] ** 2), cfg, k_upper=scales[i], k_lower=scales[j])
        ref.append(total)
    np.testing.assert_allclose(downwash_forces(pos, rpm, coefs, scales, cfg, env), ref, rtol=2e-14, atol=1e-14)


@pytest.mark.parametrize("backend", ["pybullet", "mujoco"])
@pytest.mark.parametrize("scale", ["1", "1.4"])
def test_optimised_physics_replay_matches_regular(backend, scale):
    states = []
    for impl in ("regular", "optimised"):
        cfg = load(["--sim", backend, "--aero", "regularised", "--physics_implementation", impl, "--drone_scale", scale])
        sim = sims.make(cfg, [[0, 0, .8], [.04, .02, 1.1], [.2, 0, .9]])
        try:
            rpm = np.array([sim.drone(i).MAX_RPM for i in range(3)])[:, None] * np.array([[.6, .61, .59, .6]])
            path = []
            for _ in range(120):
                sim.step(rpm)
                path.append(np.concatenate([np.concatenate([v.ravel() for v in sim.state(i)]) for i in range(3)]))
            states.append(path)
        finally:
            sim.close()
    np.testing.assert_allclose(states[0], states[1], rtol=1e-9, atol=1e-10)


@pytest.mark.parametrize('workers', [1, 2, 4])
def test_cached_threaded_downwash_is_equivalent(workers):
    from modular_uav.physics.batched import DownwashKernel
    rng=np.random.default_rng(113)
    cfg=load([])
    env=SimpleNamespace(DW_COEFF_1=2200.,DW_COEFF_2=.16,DW_COEFF_3=-.11,PROP_RADIUS=.023,L=.04,KF=3e-10)
    n=144;scales=rng.uniform(.8,1.5,n)
    coefficients=[{**vars(env),'PROP_RADIUS':.023*k,'DW_COEFF_1':2200*k**3,'DW_COEFF_3':-.11*k,'L':.04*k,'KF':3e-10*k**4} for k in scales]
    kernel=DownwashKernel(coefficients,scales,cfg,env,workers)
    reference=DownwashKernel(coefficients,scales,cfg,env,1)
    try:
        for _ in range(5):
            pos=rng.normal(size=(n,3));rpm=rng.uniform(5000,18000,(n,4))
            np.testing.assert_array_equal(kernel(pos,rpm),reference(pos,rpm))
    finally:
        kernel.close();reference.close()


@pytest.mark.parametrize('backend', ['pybullet','mujoco'])
def test_heterogeneous_scaling_and_threads_replay(backend):
    from modular_uav.models import module
    cfg=load(['--sim',backend]);large=copy.copy(cfg);large.drone_scale='1.4'
    types={0:module.types(cfg,[0])[0],1:module.types(large,[0])[0]}
    paths=[]
    for mode in ('regular','optimised','optimised_threads'):
        cfg=copy.copy(cfg);cfg.physics_implementation=mode
        sim=sims.make(cfg,[[0,0,.8],[.04,.02,1.1],[.2,0,.9]],mtypes=types,kinds=[0,1,0])
        try:
            baseline={a:np.array(getattr(sim.env,a),copy=True) for a in sim.env._base_coefficients}
            rpm=np.array([sim.drone(i).MAX_RPM for i in range(3)])[:,None]*np.array([[.6,.61,.59,.6]])
            path=[]
            for _ in range(120):
                sim.step(rpm)
                path.append(np.concatenate([np.concatenate([v.ravel() for v in sim.state(i)]) for i in range(3)]))
                for a,v in baseline.items(): np.testing.assert_array_equal(getattr(sim.env,a),v)
            paths.append(path)
        finally:
            sim.close()
    for path in paths[1:]: np.testing.assert_allclose(path,paths[0],rtol=1e-9,atol=1e-10)
