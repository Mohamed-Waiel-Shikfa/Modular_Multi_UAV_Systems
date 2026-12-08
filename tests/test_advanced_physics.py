"""Analytical structural/fluid checks plus both engine integration boundaries."""
import numpy as np
import pytest
from scipy.linalg import solve

from modular_uav import sims
from modular_uav.config import load as _load


def load(argv=()):
    """Keep the analytical tests on the ideal preset unless explicitly overridden."""
    return _load(["--realism", "ideal", *argv])
from modular_uav.models.module import types
from modular_uav.physics.elastic import beam_matrices, BeamModel
from modular_uav.physics.flow import MACGrid, FlowBudgetError, LocalFlow


def test_cantilever_matches_euler_bernoulli_solution():
    length, radius, young, density = .12, .001, 2e9, .003
    k, m = beam_matrices(np.zeros(3), np.array([length,0,0]), radius, young, .35, density)
    force = np.zeros(6); force[1] = .01
    tip = solve(k[6:,6:], force, assume_a='pos')
    inertia = np.pi*radius**4/4
    assert tip[1] == pytest.approx(force[1]*length**3/(3*young*inertia), rel=1e-10)
    assert tip[5] == pytest.approx(force[1]*length**2/(2*young*inertia), rel=1e-10)
    assert np.allclose(k,k.T) and np.all(np.linalg.eigvalsh(m)>0)


@pytest.mark.parametrize('cage', ['box','tetra','triangle','hex','dodeca'])
def test_modal_frame_conserves_energy_and_damps(cage):
    cfg = load(['--cage',cage,'--task','hover','--elastic_damping','0'])
    model = BeamModel(types(cfg,[0])[0],cfg)
    state = model.state()
    state.q[0,0] = 1e-7
    energy = lambda: .5*np.sum(state.v**2+(state.q*model.omega)**2)
    before = energy()
    for _ in range(40):
        state.advance(np.zeros((1,len(model.nodes),6)),np.zeros((1,6)),1/240)
    assert energy() == pytest.approx(before,rel=1e-10)
    model.damping = .1
    for _ in range(40):
        state.advance(np.zeros((1,len(model.nodes),6)),np.zeros((1,6)),1/240)
    assert energy() < before*.1


@pytest.mark.parametrize('ground',[True,False])
def test_projection_removes_divergence_with_open_boundaries(ground):
    grid = MACGrid([0,0,0 if ground else 1],(11,10,13),.03)
    rng = np.random.default_rng(4)
    for u in grid.u:
        u[:] = rng.normal(size=u.shape)
    before = np.linalg.norm(grid.divergence())
    grid.project(.004)
    assert np.linalg.norm(grid.divergence()) < before*1e-12
    if ground:
        assert np.max(np.abs(grid.u[2][:,:,0])) == 0


def test_force_deposition_conserves_momentum():
    grid = MACGrid([0,0,0],(12,12,12),.02)
    force = np.array([[.02,-.03,-.1]])
    fields = grid.deposit([[.1,.1,.05]],force,[[.02,.02,.01]])
    assert np.array([f.sum()*grid.h**3 for f in fields]) == pytest.approx(force[0])


def test_quiescent_flow_and_uniform_freestream_are_fixed_points():
    for wind in ([0,0,0],[.2,-.1,.3]):
        grid = MACGrid([0,0,1],(8,8,8),.05,wind=wind)
        grid.advance(.004,np.empty((0,3)),np.empty((0,3)),np.empty((0,3)))
        for i,u in enumerate(grid.u):
            assert u == pytest.approx(np.full(u.shape,wind[i]),abs=1e-12)


def test_viscosity_decays_a_shear_wave():
    # u_x varying in y is divergence free, with no nonlinear self-advection.
    grid = MACGrid([0,0,1],(20,20,20),.05,viscosity=.01)
    y = (np.arange(20)+.5)*grid.h
    grid.u[0][:] = np.sin(np.pi*y)[None,:,None]
    before = np.linalg.norm(grid.u[0])
    grid.advance(.002,np.empty((0,3)),np.empty((0,3)),np.empty((0,3)))
    assert np.linalg.norm(grid.u[0]) < before


def test_cfd_budgets_are_explicit_and_distant_domains_split():
    cfg = load(['--ns_max_cells','100000'])
    flow = LocalFlow(cfg)
    flow.configure(np.array([[0.,0,1],[5.,0,1]]),np.repeat(np.eye(3)[None],2,axis=0),np.array([.1,.1]))
    assert len(flow.domains)==2
    cfg.ns_max_cells=64
    with pytest.raises(FlowBudgetError,match='cells'):
        flow.configure(np.array([[0.,0,1]]),np.eye(3)[None],np.array([.1]))
    grid = MACGrid([0,0,1],(4,4,4),.02)
    grid.u[0][:]=100
    with pytest.raises(FlowBudgetError,match='substeps'):
        grid.advance(.1,np.empty((0,3)),np.empty((0,3)),np.empty((0,3)),max_substeps=1)


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
@pytest.mark.parametrize('flow',[False,True])
def test_coupled_hover_and_current_rotor_sources(backend,flow):
    cfg = load(['--sim',backend,'--task','hover','--structure','elastic',
                '--aero','navier_stokes' if flow else 'regularised',
                '--ns_spacing','.04','--ns_boundary_speed','100'])
    sim = sims.make(cfg,[[0,0,1.]])
    try:
        rpm = np.full((1,4),np.sqrt(sim.M*sim.G/(4*sim.KF)))
        for _ in range(12):
            sim.step(rpm)
        assert np.isfinite(sim.state(0)[0]).all()
        assert abs(sim.state(0)[0][2]-1)<.01
        assert sim.advanced.diagnostics['max_deformation_m']>0
        if flow:
            assert sim.advanced.flow.diagnostics['divergence_rms']<1e-10
            grid = next(iter(sim.advanced.flow.domains.values()))
            assert grid.u[2].min()<-.01  # current commands, including tick zero, drive the air
    finally:
        sim.close()


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
def test_elastic_snap_uses_compliant_connections(backend):
    cfg = load(['--sim',backend,'--structure','elastic','--aero','none'])
    welds=[(0,1,[.12,0,0],[0,0,0,1])]
    sim = sims.make(cfg,[[0,0,1],[.121,0,1]],welds=welds,no_contact=[(0,1)])
    try:
        sim.snap(); sim.snap()
        rpm=np.full((2,4),np.sqrt(sim.M*sim.G/(4*sim.KF)))
        for _ in range(24):
            sim.step(rpm)
        assert sim.advanced.active_docks=={0}
        assert sim.state(0)[0][0]>0
        assert sim.state(1)[0][0]<.121
        assert np.linalg.norm(sim.advanced.wrench.sum(0)[:3])<.01
    finally:
        sim.close()


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
def test_elastic_drop_does_not_gain_height_or_tunnel_through_ground(backend):
    cfg=load(['--sim',backend,'--structure','elastic','--aero','none'])
    sim=sims.make(cfg,[[0,0,.1]])
    try:
        heights=[]
        for _ in range(480):
            sim.step(np.zeros((1,4)))
            heights.append(sim.state(0)[0][2])
        assert max(heights)<=.101
        assert min(heights)>.018
        assert .018<heights[-1]<.04
    finally:
        sim.close()


def test_adaptive_domain_preserves_significant_wake_and_history():
    cfg=load(['--ns_spacing','.05','--ns_max_cells','200000'])
    flow=LocalFlow(cfg)
    pos=np.array([[0.,0.,1.]])
    flow.configure(pos,np.eye(3)[None],np.array([.1]))
    old=next(iter(flow.domains.values()))
    old.u[0][-3:,:,:]=2.
    old_high=old.origin+np.array(old.shape)*old.h
    flow.configure(pos,np.eye(3)[None],np.array([.1]))
    new=next(iter(flow.domains.values()))
    assert (new.origin+np.array(new.shape)*new.h)[0]>old_high[0]
    assert max(np.max(np.abs(u)) for u in new.u)>0


@pytest.mark.parametrize('arg,value', [('--elastic_young','nan'),('--air_density','inf'),
    ('--elastic_modes','0'),('--ns_max_substeps','0'),('--elastic_poisson','.5'),
    ('--elastic_contact_friction','-.1'),('--ns_spacing','0')])
def test_invalid_physics_parameters_fail_before_engine_creation(arg,value):
    with pytest.raises(SystemExit):
        load([arg,value])


def test_modal_rigid_recoil_conserves_linear_momentum():
    cfg=load(['--elastic_damping','0'])
    model=BeamModel(types(cfg,[0])[0],cfg)
    state=model.state()
    loads=np.zeros((1,len(model.nodes),6)); loads[0,-1,2]=.001
    wrench=np.array([[0.,0.,.001,0.,0.,0.]])
    dt=.001
    reaction=state.advance(loads,wrench,dt)
    rigid_velocity=(wrench+reaction) @ model.Hinv * dt
    # Floating-frame aggregate momentum includes the cage's relative motion.
    momentum=rigid_velocity[:,:3]*model.module.mass+state.v @ model.coupling[:3].T
    assert momentum==pytest.approx(wrench[:,:3]*dt,abs=1e-14)


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
def test_reset_clears_flexible_state(backend):
    cfg=load(['--sim',backend,'--structure','elastic'])
    sim=sims.make(cfg,[[0,0,1]])
    try:
        sim.step(np.full((1,4),12000.))
        assert np.linalg.norm(sim.advanced.groups[0][1].q)>0
        sim.env.reset()
        assert np.linalg.norm(sim.advanced.groups[0][1].q)==0
        assert sim.advanced.active_docks==set()
    finally:
        sim.close()


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
def test_world_tuple_module_kinds_are_not_flattened(backend):
    cfg=load(['--sim',backend,'--structure','elastic','--aero','none'])
    module=types(cfg,[0])[0]
    key=(0,0)
    sim=sims.make(cfg,[[0,0,1],[.2,0,1]],mtypes={key:module},kinds=[key,key])
    try:
        sim.step(np.full((2,4),12000.))
        assert set(sim.advanced.membership)=={0,1}
        assert sim.advanced.geometry_groups[0].tolist()==[0,1]
        assert len(sim.advanced.points)==2
    finally:
        sim.close()


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
def test_multiple_connectors_share_module_inertia(backend):
    cfg=load(['--sim',backend,'--structure','elastic','--aero','none'])
    positions=np.array([[.12*(i%3),.12*(i//3),1.] for i in range(9)])
    welds=[]
    for i in range(9):
        for j in [i+1 if i%3<2 else -1,i+3 if i<6 else -1]:
            if j>=0:
                welds.append((i,j,positions[j]-positions[i],[0,0,0,1]))
    positions[0,0]-=.0005
    sim=sims.make(cfg,positions,welds=welds,no_contact=[(i,j) for i in range(9) for j in range(i+1,9)])
    try:
        sim.snap()
        rpm=np.full((9,4),np.sqrt(sim.M*sim.G/(4*sim.KF)))
        for _ in range(120):
            sim.step(rpm)
        assert sim.advanced.diagnostics['max_deformation_m']<.006
        assert max(np.linalg.norm(sim.state(j)[0]-sim.state(i)[0]-offset)
                   for i,j,offset,_ in welds)<.005
    finally:
        sim.close()


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
def test_docked_assembly_settles_on_cages(backend):
    cfg=load(['--sim',backend,'--structure','elastic','--aero','none'])
    positions=np.array([[.12*(i%3),.12*(i//3),.03] for i in range(9)])
    welds=[]
    for i in range(9):
        for j in [i+1 if i%3<2 else -1,i+3 if i<6 else -1]:
            if j>=0:
                welds.append((i,j,positions[j]-positions[i],[0,0,0,1]))
    sim=sims.make(cfg,positions,welds=welds,no_contact=[(i,j) for i in range(9) for j in range(i+1,9)])
    try:
        sim.snap()
        for _ in range(160):
            sim.step(np.zeros((9,4)))
        heights=np.array([sim.state(i)[0][2] for i in range(9)])
        assert np.all((heights>.018)&(heights<.04))
        assert sim.advanced.diagnostics['max_deformation_m']<.006
    finally:
        sim.close()


@pytest.mark.parametrize('ground',[False,True])
def test_native_matches_reference_operators(ground):
    rng=np.random.default_rng(122)
    grids=[MACGrid([0.,0.,0. if ground else 1.],(12,11,13),.025,wind=(.1,-.2,0.),backend=b,workers=2)
           for b in ['numpy','native']]
    for axis in range(3):
        value=rng.normal(0,.05,grids[0].u[axis].shape)
        for g in grids:g.u[axis][:]=value
    points=np.array([[.13,.12,.1 if ground else 1.1]])
    force=np.array([[.002,-.003,-.01]])
    widths=np.array([[.02,.018,.01]])
    for g in grids:
        g.advance(.002,points,force,widths)
    for a,b in zip(grids[0].u,grids[1].u):
        np.testing.assert_allclose(a,b,atol=3e-14,rtol=1e-11)
    samples=np.array([[-.01,.05,.03],[.1,.1,.12],[.3,.2,.05]])
    if not ground:samples[:,2]+=1.
    np.testing.assert_allclose(grids[0].sample(samples),grids[1].sample(samples),atol=1e-14)


@pytest.mark.parametrize('backend',['numpy','native'])
def test_checked_cfl_replays_from_checkpoint(backend):
    grids=[MACGrid([0,0,1],(8,9,10),.05,backend=backend,workers=1) for _ in range(2)]
    for g in grids:g.u[0][:]=10.
    grids[0]._last_peak_velocity=0.  # Deliberately stale planner estimate.
    grids[1]._last_peak_velocity=10.
    for g in grids:g.advance(.01,np.empty((0,3)),np.empty((0,3)),np.empty((0,3)))
    assert grids[0].retries==1
    assert grids[0].last_cfl<=1+1e-12
    for a,b in zip(grids[0].u,grids[1].u):np.testing.assert_allclose(a,b,atol=1e-14)


@pytest.mark.parametrize('backend',['numpy','native'])
@pytest.mark.parametrize('ratio',[2,4])
def test_nested_transfer_preserves_composite_continuity(backend,ratio):
    from modular_uav.physics.refined import RefinedGrid
    cfg=load(['--ns_spacing','.025','--ns_farfield_ratio',str(ratio),'--ns_backend',backend,'--ns_threads','1'])
    h=cfg.ns_spacing*ratio
    g=RefinedGrid(np.zeros(3),(12,11,13),h,cfg,np.array([2,2,0])*h,(6*ratio,5*ratio,8*ratio))
    rng=np.random.default_rng(22)
    for u in g.coarse.u:u[:]=rng.normal(size=u.shape)
    g.coarse.project(.004)
    g.prolong_boundary();g.fine.project(.004);g.restrict()
    assert np.max(np.abs(g.coarse.divergence()))<2e-11
    assert np.max(np.abs(g.fine.divergence()))<2e-11
    assert np.max(np.abs(g.fine.u[2][:,:,0]))==0


def test_native_general_covariance_and_spectral_floor_match_reference():
    rng=np.random.default_rng(42)
    grids=[MACGrid([0,0,0],(12,13,14),.03,backend=b,workers=1) for b in ('numpy','native')]
    points=rng.uniform(.01,.32,(67,3));forces=rng.normal(0,.01,points.shape)
    a=rng.normal(0,.003,(67,3,3));cov=a @ np.swapaxes(a,1,2)
    cov[20:40]*=100
    cov[40:]=np.eye(3)*np.array([.02,.025,.03])**2
    expected=grids[0].deposit(points,forces,cov);actual=grids[1].deposit(points,forces,cov)
    for a,b in zip(expected,actual):np.testing.assert_allclose(a,b,atol=5e-10,rtol=2e-12)
    assert np.array([a.sum()*grids[1].h**3 for a in actual])==pytest.approx(forces.sum(0),abs=2e-14)


def test_dense_connectors_match_simultaneous_sparse_solve():
    cfg=load(['--sim','mujoco','--structure','elastic','--aero','none'])
    points=np.array([[0,0,1],[.1201,0,1],[.24005,0,1]])
    welds=[(i,i+1,[.12,0,0],[0,0,0,1]) for i in range(2)]
    models=[sims.make(cfg,points,welds=welds,no_contact=[(0,1),(1,2),(0,2)]) for _ in range(2)]
    try:
        models[1].advanced._dense_enabled=False
        for s in models:s.snap()
        for _ in range(8):
            for s in models:s.step(np.full((3,4),14000.))
            np.testing.assert_allclose(models[0].advanced.wrench,models[1].advanced.wrench,atol=2e-11,rtol=2e-9)
            np.testing.assert_allclose(models[0].advanced.groups[0][1].q,models[1].advanced.groups[0][1].q,atol=1e-12)
    finally:
        for s in models:s.close()


@pytest.mark.skipif(__import__('os').environ.get('UAV_TEST_OPENCL')!='1',reason='explicit GPU test; requires OpenCL device access')
@pytest.mark.parametrize('boundary,ground',[('open',False),('open',True),('coupled',False),('coupled',True)])
def test_opencl_matches_fp64_reference(boundary,ground):
    # This shape exercises both blocked and small tiled transform stages.
    shape=(32,24,32);origin=[0,0,0 if ground else 1.]
    grids=[MACGrid(origin,shape,.025,backend=b,workers=1,boundary=boundary) for b in ('native','opencl')]
    rng=np.random.default_rng(25)
    for axis in range(3):
        value=rng.normal(0,.01,grids[0].u[axis].shape)
        if boundary=='coupled':
            where=[slice(None)]*3;where[axis]=[0,-1];value[tuple(where)]=0.
        for g in grids:g.u[axis][:]=value
    for g in grids:g.project(.004)
    points=np.array([[.3,.3,.25+origin[2]]]);force=np.array([[.002,-.003,-.02]])
    for _ in range(24):
        for g in grids:g.advance(1/240,points,force,[[.025,.025,.015]])
    for a,b in zip(grids[0].u,grids[1].u):np.testing.assert_allclose(a,b,atol=3e-5,rtol=5e-4)
    assert grids[1].divergence_rms<2e-4
    assert grids[1].last_cfl<=1.000001


def test_native_significant_bounds_match_reference():
    grids=[MACGrid([-.1,-.2,0],(9,10,11),.03,wind=(.2,.1,0),backend=b,workers=1) for b in ('numpy','native')]
    for g in grids:assert g.active_bounds(.5) is None
    rng=np.random.default_rng(6)
    for axis in range(3):
        value=rng.normal(0,.8,grids[0].u[axis].shape)
        for g in grids:g.u[axis][:]=value
    for a,b in zip(grids[0].active_bounds(1.8),grids[1].active_bounds(1.8)):
        np.testing.assert_array_equal(a,b)


def test_grid_reserve_avoids_cell_threshold_churn_without_coarsening():
    cfg=load(['--ns_backend','native','--ns_regrid_block','4','--ns_adaptive_domain','false'])
    flow=LocalFlow(cfg);rotation=np.eye(3)[None];radii=np.array([.1]);pos=np.array([[.03,.03,1.03]])
    flow.configure(pos,rotation,radii);old=next(iter(flow.domains.values()))
    for shift in np.linspace(-.002,.002,9):
        flow.configure(pos+shift,rotation,radii)
        assert next(iter(flow.domains.values())) is old
    assert old.h==cfg.ns_spacing


@pytest.mark.parametrize("backend", ["mujoco", "pybullet"])
@pytest.mark.parametrize("aero,structure,actuators,sensing,wind", [
    ("navier_stokes", "elastic", "crazyflie", "onboard", "ou"),
    ("navier_stokes", "compliant", "ideal", "onboard", "mean"),
    ("analytic", "elastic", "ideal", "truth", "mean"),
    ("upstream", "rigid", "crazyflie", "truth", "dryden"),
    ("regularised", "compliant", "crazyflie", "onboard", "off"),
    ("none", "rigid", "crazyflie", "truth", "off"),
])
def test_independent_models_step_on_both_backends(backend, aero, structure, actuators, sensing, wind):
    cfg = load(["--sim", backend, "--aero", aero, "--structure", structure, "--actuators", actuators,
                "--sensing", sensing, "--wind", wind, "--wind_mean", ".5", "0", "0", "--ns_spacing", ".05"])
    sim = sims.make(cfg, [[0, 0, 0.8], [.14, 0, 0.95]])
    try:
        rpm = np.full((2, 4), np.sqrt(sim.M * sim.G / (4 * sim.KF)))
        for _ in range(3):
            sim.step(rpm)
        truth = sim.true_states()
        assert all(np.isfinite(block).all() for block in (*truth, *sim.states()))
        assert sim.env._physics_dt == pytest.approx(1 / cfg.physics_hz)
        if sensing == "truth":
            assert all(np.array_equal(a, b) for a, b in zip(truth, sim.states()))
        if aero == "navier_stokes":
            assert sim.advanced.flow.diagnostics["divergence_rms"] < 1e-9
            assert np.isfinite(sim.realism.viz["velocity_at"](truth[0], 0.0)).all()
        if structure == "elastic":
            assert sim.advanced.diagnostics["max_deformation_m"] > 0
        if aero == "none":
            assert sim.advanced is None                      # thrust only: no coupled air model at all
    finally:
        sim.close()


def test_none_aero_rejects_wind():
    with pytest.raises(SystemExit):
        load(["--aero", "none", "--wind", "ou"])
    assert load(["--aero", "none"]).wind == "off"             # under the full preset wind auto follows aero


@pytest.mark.parametrize("backend", ["mujoco", "pybullet"])
@pytest.mark.parametrize("extra", [[], ["--wind", "mean", "--wind_mean", ".5", "0", "0"]])
def test_legacy_aero_applied_once_per_physics_step(backend, extra, monkeypatch):
    """With the substep engine and aero regularised, upstream step() applies ground effect, drag and downwash
    once per _physics call (a second, explicit application doubled them: 2.6 m/s^2 extra lift at z = 3 cm)."""
    cfg = load(["--sim", backend, "--realism", "ideal", "--actuators", "crazyflie", "--aero", "regularised", *extra])
    sim = sims.make(cfg, [[0, 0, 0.03], [.3, 0, 0.03]])
    calls = {k: 0 for k in ("_physics", "_groundEffect", "_drag", "_downwash")}
    env_class = type(sim.env)
    for name in calls:
        original = getattr(env_class, name)
        def counted(self, *a, _name=name, _f=original, **k):
            calls[_name] += 1
            return _f(self, *a, **k)
        monkeypatch.setattr(env_class, name, counted)
    try:
        rpm = np.full((2, 4), np.sqrt(sim.M * sim.G / (4 * sim.KF)))
        for _ in range(4):
            sim.step(rpm)
    finally:
        sim.close()
    assert calls["_physics"] > 0
    assert calls["_groundEffect"] == calls["_drag"] == calls["_downwash"] == calls["_physics"]
