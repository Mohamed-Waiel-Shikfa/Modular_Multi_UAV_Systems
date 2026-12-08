"""Evidence preservation and the declarative boundary of isolated experiments."""
import json
from pathlib import Path
import pytest
from modular_uav.config import load
from modular_uav.benchmarks.protocol import overrides
from modular_uav.reports.audit import configuration_audit
from modular_uav.reports.storage import relocate,tree_hash


def test_all_controller_executor_physics_selectors_load_from_yaml_and_cli():
    result=configuration_audit()
    assert result['yaml_cli_combinations_checked']==27
    assert len({(r['controller'],r['controller_executor'],r['physics_implementation']) for r in result['cases']})==27


def test_report_variant_columns_have_the_correct_field_roles():
    from modular_uav.reports.hub import variant_rows
    from modular_uav.config.fields import BY_NAME
    for name,controller,executor,physics in variant_rows():
        assert controller in BY_NAME['controller'].choices
        assert executor in BY_NAME['controller_executor'].choices
        assert physics in BY_NAME['physics_implementation'].choices


@pytest.mark.parametrize('args',[
    ['--benchmark_variants','centralised-regular','typo'],
    ['--scale_accuracy_variants','typo'],
    ['--scale_variants','distributed-optimised-mpi'],
    ['--benchmark_micro_counts','4','--benchmark_selection_count','9'],
    ['--scale_slot_tol_m','0'],['--scale_profile_count','5'],
])
def test_invalid_experiment_selections_are_rejected(args):
    with pytest.raises(SystemExit):load(args)


def test_relocating_evidence_preserves_bytes_and_old_paths(tmp_path):
    old=tmp_path/'results/study';old.mkdir(parents=True)
    (old/'raw.bin').write_bytes(bytes(range(256)))
    (old/'manifest.json').write_text('{"source":"frozen"}')
    before=tree_hash(old);dest=tmp_path/'reports/studies/study'
    relocate(old,dest)
    assert old.is_symlink() and old.resolve()==dest
    assert tree_hash(old)==tree_hash(dest)==before
    relocate(old,dest)
    assert tree_hash(dest)==before


@pytest.mark.parametrize('backend',['pybullet','mujoco'])
@pytest.mark.parametrize('implementation',['regular','optimised','optimised_threads'])
def test_scaling_worker_receives_declared_gains_physics_and_frequency(tmp_path,monkeypatch,backend,implementation):
    from modular_uav import sims
    from modular_uav.benchmarks.scale_worker import run
    cfg=load(['--task','scalability','--pos_wn','3.25','--dw_thrust_cap','false','--freq','480','--log_rate','24'])
    make=sims.make;seen=[]
    def checked(config,*args,**kwargs):
        seen.append(config)
        assert config.pos_wn==3.25 and config.dw_thrust_cap is False
        assert config.freq==480 and config.log_rate==24
        assert config.controller_workers==3 and config.physics_workers==2
        assert config.physics_implementation==implementation
        return make(config,*args,**kwargs)
    monkeypatch.setattr(sims,'make',checked)
    spec=dict(checkout=str(Path(__file__).resolve().parents[1]),modules=4,backend=backend,
              controller='centralised',executor='serial',physics_implementation=implementation,
              workers=2,controller_workers=3,physics_workers=2,height=2.,freq=480,warmup_ticks=2,step_m=.1,ticks=3,kind='timing',
              config_overrides=overrides(cfg),result_path=str(tmp_path/'trial.json'),trace_path=str(tmp_path/'trial.npz'),
              thresholds=dict(min_z=.1,slot=.005,tracking=.1,final=.05))
    run(spec)
    assert len(seen)==1 and json.loads((tmp_path/'trial.json').read_text())['simulated_s']==3/480
