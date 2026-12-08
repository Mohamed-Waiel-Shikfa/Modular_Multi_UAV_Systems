"""Check actual YAML/CLI exposure; distinguish configuration checks from flight tests."""
import itertools
from pathlib import Path
import tempfile
import yaml
from modular_uav.config import load
from modular_uav.config.fields import BY_NAME

SELECTORS=('controller','controller_executor','controller_workers','physics_implementation','physics_workers',
           'coordination_kp','coordination_kd')


def configuration_audit():
    cases=[]
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)/'selectors.yaml'
        for controller,executor,physics in itertools.product(
                BY_NAME['controller'].choices,BY_NAME['controller_executor'].choices,BY_NAME['physics_implementation'].choices):
            values=dict(controller=controller,controller_executor=executor,controller_workers=2,
                        physics_implementation=physics,physics_workers=3)
            path.write_text(yaml.safe_dump(values))
            from_yaml=load(['--scenario',str(path)])
            cli=[x for key,value in values.items() for x in ('--'+key,str(value))]
            from_cli=load(cli)
            assert all(getattr(from_yaml,k)==getattr(from_cli,k)==v for k,v in values.items())
            cases.append(values)
    return dict(kind='Configuration loading, not a flight performance experiment',yaml_cli_combinations_checked=len(cases),
                precedence='CLI > scenario YAML > registry default',cases=cases,
                selectors={name:dict(default=BY_NAME[name].default,choices=list(BY_NAME[name].choices),help=BY_NAME[name].help) for name in SELECTORS},
                execution_scope='controller_executor runs independent module PIDs, including before docking; it does not parallelise the centralised post-dock assembly controller. optimised_threads parallelises pure downwash receiver-row math. Engine calls remain on the owner thread.')
