"""Pass declarative overrides to isolated workers without losing list/null values."""
from modular_uav.config.fields import FIELDS


def overrides(cfg):
    return {f.name: getattr(cfg, f.name) for f in FIELDS
            if cfg._source.get(f.name) != 'default' and
            (f.group not in ('run', 'world') or f.name in ('freq', 'max_t'))}


def arguments(settings, names):
    args=[]
    for key,value in settings.items():
        if key not in names or value==[]: continue
        args.append('--'+key)
        if isinstance(value,list): args.extend(str(x) for x in value)
        else: args.append('null' if value is None else str(value))
    return args


def inherited_spec(row):
    keys=('source_hash','workers','controller_workers','physics_workers','height','freq','warmup_ticks','step_m','modules','backend','variant',
          'controller','physics_implementation','executor','config_overrides','thresholds','sample_ms',
          'profile_count','profile_ticks','native_rate')
    return {k:row[k] for k in keys if k in row}
